#include "PadJog.h"

#include "CartesianJog.h"
#include "Controller.h"

#include <QCoreApplication>
#include <cmath>
#include <cstdio>

#ifdef Q_OS_WIN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>
#else
#include <QSocketNotifier>
#include <cerrno>
#include <fcntl.h>
#include <linux/joystick.h>
#include <sys/ioctl.h>
#include <unistd.h>
#endif

namespace z1 {
namespace {
using A = CartesianJog;
constexpr int SHIFT_BUTTON = 6;         // L2: hold for rotation
constexpr int AXIS_THRESHOLD = 16000;   // D-pad axes report -32767 / 0 / +32767
constexpr int AXIS_ID = 1000;           // input ids: buttons are their number, axes AXIS_ID + ...

struct Mapping {
  int kind, index, dir;      // PadJog::Act fields for the normal action
  int skind, sindex, sdir;   // ... and with L2 held
};
// Button -> action (z1_gamepad.py: BUTTONS).
const QHash<int, Mapping> &buttonMap() {
  static const QHash<int, Mapping> m = {
      {0, {1, A::Z, +1, 1, A::Yaw, +1}},          // face top
      {2, {1, A::Z, -1, 1, A::Yaw, -1}},          // face bottom
      {3, {2, Gripper, -1, 2, Gripper, -1}},      // face left: z1_ctrl "up"
      {1, {2, Gripper, +1, 2, Gripper, +1}},      // face right: z1_ctrl "down"
      {4, {2, Rail, -1, 2, Rail, -1}},            // L1
      {5, {2, Rail, +1, 2, Rail, +1}},            // R1
  };
  return m;
}
// (D-pad axis, direction) -> action (z1_gamepad.py: AXES). Axis 0 = left/right, 1 = up/down (up < 0).
const Mapping *axisMap(int axis, int dir) {
  static const Mapping up{1, A::X, +1, 1, A::Pitch, +1};
  static const Mapping down{1, A::X, -1, 1, A::Pitch, -1};
  static const Mapping left{1, A::Y, +1, 1, A::Roll, +1};
  static const Mapping right{1, A::Y, -1, 1, A::Roll, -1};
  if (axis == 1)
    return dir < 0 ? &up : &down;
  if (axis == 0)
    return dir < 0 ? &left : &right;
  return nullptr;
}
}  // namespace

PadJog::PadJog(Controller *studio, QObject *parent) : QObject(parent), studio_(studio) {
  scanTimer_.setInterval(1000);
  connect(&scanTimer_, &QTimer::timeout, this, &PadJog::scan);
#ifdef Q_OS_WIN
  pollTimer_.setInterval(10);
  pollTimer_.setTimerType(Qt::PreciseTimer);
  connect(&pollTimer_, &QTimer::timeout, this, &PadJog::poll);
#endif
  scan();
  if (!connected_)
    scanTimer_.start();
}

PadJog::~PadJog() { closePad(false); }

// ------------------------------------------------------------------ mapping
void PadJog::button(int num, bool down) {
  if (num == SHIFT_BUTTON) {
    shift_ = down;
    return;
  }
  const auto it = buttonMap().constFind(num);
  if (it == buttonMap().constEnd())
    return;   // Start, Select, R2: free
  if (down)
    press(num, {Act::Kind(it->kind), it->index, it->dir}, {Act::Kind(it->skind), it->sindex, it->sdir});
  else
    release(num);
}

void PadJog::axis(int num, int value) {
  if (num == 6 || num == 7)
    num -= 6;   // pads with sticks report the hat as axes 6 / 7
  if (num > 1)
    return;
  const int d = value < -AXIS_THRESHOLD ? -1 : value > AXIS_THRESHOLD ? 1 : 0;
  const int old = axisDir_.value(num, 0);
  if (d == old)
    return;
  axisDir_[num] = d;
  if (old)
    release(AXIS_ID + num * 2 + (old > 0));
  if (const Mapping *m = d ? axisMap(num, d) : nullptr)
    press(AXIS_ID + num * 2 + (d > 0), {Act::Kind(m->kind), m->index, m->dir},
          {Act::Kind(m->skind), m->sindex, m->sdir});
}

void PadJog::press(int id, const Act &normal, const Act &shifted) {
  held_.insert(id, shift_ ? shifted : normal);
  apply();
}

void PadJog::release(int id) {
  if (held_.remove(id))
    apply();
}

void PadJog::releaseAll() {
  held_.clear();
  axisDir_.clear();
  shift_ = false;
  apply();
}

void PadJog::apply() {
  int cart[6] = {}, gripper = 0, rail = 0;
  for (const Act &a : std::as_const(held_)) {
    if (a.kind == Act::Cart)
      cart[a.index] += a.dir;
    else if (a.kind == Act::Dof)
      (a.index == Rail ? rail : gripper) += a.dir;
  }
  auto sign = [](int v) { return v > 0 ? 1 : v < 0 ? -1 : 0; };
  for (int i = 0; i < 6; ++i)
    if (sign(cart[i]) != sentCart_[i]) {
      sentCart_[i] = sign(cart[i]);
      studio_->cartJog(i, sentCart_[i]);
    }
  if (sign(gripper) != sentGripper_) {
    sentGripper_ = sign(gripper);
    studio_->jog(Gripper, sentGripper_, Controller::PadSource);
  }
  if (sign(rail) != sentRail_) {
    sentRail_ = sign(rail);
    studio_->jog(Rail, sentRail_, Controller::PadSource);
  }
}

// ------------------------------------------------------------------ device
void PadJog::closePad(bool lost) {
#ifdef Q_OS_WIN
  pollTimer_.stop();
  joyId_ = -1;
  buttons_ = 0;
#else
  delete notifier_;
  notifier_ = nullptr;
  if (fd_ >= 0)
    ::close(fd_);
  fd_ = -1;
#endif
  if (!connected_)
    return;
  connected_ = false;
  releaseAll();
  if (lost) {
    emit studio_->notice(QCoreApplication::translate("Studio", "Gamepad disconnected (%1).").arg(name_));
    scanTimer_.start();
  }
  emit changed();
}

#ifdef Q_OS_WIN
void PadJog::scan() {
  const UINT n = joyGetNumDevs();
  for (UINT id = 0; id < n && id < 16; ++id) {
    JOYINFOEX info{};
    info.dwSize = sizeof info;
    info.dwFlags = JOY_RETURNALL;
    if (joyGetPosEx(id, &info) != JOYERR_NOERROR)
      continue;
    JOYCAPSW caps{};
    joyGetDevCapsW(id, &caps, sizeof caps);
    joyId_ = int(id);
    xRange_[0] = caps.wXmin;
    xRange_[1] = caps.wXmax;
    yRange_[0] = caps.wYmin;
    yRange_[1] = caps.wYmax;
    name_ = QString::fromWCharArray(caps.szPname).simplified();
    if (name_.isEmpty())
      name_ = QCoreApplication::translate("Studio", "Joystick %1").arg(id + 1);
    buttons_ = info.dwButtons;   // held at connect: ignored until released (like the js INIT events)
    connected_ = true;
    scanTimer_.stop();
    pollTimer_.start();
    emit studio_->notice(QCoreApplication::translate("Studio", "Gamepad: %1").arg(name_));
    emit changed();
    return;
  }
}

void PadJog::poll() {
  JOYINFOEX info{};
  info.dwSize = sizeof info;
  info.dwFlags = JOY_RETURNALL;
  if (joyId_ < 0 || joyGetPosEx(UINT(joyId_), &info) != JOYERR_NOERROR) {
    closePad(true);
    return;
  }
  const unsigned changedButtons = info.dwButtons ^ buttons_;
  for (int b = 0; b < 32; ++b)
    if (changedButtons & (1u << b))
      button(b, (info.dwButtons & (1u << b)) != 0);
  buttons_ = info.dwButtons;
  // D-pad: the POV hat if the pad has one, else the X / Y axes (generic pads), scaled to ±32767.
  auto scale = [](DWORD v, unsigned lo, unsigned hi) {
    return hi > lo ? int((double(v) - lo) / (hi - lo) * 65534.0 - 32767.0) : 0;
  };
  int x = scale(info.dwXpos, xRange_[0], xRange_[1]);
  int y = scale(info.dwYpos, yRange_[0], yRange_[1]);
  if (info.dwPOV != JOY_POVCENTERED && info.dwPOV <= 36000) {
    const double a = info.dwPOV / 100.0 * M_PI / 180.0;   // 0 = up, clockwise
    x = int(std::lround(std::sin(a) * 32767));
    y = int(std::lround(-std::cos(a) * 32767));
  }
  axis(0, x);
  axis(1, y);
}
#else
void PadJog::scan() {
  for (int i = 0; i < 8; ++i) {
    const QByteArray dev = "/dev/input/js" + QByteArray::number(i);
    const int fd = ::open(dev.constData(), O_RDONLY | O_NONBLOCK);
    if (fd < 0)
      continue;
    char buf[128] = {};
    if (ioctl(fd, JSIOCGNAME(sizeof buf - 1), buf) < 0)
      std::snprintf(buf, sizeof buf, "%s", dev.constData());
    fd_ = fd;
    name_ = QString::fromLocal8Bit(buf).simplified();
    connected_ = true;
    notifier_ = new QSocketNotifier(fd_, QSocketNotifier::Read, this);
    connect(notifier_, &QSocketNotifier::activated, this, &PadJog::readEvents);
    scanTimer_.stop();
    emit studio_->notice(QCoreApplication::translate("Studio", "Gamepad: %1").arg(name_));
    emit changed();
    readEvents();
    return;
  }
}

void PadJog::readEvents() {
  js_event ev[64];
  for (;;) {
    const ssize_t n = ::read(fd_, ev, sizeof ev);
    if (n < 0 && (errno == EAGAIN || errno == EINTR))
      return;
    if (n <= 0) {   // ENODEV: unplugged
      closePad(true);
      return;
    }
    for (int i = 0; i < int(n / sizeof(js_event)); ++i) {
      if (ev[i].type & JS_EVENT_INIT)
        continue;   // the state at open: a button held while plugging in doesn't move anything
      if (ev[i].type == JS_EVENT_BUTTON)
        button(ev[i].number, ev[i].value != 0);
      else if (ev[i].type == JS_EVENT_AXIS)
        axis(ev[i].number, ev[i].value);
    }
  }
}
#endif

}  // namespace z1
