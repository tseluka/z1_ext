// USB gamepad: Cartesian jog of the jaw tips, with the layout of z1_controller/sim/z1_gamepad.py
// (indices of the Microntek pad; other pads may number their buttons differently):
//   D-pad up / down        x + / -          with L2 held: pitch + / -
//   D-pad left / right     y + / -                        roll  + / -
//   face top / bottom      z + / -                        yaw   + / -
//   face left / right      gripper close / open (z1_ctrl's up / down keys)
//   L1 / R1                rail - / +  (and the real carriage when the rail Uno is connected)
// Hold to move, release to stop. Several inputs can be held at once (diagonals). Whether L2 was
// held is fixed when an input is pressed, so letting go of L2 mid-hold doesn't switch axes.
// The pad works whatever window has focus; unplugging it releases everything.
// Linux: the joystick API (/dev/input/js*). Windows: winmm (joyGetPosEx), which also sees
// generic DirectInput pads. Hot-plug: a missing pad is looked for once a second.
#pragma once

#include <QHash>
#include <QObject>
#include <QString>
#include <QTimer>

class QSocketNotifier;

namespace z1 {
class Controller;

class PadJog : public QObject {
  Q_OBJECT
  Q_PROPERTY(bool connected READ connected NOTIFY changed)
  Q_PROPERTY(QString name READ name NOTIFY changed)

public:
  explicit PadJog(Controller *studio, QObject *parent = nullptr);
  ~PadJog() override;

  bool connected() const { return connected_; }
  QString name() const { return name_; }

  // Feed raw events (also used by tests). Axis values are -32767..32767.
  void button(int num, bool down);
  void axis(int num, int value);
  void releaseAll();

signals:
  void changed();

private:
  struct Act {
    enum Kind { None, Cart, Dof } kind = None;
    int index = 0;   // CartesianJog::Axis, or Dof
    int dir = 0;
  };
  void scan();
  void closePad(bool lost);
  void press(int id, const Act &normal, const Act &shifted);
  void release(int id);
  void apply();
#ifdef Q_OS_WIN
  void poll();
#else
  void readEvents();
#endif

  Controller *studio_;
  bool connected_ = false;
  QString name_;
  QTimer scanTimer_;
  bool shift_ = false;
  QHash<int, Act> held_;          // input id -> action, fixed at press time
  QHash<int, int> axisDir_;       // axis -> -1 / 0 / +1
  int sentCart_[6] = {};
  int sentGripper_ = 0, sentRail_ = 0;
#ifdef Q_OS_WIN
  QTimer pollTimer_;
  int joyId_ = -1;
  unsigned buttons_ = 0;
  unsigned xRange_[2] = {0, 65535}, yRange_[2] = {0, 65535};
#else
  int fd_ = -1;
  QSocketNotifier *notifier_ = nullptr;
#endif
};

}  // namespace z1
