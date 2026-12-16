#include "Controller.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QSettings>
#include <QStandardPaths>
#include <QUrl>
#include <QtMath>

#include <algorithm>
#include <cmath>

namespace z1 {
namespace {
// Speed / acceleration at speedScale = 1. The arm joints stay well under the URDF's 3.14 rad/s;
// the rail matches RailTeleop's jog profile (z1_controller/sim/RailTeleop.h).
constexpr double VMAX[DofCount] = {0.20, 1.5, 1.5, 1.5, 2.0, 2.0, 2.5, 3.0};
constexpr double AMAX[DofCount] = {0.50, 6.0, 6.0, 6.0, 8.0, 8.0, 10.0, 12.0};
// Deceleration when a drag is released: from 1.5 rad/s the joint stops in ~40 ms, ~1.6° on.
// Keyboard jog, measured on `sim_ctrl k` joint mode (z1_ctrl: ValueAction("q", "a", 0.5)):
// 0.5 rad/s per joint, reached in ~0.1 s; gripper (down/up) 1 rad/s; rail RailTeleop's profile.
constexpr double JOG_V[DofCount] = {0.20, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 1.0};
constexpr double JOG_A[DofCount] = {0.50, 5.0, 5.0, 5.0, 5.0, 5.0, 5.0, 10.0};
constexpr double BRAKE[DofCount] = {2.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0};
// Cartesian jog (gamepad): joints use the keyboard jog's JOG_V / JOG_A and BRAKE on release, so the
// pad moves the arm no faster than the keys do (the tips slow down where 0.2 m/s would need more).
constexpr double RAIL_SOFT = 0.500;
constexpr double RAIL_CALIB = -0.498;    // where sim_ctrl's calibration homing leaves the carriage      // RailTeleop's soft limits (the URDF's hard stops are 0.52)
constexpr double FILTER_FC = 3.0;        // Hz, LowlevelState's q/qd low-pass, as in z1_teach_panel
constexpr int MAX_CATCH_UP = 25;         // ticks replayed after a GUI stall (100 ms)

QString findTakesDir() {
  QSettings s;
  const QString saved = s.value("takesDir").toString();
  if (!saved.isEmpty() && QDir(saved).exists())
    return saved;
  // Inside the z1_ext repo: z1_controller/config next to the app, like the Gazebo panel.
  for (QString start : {QCoreApplication::applicationDirPath(), QStringLiteral(Z1_STUDIO_SOURCE_DIR)}) {
    QDir d(start);
    for (int up = 0; up < 6; ++up) {
      if (d.exists("z1_controller/config"))
        return d.filePath("z1_controller/config");
      if (!d.cdUp())
        break;
    }
  }
  return QDir(QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation))
      .filePath("Z1 Studio");
}
}  // namespace

Controller::Controller(const QString &assetsDir, QObject *parent)
    : QObject(parent), target_(DofCount, 0.0), q_(DofCount, 0.0), v_(DofCount, 0.0),
      actual_(DofCount, 0.0), arm_(DofCount, 0.0) {
  ready_ = kin_.load(assetsDir, &loadError_);
  if (ready_) {
    // Start at zero = the arm's folded rest pose (backToStart), rail centred.
    for (int d = 0; d < DofCount; ++d)
      q_[d] = target_[d] = clampDof(d, 0.0);
    actual_ = q_;
    ready_ = cart_.init(&kin_, &loadError_);
  }
  takesDir_ = findTakesDir();
  refreshTakes();

  connect(&link_, &Z1Link::phaseChanged, this, [this] {
    const QString err = link_.takeError();
    if (!err.isEmpty())
      emit notice(err);
    emit linkChanged();
  });
  connect(qApp, &QCoreApplication::aboutToQuit, this, &Controller::disconnectLink);
#ifdef Q_OS_LINUX
  startup_.setSingleShot(true);
  connect(&link_, &Z1Link::stateReceived, &startup_, &QTimer::stop);
  connect(&startup_, &QTimer::timeout, this, [this] {
    disconnectLink();
    emit notice(QCoreApplication::translate("Studio", "No arm state from z1_ctrl after 5 seconds"));
  });
  connect(&local_, &LocalController::ended, this, [this](const QString &error) {
    if (!error.isEmpty()) {
      disconnectLink();
      emit notice(error);
    }
    emit linkChanged();
  });
#endif
  connect(&rail_, &RailLink::changed, this, &Controller::railChanged);
  connect(&rail_, &RailLink::lost, this, &Controller::notice);
  connect(&rail_, &RailLink::line, this, [this](const QString &t) {
    emit notice(QCoreApplication::translate("Studio", "Rail: ") + t);
  });
  timer_.setTimerType(Qt::PreciseTimer);
  timer_.setInterval(4);
  connect(&timer_, &QTimer::timeout, this, &Controller::onTimer);
  clock_.start();
  timer_.start();
  updatePoses();
}

// ------------------------------------------------------------------ model / poses
QString Controller::linkMesh(int link) const {
  const QString m = kin_.links().value(link).mesh;
  return m;
}

QString Controller::linkName(int link) const { return kin_.links().value(link).name; }

QVector3D Controller::linkPosition(int link, bool ghost) const {
  const auto &p = ghost ? ghostPose_ : pose_;
  return link >= 0 && link < p.size() ? p[link].column(3).toVector3D() : QVector3D();
}

QQuaternion Controller::linkRotation(int link, bool ghost) const {
  const auto &p = ghost ? ghostPose_ : pose_;
  if (link < 0 || link >= p.size())
    return {};
  return QQuaternion::fromRotationMatrix(p[link].toGenericMatrix<3, 3>());
}

double Controller::dofMin(int d) const {
  return d == Rail ? -RAIL_SOFT : kin_.dofJoint(d).lower;
}

double Controller::dofMax(int d) const {
  return d == Rail ? RAIL_SOFT : kin_.dofJoint(d).upper;
}

double Controller::clampDof(int d, double v) const { return qBound(dofMin(d), v, dofMax(d)); }

void Controller::setDofTarget(int d, double v) {
  if (d < 0 || d >= DofCount || inputLocked())
    return;
  if (d != Rail && controllerBusy())
    return;   // the arm isn't ours: the model follows it
  target_[d] = clampDof(d, v);
}

void Controller::dragDofTo(int d, double v) {
  if (inputLocked() || d < 0 || d >= DofCount)
    return;
  braking_[d] = false;
  setDofTarget(d, v);
}

void Controller::stopDof(int d) {
  if (d < 0 || d >= DofCount || inputLocked())
    return;
  if (d != Rail && controllerBusy())
    return;
  const double v = v_[d];
  target_[d] = clampDof(d, q_[d] + v * std::abs(v) / (2.0 * BRAKE[d]));
  braking_[d] = v != 0.0;
}

void Controller::resetDof(int d) {
  if (inputLocked() || d < 0 || d >= DofCount)
    return;
  jog_[d] = 0;          // a held key or a brake point would override the new target
  braking_[d] = false;
  setDofTarget(d, 0.0);
}

void Controller::jog(int d, int dir, int source) {
  if ((inputLocked() && dir != 0) || d < 0 || d >= DofCount || source < 0 || source >= JogSourceCount)
    return;
  jogSrc_[source][d] = dir > 0 ? 1 : dir < 0 ? -1 : 0;
  dir = 0;
  for (int s = 0; s < JogSourceCount; ++s)
    dir += jogSrc_[s][d];
  dir = dir > 0 ? 1 : dir < 0 ? -1 : 0;
  if (dir == jog_[d])
    return;
  if (dir == 0) {
    jog_[d] = 0;
    stopDof(d);
    return;
  }
  if (d != Rail && controllerBusy())
    return;
  jog_[d] = dir;
  braking_[d] = false;
  emit jogStarted(d);
}

void Controller::cartJog(int axis, int dir) {
  if (axis < 0 || axis >= CartesianJog::AxisCount)
    return;
  if (dir != 0 && (inputLocked() || controllerBusy()))
    return;   // releases always go through
  if (dir != 0 && !cart_.active())
    cartWarned_ = false;
  cart_.setDir(axis, dir);
}

QVector3D Controller::dofPivot(int d) const {
  return kin_.jointFrame(q_, d).column(3).toVector3D();
}

QVector3D Controller::dofAxis(int d) const {
  return kin_.jointFrame(q_, d).mapVector(kin_.dofJoint(d).axis).normalized();
}

void Controller::home() {
  for (int d = J1; d < DofCount; ++d)
    setDofTarget(d, 0.0);
}

void Controller::backToStart() {
  if (inputLocked()) return;
  // Connected: z1_ctrl's own back-to-start. Otherwise: the model.
  if (!link_.inControl() || !link_.alive()) {
    home();
    return;
  }
  // z1_ctrl runs its own move; we take control back once it's done.
  link_.requestState(proto::ArmFSMState::BACKTOSTART, proto::ArmFSMState::INVALID, link_.inControl());
  emit notice(QCoreApplication::translate("Studio", "Back to start (z1_ctrl)…"));
  emit linkChanged();
}

void Controller::calibrate(bool confirmed) {
  if (inputLocked() || recording_)
    return;
  if (!link_.inControl() || !link_.alive()) {
    target_[Rail] = RAIL_CALIB;
    braking_[Rail] = false;
    jog_[Rail] = 0;
    return;
  }
  // libZ1 only enters calibration from PASSIVE (State_Passive::checkChange).
  const bool passive = link_.armState() == proto::ArmFSMState::PASSIVE;
  if (!confirmed) {
    emit confirmCalibration(!passive);
    return;
  }
  // Control is taken back automatically once the controller has calibrated (onTimer).
  link_.release();
  if (passive)
    link_.requestState(proto::ArmFSMState::CALIBRATION);
  else
    link_.requestState(proto::ArmFSMState::PASSIVE, proto::ArmFSMState::CALIBRATION);
  target_[Rail] = RAIL_CALIB;   // sim_ctrl homes its carriage on calibration too
  emit notice(QCoreApplication::translate("Studio", "Calibration (z1_ctrl)…"));
  emit linkChanged();
}

void Controller::setSpeedScale(double s) {
  s = qBound(0.05, s, 1.0);
  if (qFuzzyCompare(s, speedScale_))
    return;
  speedScale_ = s;
  emit speedScaleChanged();
}

void Controller::setLive(bool on) {
  if (on == live_)
    return;
  if (recording_) {
    emit notice(QCoreApplication::translate("Studio", "Stop recording before switching mode."));
    emit liveChanged();   // let the switch snap back
    return;
  }
  live_ = on;   // only changes what recording samples: the measured arm or the model
  emit liveChanged();
}

// ------------------------------------------------------------------ live link
bool Controller::linkStopping() const {
#ifdef Q_OS_LINUX
  return local_.stopping();
#else
  return false;
#endif
}

bool Controller::connectLink(const QString &host, bool manageLocal) {
  if (linkOpen() || linkStopping())
    return false;
  QString err;
  closeTake();
  if (!link_.open(host, &err)) {
    emit notice(err);
    emit linkChanged();
    return false;
  }
#ifdef Q_OS_LINUX
  if (manageLocal && host.trimmed() == "127.0.0.1") {
    err = local_.start(QStringLiteral(Z1_STUDIO_SOURCE_DIR "/../z1_controller/build/z1_ctrl"));
    if (!err.isEmpty()) {
      link_.close();
      emit notice(err);
      return false;
    }
    startup_.start(5000);
  }
#else
  Q_UNUSED(manageLocal)
#endif
  QSettings().setValue("linkHost", host);
  emit linkChanged();
  return true;
}

void Controller::disconnectLink() {
  if (link_.phase() == Z1Link::Phase::Off)
    return;
  if (executing()) finishReplay();
  closeTake();
  link_.release();
  link_.close();
#ifdef Q_OS_LINUX
  startup_.stop();
  local_.stop();
#endif
  emit linkChanged();
}

// ------------------------------------------------------------------ real rail (Uno)
QString Controller::defaultRailPort() const {
  const QString saved = QSettings().value("railPort").toString();
  return !saved.isEmpty() && RailLink::ports().contains(saved) ? saved : RailLink::defaultPort();
}

bool Controller::connectRail(const QString &port) {
  QString err;
  if (!rail_.open(port.trimmed(), &err)) {
    emit notice(QCoreApplication::translate("Studio", "Rail: ") + err);
    emit railChanged();
    return false;
  }
  QSettings().setValue("railPort", port.trimmed());
  emit notice(QCoreApplication::translate("Studio", "Rail: %1 opened, waiting for the Uno to restart…").arg(port.trimmed()));
  return true;
}

void Controller::disconnectRail() { rail_.close(); }

// Connected = in control: called from onTimer whenever the link has state but isn't driving.
void Controller::takeControl() {
  const auto measured = link_.q();
  // Use the latest feedback, even if no model step ran on this timer event.
  for (int d = J1; d < DofCount; ++d) {
    q_[d] = target_[d] = actual_[d] = measured[d - J1];
    v_[d] = 0;
    jog_[d] = 0;
    braking_[d] = false;
  }
  cart_.reset();
  dirty_ = true;
  link_.takeControl();
  emit linkChanged();
}

bool Controller::controlling() const { return link_.inControl(); }

QString Controller::dofName(int d) const {
  if (d == Rail) return QCoreApplication::translate("Studio", "Rail");
  if (d == Gripper) return QCoreApplication::translate("Studio", "Gripper");
  return Kinematics::dofName(d);
}

QString Controller::linkStatus() const {
  using P = Z1Link::Phase;
#ifdef Q_OS_LINUX
  if (linkStopping())
    return QCoreApplication::translate("Studio", "Stopping z1_ctrl…");
  if (startup_.isActive())
    return QCoreApplication::translate("Studio", "Waiting for z1_ctrl…");
#endif
  if (link_.phase() == P::Off)
    return QCoreApplication::translate("Studio", "Not connected");
  if (!link_.alive())
    return link_.hasState() ? QCoreApplication::translate("Studio", "No state from %1 (lost)").arg(link_.host())
                            : QCoreApplication::translate("Studio", "Waiting for %1:8071…").arg(link_.host());
  const QString arm = proto::stateName(link_.armState());
  switch (link_.phase()) {
  case P::Mirror: return QCoreApplication::translate("Studio", "Taking control (%1)…").arg(arm);
  case P::Request: return QCoreApplication::translate("Studio", "Requesting joint control (%1)…").arg(arm);
  case P::Tracking: return QCoreApplication::translate("Studio", "Driving the arm (%1)").arg(arm);
  case P::Holding: return QCoreApplication::translate("Studio", "Holding (%1)").arg(arm);
  case P::Command: return QCoreApplication::translate("Studio", "Requesting a state change (%1)…").arg(arm);
  case P::Resume: return QCoreApplication::translate("Studio", "Controller moving (%1), control resumes after").arg(arm);
  default: return {};
  }
}

// ------------------------------------------------------------------ tick
void Controller::onTimer() {
  if (!ready_)
    return;
  const qint64 due = clock_.elapsed() / 4;
  if (due - steps_ > MAX_CATCH_UP)
    steps_ = due - MAX_CATCH_UP;
  // Never send a burst of overdue trajectory samples after a blocked GUI event loop.
  if (executing() && steps_ < due)
    steps_ = due - 1;
  const bool wasPlaying = playing();
  while (steps_ < due) {
    step();
    ++steps_;
  }
  rail_.drive(inputLocked() ? 0 : jog_[Rail]);   // the real carriage follows rail jogs only
  if (link_.alive() && (link_.phase() == Z1Link::Phase::Mirror ||
      (link_.phase() == Z1Link::Phase::Holding && link_.armState() == proto::ArmFSMState::JOINTCTRL)))
    takeControl();
  if (link_.alive() != lastAlive_) {
    lastAlive_ = link_.alive();
    emit linkChanged();
  }
  if (link_.phase() != Z1Link::Phase::Off)
    emit linkChanged();   // status text follows the arm's FSM state
  if (recording_)
    emit recordProgress();
  if (playing() || wasPlaying)
    emit playProgress();
  if (dirty_)
    updatePoses();
}

void Controller::step() {
  const double s = speedScale_;
  const bool alive = link_.inControl() && link_.alive();
  if (link_.alive()) {
    const auto aq = link_.q();
    for (int i = 0; i < 7; ++i) {
      arm_[J1 + i] = aq[i];
      if (alive)
        actual_[J1 + i] = aq[i];
    }
    dirty_ = true;
  }

  if ((confirming() || executing()) && !tracking()) {
    // Do not stream stale targets if the controller has left joint mode.
    link_.release();
    finishReplay(QCoreApplication::translate("Studio", "Replay interrupted. Check the connection and joint control."));
  }
  if (executing()) {
    replayStep();
  } else if (mode_ == Mode::Preview) {
    showPreviewRow();
    if (++playIndex_ >= play_.arm.size()) {
      --playIndex_;
      mode_ = Mode::Paused;
      emit playbackChanged();
    }
  } else if (!inputLocked()) {
    const bool follow = controllerBusy();
    // Gamepad Cartesian jog: owns J1..J6 while held and while ramping down.
    bool cart = false;
    if (follow) {
      cart_.reset();
    } else if (cart_.active() || cart_.held()) {
      const int blocked = cart_.step(q_, v_, DT, JOG_V, JOG_A, BRAKE);
      for (int d = J1; d <= J6; ++d) {
        target_[d] = q_[d];
        braking_[d] = false;
      }
      if (blocked >= 0 && cart_.stalled() && !cartWarned_) {
        cartWarned_ = true;
        emit notice(QCoreApplication::translate("Studio", "Can't move the tips that way from here: %1 is at its limit.")
                        .arg(dofName(blocked)));
      }
      dirty_ = true;
      cart = true;
    }
    for (int d = 0; d < DofCount; ++d) {
      if (cart && d >= J1 && d <= J6)
        continue;
      if (follow && d != Rail) {
        jog_[d] = 0;
        // Not driving: mirror the arm so taking control starts from where it is.
        if (alive) {
          q_[d] = target_[d] = actual_[d];
          v_[d] = 0;
        }
        continue;
      }
      if (jog_[d]) {
        // held key: ramp to the jog speed, stop at the joint limit
        const double dv = JOG_A[d] * DT;
        const double v = qBound(v_[d] - dv, jog_[d] * JOG_V[d], v_[d] + dv);
        const double nq = clampDof(d, q_[d] + v * DT);
        v_[d] = nq == q_[d] + v * DT ? v : 0.0;
        q_[d] = target_[d] = nq;
        dirty_ = true;
        continue;
      }
      const double e = target_[d] - q_[d];
      if (std::abs(e) < 1e-6 && std::abs(v_[d]) < 1e-6) {
        q_[d] = target_[d];
        v_[d] = 0;
        braking_[d] = false;
        continue;
      }
      const double vmax = VMAX[d] * s;
      const double amax = braking_[d] ? BRAKE[d] : AMAX[d] * qMax(s, 0.3);
      // fastest speed that can still stop at the target
      double vdes = std::copysign(qMin(vmax, std::sqrt(2.0 * amax * std::abs(e))), e);
      const double dv = amax * DT;
      double v = qBound(v_[d] - dv, vdes, v_[d] + dv);
      double nq = q_[d] + v * DT;
      if ((target_[d] - nq) * e <= 0 && std::abs(v) <= dv * 2) {   // arrived
        nq = target_[d];
        v = 0;
      }
      q_[d] = clampDof(d, nq);
      v_[d] = v;
      if (v == 0)
        braking_[d] = false;
      dirty_ = true;
    }
  }
  link_.tick(armQ(), armV());   // no-op when not connected; joint targets only while driving
  if (!alive)
    actual_ = q_;
  else
    actual_[Rail] = q_[Rail];   // no rail feedback over UDP
  if (recording_)
    sampleRecording();
}

std::array<double, 7> Controller::armQ() const {
  std::array<double, 7> a{};
  for (int i = 0; i < 7; ++i)
    a[i] = q_[J1 + i];
  return a;
}

std::array<double, 7> Controller::armV() const {
  std::array<double, 7> a{};
  for (int i = 0; i < 7; ++i)
    a[i] = v_[J1 + i];
  return a;
}

void Controller::updatePoses() {
  pose_ = kin_.forward(linkOpen() && previewVisible() ? previewQ_ : q_);
  if (link_.alive()) {
    arm_[Rail] = q_[Rail];   // no rail feedback over UDP
    ghostPose_ = kin_.forward(arm_);
  } else {
    ghostPose_ = kin_.forward(actual_);
  }
  dirty_ = false;
  ++revision_;
  emit posesChanged();
}

// ------------------------------------------------------------------ recording
void Controller::startRecording() {
  if (recording_ || !ready_ || inputLocked())
    return;
  if (live_ && !link_.alive()) {
    emit notice(QCoreApplication::translate("Studio", "Teach IRL: connect to the arm first (recording saves the arm's measured motion)."));
    return;
  }
  closeTake();
  pending_ = Take();
  rec_ = Take();
  haveFilter_ = false;
  recording_ = true;
  emit recordingChanged();
}

void Controller::stopRecording() {
  if (!recording_)
    return;
  recording_ = false;
  if (rec_.arm.size() < MIN_ROWS) {
    emit notice(QCoreApplication::translate("Studio", "Take too short (%1 s), discarded.").arg(rec_.seconds(), 0, 'f', 2));
    rec_ = Take();
  } else {
    pending_ = rec_;
    rec_ = Take();
  }
  emit recordingChanged();
}

void Controller::sampleRecording() {
  std::array<double, 7> q, dq;
  if (live_) {
    q = link_.q();
    dq = link_.dq();
  } else {
    q = armQ();
    dq = armV();
  }
  // q / qd low-passed at 3 Hz like LowlevelState::getQFiltered() on the real arm; gripper raw.
  static const double w = 1.0 / (1.0 + 1.0 / (2.0 * M_PI * DT * FILTER_FC));
  for (int j = 0; j < 6; ++j) {
    if (!haveFilter_) {
      qf_[j] = q[j];
      dqf_[j] = dq[j];
    } else {
      qf_[j] = w * q[j] + (1 - w) * qf_[j];
      dqf_[j] = w * dq[j] + (1 - w) * dqf_[j];
    }
  }
  haveFilter_ = true;
  std::array<double, 14> r{};
  for (int j = 0; j < 6; ++j) {
    r[j] = qf_[j];
    r[7 + j] = dqf_[j];
  }
  r[6] = q[6];
  r[13] = dq[6];
  rec_.arm.append(r);
  rec_.rail.append({q_[Rail], v_[Rail]});
}

QString Controller::saveTake(const QString &name, bool overwrite) {
  if (pending_.arm.isEmpty())
    return QCoreApplication::translate("Studio", "Nothing to save.");
  const QString n = name.trimmed();
  if (!trajfile::validName(n))
    return QCoreApplication::translate("Studio", "Use letters, digits, _ and - only.");
  if (!overwrite && QFile::exists(trajfile::armPath(takesDir_, n)))
    return QStringLiteral("exists");
  // Leave the rail file out when the carriage never moved.
  Take t = pending_;
  bool railMoved = false;
  for (const auto &r : t.rail)
    railMoved |= std::abs(r[0] - t.rail.first()[0]) > 1e-4;
  if (!railMoved)
    t.rail.clear();
  QString err;
  if (!trajfile::write(takesDir_, n, t, &err))
    return err;
  pending_ = Take();
  emit recordingChanged();
  refreshTakes();
  const QString msg = QCoreApplication::translate("Studio", "Saved Traj_%1.csv (%2 s)")
                          .arg(n).arg(t.seconds(), 0, 'f', 2);
  emit notice(msg);
  return {};
}

void Controller::discardTake() {
  pending_ = Take();
  emit recordingChanged();
}

void Controller::useTakesDir(const QString &dir, bool remember) {
  if (dir.isEmpty() || dir == takesDir_ || executing() || confirming())
    return;
  closeTake();
  takesDir_ = dir;
  if (remember)
    QSettings().setValue("takesDir", dir);
  refreshTakes();
}

void Controller::refreshTakes() {
  takes_ = trajfile::list(takesDir_);
  emit takesChanged();
}

QString Controller::urlToPath(const QUrl &url) const { return url.toLocalFile(); }

// ------------------------------------------------------------------ playback
bool Controller::loadTake(const QString &name) {
  if (recording_ || executing() || confirming() || !trajfile::validName(name))
    return false;
  Take t;
  QString err;
  if (!trajfile::read(takesDir_, name, &t, &err)) {
    emit notice(err);
    return false;
  }
  if (t.arm.isEmpty()) {
    emit notice(QCoreApplication::translate("Studio", "Traj_%1.csv is empty.").arg(name));
    return false;
  }
  play_ = t;
  loadedName_ = name;
  playIndex_ = 0;
  mode_ = Mode::Idle;
  dirty_ = true;
  if (!linkOpen())
    showPreviewRow();
  emit playbackChanged();
  emit playProgress();
  return true;
}

void Controller::closeTake() {
  if (loadedName_.isEmpty() || executing())
    return;
  play_ = Take();
  loadedName_.clear();
  mode_ = Mode::Idle;
  playIndex_ = 0;
  dirty_ = true;
  if (!linkOpen()) {
    target_ = q_;
    v_.fill(0);
  }
  emit playbackChanged();
}

void Controller::play() {
  if (loadedName_.isEmpty() || executing() || confirming() || recording_)
    return;
  if (playIndex_ >= play_.arm.size() - 1)
    playIndex_ = 0;
  seek(playIndex_ * DT);
  if (previewVisible()) {
    mode_ = Mode::Preview;
    emit playbackChanged();
  }
}

void Controller::pause() {
  if (mode_ != Mode::Preview) return;
  mode_ = Mode::Paused;
  emit playbackChanged();
}

void Controller::endPreview() {
  if (!previewVisible()) return;
  mode_ = Mode::Idle;
  dirty_ = true;
  emit playbackChanged();
}

void Controller::seek(double seconds) {
  if (loadedName_.isEmpty() || executing() || confirming() || !std::isfinite(seconds))
    return;
  if (!previewVisible()) {
    if (linkOpen() && (target_ != q_ || cart_.active() || cart_.held() || controllerBusy() ||
        std::any_of(v_.cbegin(), v_.cend(), [](double v) { return v != 0; }) ||
        std::any_of(std::begin(jog_), std::end(jog_), [](int j) { return j != 0; }))) {
      emit notice(QCoreApplication::translate("Studio", "Wait for motion to stop."));
      return;
    }
    if (!linkOpen()) {
      for (int &j : jog_) j = 0;
      cart_.reset();
    }
    mode_ = Mode::Paused;
  }
  playIndex_ = qBound(0, int(std::lround(seconds / DT)), int(play_.arm.size()) - 1);
  showPreviewRow();
  emit playbackChanged();
  emit playProgress();
}

void Controller::showPreviewRow() {
  previewQ_ = q_;
  for (int d = J1; d <= Gripper; ++d)
    previewQ_[d] = play_.arm[playIndex_][d - J1];
  if (playIndex_ < play_.rail.size())
    previewQ_[Rail] = play_.rail[playIndex_][0];
  if (!linkOpen()) {
    q_ = target_ = previewQ_;
    v_.fill(0);
  }
  dirty_ = true;
}

bool Controller::tracking() const {
  return link_.alive() && link_.phase() == Z1Link::Phase::Tracking &&
         link_.armState() == proto::ArmFSMState::JOINTCTRL;
}

QString Controller::trajectoryError() const {
  if (play_.arm.size() < MIN_ROWS)
    return QCoreApplication::translate("Studio", "Recording too short for arm playback.");
  for (int i = 0; i < play_.arm.size(); ++i) {
    const auto &row = play_.arm[i];
    for (int j = 0; j < 7; ++j) {
      const int d = J1 + j;
      // CSV values are rounded to six decimals.
      if (row[j] < dofMin(d) - 1e-6 || row[j] > dofMax(d) + 1e-6 ||
          std::abs(row[j+7]) > VMAX[d] + 1e-6 ||
          (i && std::abs(row[j] - play_.arm[i-1][j]) > VMAX[d] * DT + 1e-6))
        return QCoreApplication::translate("Studio", "%1 exceeds playback limits at row %2.")
            .arg(dofName(d)).arg(i + 1);
    }
  }
  return {};
}

QString Controller::alignmentError() const {
  if (!tracking())
    return QCoreApplication::translate("Studio", "Waiting for joint control.");
  const auto measured = link_.q();
  const auto velocity = link_.dq();
  QStringList offsets;
  if (cart_.active() || cart_.held() || jog_[Rail] || v_[Rail] != 0 || target_[Rail] != q_[Rail])
    return QCoreApplication::translate("Studio", "Wait for motion to stop.");
  for (int j = 0; j < 7; ++j) {
    const int d = J1 + j;
    if (jog_[d] || v_[d] != 0 || target_[d] != q_[d] || !std::isfinite(q_[d]) ||
        !std::isfinite(measured[j]) || !std::isfinite(velocity[j]) || std::abs(velocity[j]) > 0.05)
      return QCoreApplication::translate("Studio", "Wait for motion to stop.");
    const double start = play_.arm.first()[j];
    if (std::abs(start - measured[j]) > 0.02 || std::abs(start - q_[d]) > 0.02)
      offsets << QString("%1 → %2°").arg(dofName(d)).arg(qRadiansToDegrees(start), 0, 'f', 1);
  }
  return offsets.isEmpty() ? QString() :
      QCoreApplication::translate("Studio", "Align to the first pose: %1").arg(offsets.join(", "));
}

void Controller::requestReplay() {
  if (loadedName_.isEmpty() || recording_ || playing() || confirming() || !linkOpen())
    return;
  endPreview();
  QString error = trajectoryError();
  if (error.isEmpty()) error = alignmentError();
  if (!error.isEmpty()) {
    emit notice(error);
    return;
  }
  mode_ = Mode::Confirm;
  emit playbackChanged();
}

void Controller::confirmReplay(bool accepted) {
  if (!confirming()) return;
  const QString error = accepted ? alignmentError() : QString();
  mode_ = Mode::Idle;
  if (accepted && error.isEmpty()) {
    startQ_ = armQ();
    approachStep_ = 0;
    playIndex_ = 0;
    replayTick_.start();
    mode_ = Mode::Executing;
    emit playProgress();
  }
  emit playbackChanged();
  if (!error.isEmpty()) emit notice(error);
}

void Controller::stopReplay() {
  if (!executing()) return;
  mode_ = Mode::Stopping;
  v_.fill(0);
  target_ = q_;
  emit playbackChanged();
}

void Controller::finishReplay(const QString &error) {
  v_.fill(0);
  target_ = q_;
  mode_ = error.isEmpty() ? Mode::Idle : Mode::Error;
  emit playbackChanged();
  if (!error.isEmpty()) emit notice(error);
}

void Controller::replayStep() {
  if (replayTick_.elapsed() >= 40) {
    finishReplay(QCoreApplication::translate("Studio", "Replay interrupted. Check the connection and joint control."));
    return;
  }
  if (mode_ == Mode::Stopping) {
    finishReplay();
    return;
  }
  replayTick_.restart();
  // Blend only the small residual alignment error over 160 ms before row zero.
  constexpr int blendTicks = 40;
  const bool blending = approachStep_ < blendTicks;
  const double u = blending ? double(++approachStep_) / blendTicks : 1.0;
  const auto &row = play_.arm[playIndex_];
  for (int j = 0; j < 7; ++j) {
    const int d = J1 + j;
    const double delta = row[j] - startQ_[j];
    q_[d] = target_[d] = clampDof(d, blending ? startQ_[j] + delta * u*u*(3 - 2*u) : row[j]);
    v_[d] = blending ? delta * 6*u*(1-u) / (blendTicks * DT) : row[j+7];
  }
  dirty_ = true;
  if (!blending && ++playIndex_ >= play_.arm.size()) {
    --playIndex_;
    finishReplay();
  }
}

}  // namespace z1
