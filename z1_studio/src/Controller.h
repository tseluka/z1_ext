// The app's model, exposed to QML as the `Studio` singleton.
//
// One 4 ms tick (the arm controller's rate) drives everything:
//   - the motion limiter moves the commanded pose toward the target the user drags,
//     never faster than the per-joint speed / acceleration limits (scaled by speedScale);
//   - teach mode: the commanded pose is the robot; recording samples it every tick;
//   - connected: the arm's state (Z1Link) is shown as a ghost and, once it arrives, control is
//     taken from the arm's pose (no jump) and the commanded pose is streamed to z1_ctrl /
//     sim_ctrl; with Teach IRL, recording samples the arm's real state;
//   - connected previews only affect rendering. Confirmed replay streams arm rows at 250 Hz.
#pragma once

#include <QElapsedTimer>
#include <QObject>
#include <QQuaternion>
#include <QStringList>
#include <QTimer>
#include <QVector3D>
#include <QVector>

#include <array>

#include "CartesianJog.h"
#include "Kinematics.h"
#include "LocalController.h"
#include "RailLink.h"
#include "TrajFile.h"
#include "Z1Link.h"

namespace z1 {

class Controller : public QObject {
  Q_OBJECT
  Q_PROPERTY(bool ready READ ready CONSTANT)
  Q_PROPERTY(QString loadError READ loadError CONSTANT)
  Q_PROPERTY(int linkCount READ linkCount CONSTANT)
  Q_PROPERTY(int dofCount READ dofCount CONSTANT)
  Q_PROPERTY(int revision READ revision NOTIFY posesChanged)
  Q_PROPERTY(double speedScale READ speedScale WRITE setSpeedScale NOTIFY speedScaleChanged)
  Q_PROPERTY(bool live READ live WRITE setLive NOTIFY liveChanged)
  // live link
  Q_PROPERTY(QString linkHost READ linkHost NOTIFY linkChanged)
  Q_PROPERTY(bool linkStopping READ linkStopping NOTIFY linkChanged)
  Q_PROPERTY(bool linkOpen READ linkOpen NOTIFY linkChanged)
  Q_PROPERTY(bool linkAlive READ linkAlive NOTIFY linkChanged)
  Q_PROPERTY(bool controlling READ controlling NOTIFY linkChanged)
  Q_PROPERTY(QString linkStatus READ linkStatus NOTIFY linkChanged)
  // real stepper rail (jk_stepper Uno)
  Q_PROPERTY(bool railOpen READ railOpen NOTIFY railChanged)
  Q_PROPERTY(bool railReady READ railReady NOTIFY railChanged)
  Q_PROPERTY(QString railPort READ railPort NOTIFY railChanged)
  // recording
  Q_PROPERTY(bool recording READ recording NOTIFY recordingChanged)
  Q_PROPERTY(int recordRows READ recordRows NOTIFY recordProgress)
  Q_PROPERTY(bool hasPendingTake READ hasPendingTake NOTIFY recordingChanged)
  Q_PROPERTY(QString takesDir READ takesDir WRITE setTakesDir NOTIFY takesChanged)
  Q_PROPERTY(QStringList takes READ takes NOTIFY takesChanged)
  // playback
  Q_PROPERTY(QString loadedTake READ loadedTake NOTIFY playbackChanged)
  Q_PROPERTY(bool playing READ playing NOTIFY playbackChanged)
  Q_PROPERTY(bool executing READ executing NOTIFY playbackChanged)
  Q_PROPERTY(bool confirming READ confirming NOTIFY playbackChanged)
  Q_PROPERTY(bool previewVisible READ previewVisible NOTIFY playbackChanged)
  Q_PROPERTY(bool inputLocked READ inputLocked NOTIFY playbackChanged)
  Q_PROPERTY(double playDuration READ playDuration NOTIFY playbackChanged)
  Q_PROPERTY(double playPosition READ playPosition NOTIFY playProgress)

public:
  // Who is jogging a dof: each source's direction is kept apart, so releasing a pad button doesn't
  // stop a key that is still held (and vice versa).
  enum JogSource { KeySource = 0, PadSource = 1, JogSourceCount };

  explicit Controller(const QString &assetsDir, QObject *parent = nullptr);

  bool ready() const { return ready_; }
  QString loadError() const { return loadError_; }
  int linkCount() const { return kin_.links().size(); }
  int dofCount() const { return DofCount; }
  int revision() const { return revision_; }

  // --- model / poses (URDF world frame, metres) ---
  Q_INVOKABLE QString linkMesh(int link) const;
  Q_INVOKABLE QString linkName(int link) const;
  Q_INVOKABLE int linkDof(int link) const { return kin_.dofForLink(link); }
  Q_INVOKABLE QVector3D linkPosition(int link, bool ghost = false) const;
  Q_INVOKABLE QQuaternion linkRotation(int link, bool ghost = false) const;

  // --- degrees of freedom: 0 rail (m), 1..6 joints (rad), 7 gripper (rad) ---
  Q_INVOKABLE QString dofName(int d) const;
  Q_INVOKABLE bool dofPrismatic(int d) const { return kin_.dofJoint(d).prismatic(); }
  Q_INVOKABLE double dofMin(int d) const;
  Q_INVOKABLE double dofMax(int d) const;
  Q_INVOKABLE double dofValue(int d) const { return q_.value(d); }        // commanded
  Q_INVOKABLE double dofTarget(int d) const { return target_.value(d); }
  Q_INVOKABLE double dofActual(int d) const { return actual_.value(d); }
  Q_INVOKABLE void setDofTarget(int d, double v);
  Q_INVOKABLE void nudgeDof(int d, double delta) { setDofTarget(d, target_.value(d) + delta); }
  // Mouse / slider drags: the joint follows the pointer at the speed limit while held ...
  Q_INVOKABLE void dragDofTo(int d, double v);
  // ... and on release brakes hard (BRAKE), so it stops where it was let go.
  Q_INVOKABLE void stopDof(int d);
  // Keyboard jog, like joint mode in `z1_ctrl k`: dir -1 / 0 / +1 while a key is held.
  Q_INVOKABLE void jog(int d, int dir, int source = KeySource);
  // Gamepad: Cartesian jog of the jaw tips (CartesianJog::Axis: x y z roll pitch yaw), dir -1/0/+1.
  Q_INVOKABLE void cartJog(int axis, int dir);
  // Reset button on a slider row: that joint back to 0 through the speed limiter (gradual).
  Q_INVOKABLE void resetDof(int d);
  Q_INVOKABLE QVector3D dofPivot(int d) const;   // joint origin, world
  Q_INVOKABLE QVector3D dofAxis(int d) const;    // joint axis, world
  Q_INVOKABLE void home();                       // all joints to 0 (rail stays)
  // `  key, like z1_ctrl: Simulation homes the model; Real asks the controller for BACKTOSTART.
  Q_INVOKABLE void backToStart();
  // =  key: Simulation sends the carriage to its calibration position (− limit, as sim_ctrl does);
  // Real asks the controller for CALIBRATION, which takes the arm's current pose as zero. libZ1
  // only accepts it from PASSIVE, so the arm is made PASSIVE first. Needs confirmed = true (the UI
  // asks first).
  Q_INVOKABLE void calibrate(bool confirmed = false);

  double speedScale() const { return speedScale_; }
  void setSpeedScale(double s);
  bool live() const { return live_; }
  void setLive(bool on);

  // --- live link ---
  Q_INVOKABLE bool connectLink(const QString &host, bool manageLocal = true);
  bool linkStopping() const;
  Q_INVOKABLE void disconnectLink();
  QString linkHost() const { return link_.host(); }
  bool linkOpen() const { return link_.phase() != Z1Link::Phase::Off; }
  bool linkAlive() const { return link_.alive(); }
  bool controlling() const;
  QString linkStatus() const;

  // --- real stepper rail: while connected, rail jogs (x / z keys, L1 / R1) also drive the Uno ---
  Q_INVOKABLE QStringList railPorts() const { return RailLink::ports(); }
  Q_INVOKABLE QString defaultRailPort() const;
  Q_INVOKABLE bool connectRail(const QString &port);
  Q_INVOKABLE void disconnectRail();
  bool railOpen() const { return rail_.isOpen(); }
  bool railReady() const { return rail_.ready(); }
  QString railPort() const { return rail_.port(); }

  // --- recording ---
  Q_INVOKABLE void startRecording();
  Q_INVOKABLE void stopRecording();   // keeps the take pending until saved or discarded
  // "" on success, "exists" if the name is taken and !overwrite, else an error message.
  Q_INVOKABLE QString saveTake(const QString &name, bool overwrite);
  Q_INVOKABLE void discardTake();
  Q_INVOKABLE double pendingSeconds() const { return pending_.seconds(); }
  Q_INVOKABLE bool validTakeName(const QString &n) const { return trajfile::validName(n); }
  bool recording() const { return recording_; }
  int recordRows() const { return rec_.arm.size(); }
  bool hasPendingTake() const { return !pending_.arm.isEmpty(); }
  QString takesDir() const { return takesDir_; }
  void setTakesDir(const QString &dir) { useTakesDir(dir, true); }
  void useTakesDir(const QString &dir, bool remember);
  QStringList takes() const { return takes_; }
  Q_INVOKABLE void refreshTakes();
  Q_INVOKABLE QString urlToPath(const QUrl &url) const;

  // --- playback (teach mode) ---
  Q_INVOKABLE bool loadTake(const QString &name);
  Q_INVOKABLE void closeTake();
  Q_INVOKABLE void play();
  Q_INVOKABLE void pause();
  Q_INVOKABLE void seek(double seconds);
  QString loadedTake() const { return loadedName_; }
  Q_INVOKABLE void requestReplay();
  Q_INVOKABLE void confirmReplay(bool accepted);
  Q_INVOKABLE void stopReplay();
  Q_INVOKABLE void endPreview();
  bool playing() const { return mode_ == Mode::Preview || executing(); }
  bool executing() const { return mode_ == Mode::Executing || mode_ == Mode::Stopping; }
  bool confirming() const { return mode_ == Mode::Confirm; }
  bool previewVisible() const { return mode_ == Mode::Preview || mode_ == Mode::Paused; }
  bool inputLocked() const { return executing() || confirming() || playing() || (linkOpen() && previewVisible()); }
  double playDuration() const { return play_.seconds(); }
  double playPosition() const { return playIndex_ * DT; }

signals:
  void posesChanged();
  void speedScaleChanged();
  void liveChanged();
  void linkChanged();
  void railChanged();
  void recordingChanged();
  void recordProgress();
  void takesChanged();
  void playbackChanged();
  void playProgress();
  void notice(const QString &text);
  void jogStarted(int dof);
  void confirmCalibration(bool goesPassive);

private:
  void onTimer();
  void takeControl();          // automatic once the connected arm reports state
  void step();                 // one 4 ms tick
  void showPreviewRow();
  bool tracking() const;
  QString alignmentError() const;
  QString trajectoryError() const;
  void replayStep();
  void finishReplay(const QString &error = {});
  void sampleRecording();
  void updatePoses();
  double clampDof(int d, double v) const;
  // Connected, but z1_ctrl is running its own move (back to start): inputs wait, the model follows.
  bool controllerBusy() const { return link_.inControl() && !link_.driving(); }
  std::array<double, 7> armQ() const;
  std::array<double, 7> armV() const;

  Kinematics kin_;
  bool ready_ = false;
  QString loadError_;

  QVector<double> target_, q_, v_, actual_;
  QVector<double> arm_;   // last measured arm pose (shown as the ghost whenever connected)
  bool braking_[DofCount] = {};
  int jog_[DofCount] = {};
  int jogSrc_[JogSourceCount][DofCount] = {};
  CartesianJog cart_;
  bool cartWarned_ = false;   // joint-limit notice shown for this Cartesian jog
  RailLink rail_;
  QVector<QMatrix4x4> pose_, ghostPose_;
  int revision_ = 0;
  bool dirty_ = true;
  double speedScale_ = 0.5;
  bool live_ = false;

  QTimer timer_;
  QElapsedTimer clock_;
  qint64 steps_ = 0;

  Z1Link link_;
#ifdef Q_OS_LINUX
  LocalController local_;
  QTimer startup_;
#endif
  bool lastAlive_ = false;

  bool recording_ = false;
  Take rec_, pending_;
  std::array<double, 7> qf_{}, dqf_{};
  bool haveFilter_ = false;
  QString takesDir_;
  QStringList takes_;

  Take play_;
  QString loadedName_;
  enum class Mode { Idle, Preview, Paused, Confirm, Executing, Stopping, Error };
  Mode mode_ = Mode::Idle;
  QElapsedTimer replayTick_;
  std::array<double, 7> startQ_{};
  int approachStep_ = 0;
  QVector<double> previewQ_;
  int playIndex_ = 0;
};

}  // namespace z1
