// UDP link to z1_ctrl (real arm) or sim_ctrl (Gazebo), speaking the SDK protocol (Z1Protocol.h).
// The controller must run in SDK mode: `./z1_ctrl` / `./sim_ctrl` without the `k` argument.
//
// Life cycle driven by the Controller once per 4 ms tick:
//   Mirror   : sends INVALID (no state change requested) and only reads the arm state. The
//              Controller takes control as soon as state arrives here (connected = in control).
//   Request  : sends JOINTCTRL until the controller reports JOINTCTRL.
//   Tracking : JOINTCTRL + track, jointCmd = commanded q / dq (the controller keeps its own gains).
//   Holding  : JOINTCTRL without track: the arm holds where it is.
//   Command  : one FSM request (BACKTOSTART / CALIBRATION), then back to Mirror ...
//   Resume   : ... or, with resume, send INVALID until the controller is back in
//              JOINTCTRL (its own move finished), then Tracking again.
// No state for WATCHDOG_MS drops back to Mirror; control is taken again once state returns.
#pragma once

#include <QElapsedTimer>
#include <QHostAddress>
#include <QObject>
#include <QUdpSocket>

#include <array>

#include "Z1Protocol.h"

namespace z1 {

class Z1Link : public QObject {
  Q_OBJECT
public:
  enum class Phase { Off, Mirror, Request, Tracking, Holding, Command, Resume };
  static constexpr int WATCHDOG_MS = 100;

  explicit Z1Link(QObject *parent = nullptr);

  bool open(const QString &host, QString *error);
  void close();

  // Arm joints 1..6 + gripper, rad / rad/s. Only sent while tracking.
  void tick(const std::array<double, 7> &q, const std::array<double, 7> &dq);

  void takeControl();      // Mirror/Holding -> Request -> Tracking
  void release();          // Tracking -> Holding
  // Command: ask the controller for one FSM state (BACKTOSTART, CALIBRATION, ...), like the SDK's
  // setFsm(): send it until the arm reports it, then go back to Mirror and let it run.
  void requestState(proto::ArmFSMState s, proto::ArmFSMState then = proto::ArmFSMState::INVALID,
                    bool resume = false);
  bool driving() const { return phase_ == Phase::Tracking || phase_ == Phase::Request; }
  // In control from the user's point of view: driving, or handing back after the controller's move.
  bool inControl() const { return driving() || phase_ == Phase::Resume || (phase_ == Phase::Command && resume_); }
  QString takeError() { QString e = error_; error_.clear(); return e; }

  Phase phase() const { return phase_; }
  bool alive() const;                       // state received within WATCHDOG_MS
  bool hasState() const { return haveState_; }
  proto::ArmFSMState armState() const { return state_.state; }
  std::array<double, 7> q() const;
  std::array<double, 7> dq() const;
  QString host() const { return host_.toString(); }
  QString lastError() const { return error_; }

signals:
  void phaseChanged();
  void stateReceived();

private:
  void onReadyRead();
  void setPhase(Phase p);

  QUdpSocket sock_;
  QHostAddress host_;
  Phase phase_ = Phase::Off;
  proto::RecvState state_{};
  bool haveState_ = false;
  QElapsedTimer lastRecv_;
  QString error_;
  proto::ArmFSMState commandState_ = proto::ArmFSMState::INVALID;
  QElapsedTimer commandSince_;
  proto::ArmFSMState commandNext_ = proto::ArmFSMState::INVALID;   // requested once s is reached
  bool resume_ = false;
};

}  // namespace z1
