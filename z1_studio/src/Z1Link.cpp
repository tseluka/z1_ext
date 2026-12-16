#include "Z1Link.h"

#include <QCoreApplication>
#include <QNetworkDatagram>

#include <cstring>

namespace z1 {
using proto::ArmFSMState;

Z1Link::Z1Link(QObject *parent) : QObject(parent) {
  connect(&sock_, &QUdpSocket::readyRead, this, &Z1Link::onReadyRead);
}

bool Z1Link::open(const QString &host, QString *error) {
  close();
  QHostAddress addr(host.trimmed());
  if (addr.isNull()) {
    *error = QCoreApplication::translate("Studio", "\"%1\" is not an IP address").arg(host);
    return false;
  }
  if (!sock_.bind(QHostAddress::AnyIPv4, proto::CLIENT_PORT)) {
    *error = QCoreApplication::translate("Studio", "Cannot use UDP port %1 (another SDK client running?): %2")
                 .arg(proto::CLIENT_PORT)
                 .arg(sock_.errorString());
    return false;
  }
  host_ = addr;
  haveState_ = false;
  error_.clear();
  setPhase(Phase::Mirror);
  return true;
}

void Z1Link::close() {
  sock_.close();
  haveState_ = false;
  setPhase(Phase::Off);
}

bool Z1Link::alive() const {
  return haveState_ && lastRecv_.isValid() && lastRecv_.elapsed() < WATCHDOG_MS;
}

void Z1Link::takeControl() {
  if (phase_ == Phase::Mirror || phase_ == Phase::Holding)
    setPhase(alive() && state_.state == ArmFSMState::JOINTCTRL ? Phase::Tracking : Phase::Request);
}

void Z1Link::release() {
  if (phase_ == Phase::Tracking || phase_ == Phase::Request)
    setPhase(Phase::Holding);
  if (phase_ == Phase::Resume)
    setPhase(Phase::Mirror);
  if (resume_) {
    resume_ = false;
    emit phaseChanged();
  }
}

void Z1Link::requestState(ArmFSMState s, ArmFSMState then, bool resume) {
  if (phase_ == Phase::Off)
    return;
  resume_ = resume;
  commandState_ = s;
  commandNext_ = then;
  commandSince_.start();
  setPhase(Phase::Command);
}

void Z1Link::tick(const std::array<double, 7> &q, const std::array<double, 7> &dq) {
  if (phase_ == Phase::Off)
    return;
  if (phase_ != Phase::Mirror && !alive()) {
    error_ = QCoreApplication::translate("Studio", "No arm state for %1 ms: control released").arg(WATCHDOG_MS);
    resume_ = false;
    setPhase(Phase::Mirror);
  }
  if (phase_ == Phase::Request && alive() && state_.state == ArmFSMState::JOINTCTRL)
    setPhase(Phase::Tracking);
  if (phase_ == Phase::Command && alive() && state_.state == commandState_) {
    if (commandNext_ != ArmFSMState::INVALID) {
      commandState_ = commandNext_;
      commandNext_ = ArmFSMState::INVALID;
      commandSince_.start();
    } else {
      // accepted: the controller runs it on its own
      if (resume_)
        commandSince_.start();
      setPhase(resume_ ? Phase::Resume : Phase::Mirror);
    }
  }
  if (phase_ == Phase::Resume && alive() && state_.state == ArmFSMState::JOINTCTRL) {
    resume_ = false;
    setPhase(Phase::Tracking);
  }
  if (phase_ == Phase::Resume && commandSince_.elapsed() > 15000) {
    error_ = QCoreApplication::translate("Studio", "The controller didn't return to joint control: control released");
    resume_ = false;
    setPhase(Phase::Mirror);
  }
  if (phase_ == Phase::Command && commandSince_.elapsed() > 2000) {
    error_ = QCoreApplication::translate("Studio", "The controller didn't enter %1").arg(proto::stateName(commandState_));
    resume_ = false;
    setPhase(Phase::Mirror);
  }

  proto::SendCmd cmd;
  std::memset(&cmd, 0, sizeof cmd);
  cmd.head[0] = 0xFE;
  cmd.head[1] = 0xFF;
  switch (phase_) {
  case Phase::Mirror:
  case Phase::Resume:
    cmd.state = ArmFSMState::INVALID;
    break;
  case Phase::Request:
  case Phase::Holding:
    cmd.state = ArmFSMState::JOINTCTRL;
    break;
  case Phase::Command:
    cmd.state = commandState_;
    break;
  case Phase::Tracking:
    cmd.state = ArmFSMState::JOINTCTRL;
    cmd.track = 1;
    for (int i = 0; i < 7; ++i) {
      cmd.valueUnion.jointCmd[i].Pos = float(q[i]);
      cmd.valueUnion.jointCmd[i].W = float(dq[i]);
    }
    break;
  case Phase::Off:
    return;
  }
  sock_.writeDatagram(reinterpret_cast<const char *>(&cmd), sizeof cmd, host_, proto::CTRL_PORT);
}

void Z1Link::onReadyRead() {
  bool got = false;
  while (sock_.hasPendingDatagrams()) {
    const QNetworkDatagram d = sock_.receiveDatagram();
    // Only the controller we connected to: sim_ctrl / z1_ctrl send state to port 8072 whether or
    // not anyone listens, so another controller on this machine would otherwise be mirrored.
    if (!d.senderAddress().isEqual(host_, QHostAddress::TolerantConversion))
      continue;
    const QByteArray b = d.data();
    if (b.size() != int(sizeof(proto::RecvState)))
      continue;
    std::memcpy(&state_, b.constData(), sizeof state_);
    got = true;
  }
  if (got) {
    haveState_ = true;
    lastRecv_.start();
    emit stateReceived();
  }
}

std::array<double, 7> Z1Link::q() const {
  std::array<double, 7> out{};
  for (int i = 0; i < 7; ++i)
    out[i] = state_.jointState[i].Pos;
  return out;
}

std::array<double, 7> Z1Link::dq() const {
  std::array<double, 7> out{};
  for (int i = 0; i < 7; ++i)
    out[i] = state_.jointState[i].W;
  return out;
}

void Z1Link::setPhase(Phase p) {
  if (p == phase_)
    return;
  phase_ = p;
  emit phaseChanged();
}

}  // namespace z1
