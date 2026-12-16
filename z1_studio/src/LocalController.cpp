#include "LocalController.h"

#ifdef Q_OS_LINUX
#include "Z1Protocol.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QUdpSocket>
#include <csignal>
#include <poll.h>
#include <sys/syscall.h>
#include <unistd.h>

namespace z1 {
LocalController::LocalController() {
  child_.setProcessChannelMode(QProcess::ForwardedChannels);
  connect(&child_, &QProcess::errorOccurred, this, [this](QProcess::ProcessError error) {
    if (error == QProcess::FailedToStart)
      finished(QCoreApplication::translate("Studio", "Cannot start z1_ctrl: ") + child_.errorString());
  });
  connect(&child_, &QProcess::finished, this, [this](int code) {
    finished(QCoreApplication::translate("Studio", "z1_ctrl exited (code %1)").arg(code));
  });
  shutdown_.setInterval(3000);
  connect(&shutdown_, &QTimer::timeout, this, [this] { signalProcess(SIGKILL); });
}

QString LocalController::start(const QString &program) {
  if (existing_ || child_.state() != QProcess::NotRunning)
    return QCoreApplication::translate("Studio", "z1_ctrl is still running");
  const QFileInfo binary(program);
  if (!binary.isFile() || !binary.isExecutable())
    return QCoreApplication::translate("Studio", "Missing or non-executable controller: %1").arg(program);

  // A controller still starting up may not have bound 8071 yet. Match its
  // executable and arguments, and keep a pidfd so PID reuse can't redirect a signal.
  const QString path = binary.canonicalFilePath();
  int match = -1;
  for (const QString &entry : QDir("/proc").entryList(QDir::Dirs | QDir::NoDotAndDotDot)) {
    const int pid = entry.toInt();
    if (pid <= 0)
      continue;
    const QString base = "/proc/" + entry;
    const QString exe = base + "/exe";
    if (QFile::symLinkTarget(exe) != path)
      continue;
    const int fd = syscall(SYS_pidfd_open, pid, 0);
    QFile args(base + "/cmdline");
    if (fd < 0 || match >= 0 || QFile::symLinkTarget(exe) != path ||
        !args.open(QIODevice::ReadOnly) || args.readAll().count('\0') != 1 ||
        syscall(SYS_pidfd_send_signal, fd, 0, nullptr, 0) != 0) {
      if (fd >= 0)
        ::close(fd);
      if (match >= 0)
        ::close(match);
      return QCoreApplication::translate("Studio", "Cannot manage the running z1_ctrl. Check for multiple instances or keyboard mode.");
    }
    match = fd;
  }
  if (match >= 0) {
    existing_ = new QSocketNotifier(match, QSocketNotifier::Read, this);
    connect(existing_, &QSocketNotifier::activated, this, [this] {
      finished(QCoreApplication::translate("Studio", "z1_ctrl exited"));
    });
    return {};
  }

  QUdpSocket probe;
  if (!probe.bind(QHostAddress::AnyIPv4, proto::CTRL_PORT, QUdpSocket::DontShareAddress))
    return QCoreApplication::translate("Studio", "UDP 8071 is busy. For Gazebo, select Use external controller.");
  probe.close();
  child_.setWorkingDirectory(binary.absolutePath());
  child_.start(binary.absoluteFilePath(), {});
  return {};
}

void LocalController::finished(const QString &error) {
  if (existing_) {
    existing_->setEnabled(false);
    ::close(existing_->socket());
    existing_->deleteLater();
    existing_ = nullptr;
  }
  const bool expected = stopping();
  shutdown_.stop();
  emit ended(expected ? QString() : error);
}

void LocalController::signalProcess(int signal) {
  if (existing_)
    syscall(SYS_pidfd_send_signal, existing_->socket(), signal, nullptr, 0);
  else if (child_.processId() > 0)
    ::kill(child_.processId(), signal);
}

void LocalController::stop() {
  if (stopping() || (!existing_ && child_.state() == QProcess::NotRunning))
    return;
  shutdown_.start();
  signalProcess(SIGINT);  // same cleanup path as Ctrl+C
}

LocalController::~LocalController() {
  // The GUI event loop has stopped. Allow the controller's one-second loop to exit.
  child_.disconnect(this);
  stop();
  if (existing_) {
    pollfd fd{int(existing_->socket()), POLLIN, 0};
    if (::poll(&fd, 1, 3000) == 0)
      signalProcess(SIGKILL);
    ::close(fd.fd);
  } else if (child_.state() != QProcess::NotRunning && !child_.waitForFinished(3000)) {
    child_.kill();
    child_.waitForFinished(1000);
  }
}
}  // namespace z1
#endif
