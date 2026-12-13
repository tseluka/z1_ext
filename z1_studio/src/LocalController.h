#pragma once

#include <QObject>

#ifdef Q_OS_LINUX
#include <QProcess>
#include <QSocketNotifier>
#include <QTimer>

namespace z1 {
// One local SDK session, including a z1_ctrl started manually before Connect.
class LocalController : public QObject {
  Q_OBJECT
public:
  LocalController();
  ~LocalController() override;
  QString start(const QString &program);
  void stop();
  bool stopping() const { return shutdown_.isActive(); }

signals:
  void ended(const QString &error);

private:
  void finished(const QString &error);
  void signalProcess(int signal);
  QProcess child_;
  QSocketNotifier *existing_ = nullptr;
  QTimer shutdown_;
};
}  // namespace z1
#endif
