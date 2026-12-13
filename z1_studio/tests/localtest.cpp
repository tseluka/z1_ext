// Run a copy of this test as a stand-in z1_ctrl. Never use the real controller.
#include "Controller.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QProcess>
#include <QTemporaryDir>
#include <QThread>
#include <csignal>

namespace {
volatile std::sig_atomic_t interrupted = 0;
int fakeController() {
  std::signal(SIGINT, [](int) { interrupted = 1; });
  QUdpSocket socket;
  if (!socket.bind(QHostAddress::LocalHost, z1::proto::CTRL_PORT))
    return 2;
  QFile log("starts");
  if (!log.open(QIODevice::Append))
    return 3;
  log.write("1");
  log.close();
  z1::proto::RecvState state{};
  state.state = z1::proto::ArmFSMState::PASSIVE;
  for (int i = 0; i < 1000 && !interrupted; ++i) {
    if (!QFile::exists("silent"))
      socket.writeDatagram(reinterpret_cast<const char *>(&state), sizeof state,
                           QHostAddress::LocalHost, z1::proto::CLIENT_PORT);
    QThread::msleep(10);
  }
  return interrupted ? 0 : 4;
}

template <class Condition>
bool until(Condition condition, int ms = 2500) {
  QElapsedTimer timer;
  timer.start();
  while (!condition() && timer.elapsed() < ms) {
    QCoreApplication::processEvents();
    QThread::msleep(5);
  }
  return condition();
}
}  // namespace

#define CHECK(expr) do { if (!(expr)) { qCritical("Failed: %s", #expr); return 1; } } while (false)

int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  if (app.applicationName() == "z1_ctrl")
    return fakeController();
  CHECK(argc == 2);
  const QString assets = QFileInfo(argv[1]).absoluteFilePath();
  QTemporaryDir temp;
  CHECK(temp.isValid() && QDir::setCurrent(temp.path()));
  qputenv("XDG_CONFIG_HOME", temp.path().toUtf8());
  const QString dir = temp.filePath("z1_controller/build");
  const QString exe = dir + "/z1_ctrl";
  CHECK(QDir().mkpath("studio") && QDir().mkpath(dir));
  const QString host = "127.0.0.1";
  auto starts = [&] { return QFileInfo(dir + "/starts").size(); };
  z1::Controller studio(assets);
  CHECK(studio.ready());
  CHECK(!studio.connectLink(host) && !studio.linkOpen());
  CHECK(QFile::copy(app.applicationFilePath(), exe));
  QUdpSocket busy;
  CHECK(busy.bind(QHostAddress::LocalHost, z1::proto::CTRL_PORT));
  CHECK(!studio.connectLink(host) && !studio.linkOpen());
  busy.close();
  for (int i = 1; i <= 2; ++i) {
    CHECK(studio.connectLink(host));
    CHECK(!studio.connectLink(host));
    CHECK(until([&] { return studio.linkAlive(); }) && starts() == i);
    studio.disconnectLink();
    CHECK(until([&] { return !studio.linkStopping(); }));
  }

  QProcess manual;
  manual.setWorkingDirectory(dir);
  manual.start(exe, {});
  CHECK(until([&] { return starts() == 3; }));
  CHECK(studio.connectLink(host, false));
  CHECK(until([&] { return studio.linkAlive(); }));
  studio.disconnectLink();
  CHECK(manual.state() == QProcess::Running);
  CHECK(studio.connectLink(host));
  CHECK(until([&] { return studio.linkAlive(); }) && starts() == 3);
  studio.disconnectLink();
  CHECK(until([&] { return !studio.linkStopping() && manual.state() == QProcess::NotRunning; }));
  CHECK(manual.exitStatus() == QProcess::NormalExit && manual.exitCode() == 0);

  manual.start(exe, {});
  CHECK(until([&] { return starts() == 4; }));
  CHECK(studio.connectLink(host));
  manual.kill();
  CHECK(until([&] { return !studio.linkOpen(); }));

  QFile silent(dir + "/silent");
  CHECK(silent.open(QIODevice::WriteOnly));
  CHECK(studio.connectLink(host));
  CHECK(until([&] { return !studio.linkOpen() && !studio.linkStopping(); }, 6500));
  CHECK(starts() == 5 && silent.remove());

  manual.start(exe, {});
  CHECK(until([&] { return starts() == 6; }));
  CHECK(studio.connectLink(host));
  QTimer::singleShot(50, &app, &QCoreApplication::quit);
  app.exec();
  CHECK(!studio.linkOpen() && manual.waitForFinished(2000) && manual.exitCode() == 0);
  qInfo("Local controller checks passed");
}
