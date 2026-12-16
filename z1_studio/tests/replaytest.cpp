// Exercise the actual UDP stream against an isolated loopback echo controller.
#include "Controller.h"
#include <QCoreApplication>
#include <QTemporaryDir>
#include <QThread>
#include <QProcess>
#include <QFile>
#include <cmath>
#include <fcntl.h>
#include <pty.h>
#include <unistd.h>

using namespace z1;
using namespace z1::proto;
#define CHECK(expr) do { if (!(expr)) { fprintf(stderr, "Line %d failed: %s\n", __LINE__, #expr); return 1; } } while (false)

static void spin(int ms) {
  QElapsedTimer t;
  t.start();
  while (t.elapsed() < ms) {
    QCoreApplication::processEvents();
    QThread::msleep(1);
  }
}

int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  QTemporaryDir dir;
  CHECK(argc == 2 && dir.isValid());
  qputenv("XDG_CONFIG_HOME", dir.path().toUtf8());
  QUdpSocket fake;
  CHECK(fake.bind(QHostAddress::LocalHost, CTRL_PORT));
  RecvState state{};
  state.state = ArmFSMState::JOINTCTRL;
  bool silent = false;
  QVector<SendCmd> packets;
  QObject::connect(&fake, &QUdpSocket::readyRead, [&] {
    while (fake.hasPendingDatagrams()) {
      SendCmd cmd{};
      if (fake.readDatagram(reinterpret_cast<char *>(&cmd), sizeof cmd) != sizeof cmd) continue;
      if (cmd.track) {
        packets.append(cmd);
        for (int j = 0; j < 7; ++j)
          state.jointState[j].Pos = cmd.valueUnion.jointCmd[j].Pos;
      }
      if (!silent)
        fake.writeDatagram(reinterpret_cast<const char *>(&state), sizeof state, QHostAddress::LocalHost, CLIENT_PORT);
    }
  });

  Controller c(argv[1]);
  CHECK(c.ready());
  c.useTakesDir(dir.path(), false);
  QString notice;
  QObject::connect(&c, &Controller::notice, [&](QString s) { notice = s; });
  Take t;
  for (int i = 0; i <= 100; ++i) {
    std::array<double, 14> row{};
    const double angle = i * 2 * M_PI / 100;
    row[0] = 0.025 * (1 - std::cos(angle));
    row[7] = 0.025 * std::sin(angle) * 2 * M_PI / (100 * DT);
    row[6] = -row[0];
    row[13] = -row[7];
    t.arm.append(row);
    t.rail.append({i * 0.0002, 0.05});
  }
  const QString name = "long_local_take";
  QString err;
  CHECK(trajfile::write(dir.path(), name, t, &err));
  CHECK(c.connectLink("127.0.0.1", false));
  spin(100);
  CHECK(c.linkAlive() && !packets.empty());
  int master, slave;
  char device[128];
  CHECK(openpty(&master, &slave, device, nullptr, nullptr) == 0);
  fcntl(master, F_SETFL, O_NONBLOCK);
  CHECK(c.connectRail(device));
  CHECK(write(master, "ready: hold j / k\r\n", 19) == 19);
  spin(100);
  CHECK(c.railReady());

  packets.clear();
  CHECK(c.loadTake(name));
  c.seek(0.2);
  c.play();
  spin(70);
  c.pause();
  CHECK(c.previewVisible() && !c.playing() && c.playPosition() > 0.2);
  c.jog(Rail, 1);
  c.startRecording();
  CHECK(!c.recording());
  c.endPreview();
  c.requestReplay();
  CHECK(c.confirming());
  c.confirmReplay(false);
  spin(50);
  CHECK(!c.executing() && packets.size() > 10);
  for (const auto &p : packets)
    for (const auto &j : p.valueUnion.jointCmd) CHECK(j.Pos == 0 && j.W == 0);
  CHECK(c.dofValue(Rail) == 0);
  for (const auto &data : {"", "0, x,\n", "0,nan,0,0,0,0,0,0,0,0,0,0,0,0,0,\n"}) {
    QFile f(dir.filePath("Traj_bad.csv"));
    CHECK(f.open(QIODevice::WriteOnly));
    f.write(data);
    f.close();
    CHECK(!c.loadTake("bad"));
  }
  for (int i = 0; i < 5; ++i) {
    Take bad = t;
    if (i == 0) bad.arm[5][0] = 4;
    if (i == 1) bad.arm[5][7] = 5;
    if (i == 2) bad.arm[5][0] = 0.15;
    if (i == 3) for (auto &row : bad.arm) row[0] += 0.2;
    if (i == 4) bad.arm.resize(1);
    CHECK(trajfile::write(dir.path(), "bad", bad, &err) && c.loadTake("bad"));
    notice.clear();
    c.requestReplay();
    CHECK(!notice.isEmpty() && !c.confirming() && !c.executing());
    if (i == 3) CHECK(notice.contains("J1"));
  }
  CHECK(c.loadTake(name));
  auto start = [&] {
    c.requestReplay();
    c.confirmReplay(true);
    return c.executing();
  };
  packets.clear();
  CHECK(start());
  c.seek(0.2);
  c.startRecording();
  c.backToStart();
  c.calibrate(true);
  c.jog(Rail, 1);
  c.cartJog(0, 1);
  c.setDofTarget(J3, -1);
  CHECK(!c.recording() && !c.loadTake("bad") && c.playPosition() == 0);
  spin(800);
  CHECK(!c.executing() && c.playPosition() >= 0.4 && c.dofValue(Rail) == 0);
  int index = 1;
  for (const auto &p : packets) {
    const auto &j = p.valueUnion.jointCmd;
    CHECK(p.state == ArmFSMState::JOINTCTRL && j[2].Pos == 0);
    if (index == 1 && j[0].Pos == 0) continue;
    if (index > 100) { CHECK(j[0].Pos == 0 && j[0].W == 0); continue; }
    CHECK(std::abs(j[0].Pos - t.arm[index][0]) < 1e-6);
    CHECK(std::abs(j[0].W - t.arm[index][7]) < 1e-6);
    CHECK(std::abs(j[6].Pos - t.arm[index][6]) < 1e-6);
    ++index;
  }
  CHECK(index == 101);
  char buffer[512];
  const int count = read(master, buffer, sizeof buffer);
  CHECK(count > 0);
  for (int i = 0; i < count; ++i) CHECK(buffer[i] == 's');
  c.disconnectRail();
  close(master);
  close(slave);

  CHECK(start());
  spin(320);
  CHECK(c.dofValue(J1) > 0.01);
  c.stopReplay();
  const double held = c.dofValue(J1);
  spin(100);
  CHECK(!c.executing() && c.dofValue(J1) == held && packets.last().valueUnion.jointCmd[0].W == 0);
  c.resetDof(J1);
  c.resetDof(Gripper);
  spin(500);
  CHECK(start());
  QThread::msleep(65);
  spin(50);
  CHECK(!c.executing() && c.playPosition() == 0);
  CHECK(start());
  state.state = ArmFSMState::PASSIVE;
  spin(60);
  CHECK(!c.executing());
  state.state = ArmFSMState::JOINTCTRL;
  spin(100);
  CHECK(start());
  silent = true;
  spin(180);
  CHECK(!c.linkAlive() && !c.executing());
  silent = false;
  spin(250);
  CHECK(c.linkAlive() && !c.executing() && c.playPosition() == 0);
  CHECK(start());
  c.disconnectLink();
  CHECK(!c.executing() && !c.linkOpen());
  c.startRecording();
  CHECK(c.recording() && !c.loadTake(name));
  c.stopRecording();
  puts("Connected playback checks passed");

  // Optional: run the existing link test with this same fake, never a real controller.
  if (qEnvironmentVariableIsSet("Z1_TEST_LINK")) {
    QTimer heartbeat;
    QObject::connect(&heartbeat, &QTimer::timeout, [&] {
      fake.writeDatagram(reinterpret_cast<const char *>(&state), sizeof state, QHostAddress::LocalHost, CLIENT_PORT);
    });
    heartbeat.start(10);
    QProcess link;
    link.start(app.applicationDirPath() + "/z1_studio_linktest", {"127.0.0.1"});
    CHECK(link.waitForStarted());
    spin(9000);
    CHECK(link.state() == QProcess::NotRunning && link.exitStatus() == QProcess::NormalExit && link.exitCode() == 0);
    puts("Loopback link checks passed");
  }
}
