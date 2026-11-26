// Headless end-to-end check of the gamepad path (Linux): synthetic pad events -> PadJog ->
// Controller (Cartesian jog, gripper, rail) and the rail Uno protocol against a fake Uno on a pty.
//     z1_studio_padtest <assets_dir>
// Doesn't open a real gamepad's events (no buttons are pressed on it), but does open js0 if present.
#include <QCoreApplication>
#include <QTimer>
#include <QElapsedTimer>
#include <cstdio>
#include <pty.h>
#include <unistd.h>
#include <fcntl.h>
#include "../src/Controller.h"
#include "../src/PadJog.h"
using namespace z1;
static void spin(int ms) { QElapsedTimer t; t.start(); while (t.elapsed() < ms) QCoreApplication::processEvents(QEventLoop::AllEvents, 5); }
int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  Controller c(argv[1]);
  QObject::connect(&c, &Controller::notice, [](const QString &t) { std::printf("notice: %s\n", qPrintable(t)); });
  PadJog pad(&c);
  // mid-reach pose
  const double start[6] = {0.3, 1.2, -1.2, -0.3, 0.2, 0.1};
  for (int i = 0; i < 6; ++i) c.setDofTarget(J1 + i, start[i]);
  spin(3000);
  CartesianJog cj; QString e; Kinematics k; k.load(argv[1], &e); cj.init(&k, &e);
  auto tip = [&] { QVector<double> q(DofCount); for (int d = 0; d < DofCount; ++d) q[d] = c.dofValue(d); return cj.tipPose(q).column(3).toVector3D(); };
  QVector3D p0 = tip();
  pad.axis(1, -32767); spin(500); pad.axis(1, 0); spin(300);          // D-pad up: x+
  QVector3D p1 = tip();
  std::printf("x+: d = (%.4f %.4f %.4f)\n", p1.x() - p0.x(), p1.y() - p0.y(), p1.z() - p0.z());
  pad.button(0, true); spin(500); pad.button(0, false); spin(300);     // face top: z+
  QVector3D p2 = tip();
  std::printf("z+: d = (%.4f %.4f %.4f)\n", p2.x() - p1.x(), p2.y() - p1.y(), p2.z() - p1.z());
  pad.button(6, true); pad.axis(0, -32767); pad.button(6, false); spin(500); pad.axis(0, 0); spin(300);  // L2+left = roll+, L2 released mid-hold
  QVector3D p3 = tip();
  std::printf("roll+: tip d = (%.4f %.4f %.4f), J6 %.3f\n", p3.x() - p2.x(), p3.y() - p2.y(), p3.z() - p2.z(), c.dofValue(J6));
  double g0 = c.dofValue(Gripper); pad.button(3, true); spin(300); pad.button(3, false); spin(200);
  std::printf("gripper (face left): %.3f -> %.3f\n", g0, c.dofValue(Gripper));
  // fake Uno on a pty
  int m, s; char name[128]; openpty(&m, &s, name, nullptr, nullptr);
  fcntl(m, F_SETFL, O_NONBLOCK);
  c.connectRail(name);
  write(m, "ready: hold j / k\r\n", 19);
  spin(200);
  std::printf("rail ready %d\n", c.railReady());
  double r0 = c.dofValue(Rail);
  pad.button(5, true); spin(400);
  c.jog(Rail, 1, Controller::KeySource);  // key x held too
  pad.button(5, false); spin(200);         // pad release: key still holds
  c.jog(Rail, 0, Controller::KeySource); spin(200);
  pad.button(4, true); spin(200); pad.button(4, false); spin(200);
  char buf[512]; int n = read(m, buf, sizeof buf - 1); buf[n > 0 ? n : 0] = 0;
  std::printf("rail %.3f -> %.3f, Uno got: %s\n", r0, c.dofValue(Rail), buf);
  c.disconnectRail(); spin(50);
  n = read(m, buf, sizeof buf - 1); buf[n > 0 ? n : 0] = 0;
  std::printf("after disconnect: %s\n", buf);
}
