// Headless checks for the parts that don't need a GPU: model loading, forward kinematics,
// teach-file round trip, protocol layout.
//     z1_studio_selftest <assets_dir> [q1 .. q6]   prints the flange pose for the given joints
#include <QCoreApplication>
#include <QDir>
#include <QTemporaryDir>
#include <QtMath>
#include <cstdio>

#include "../src/CartesianJog.h"
#include "../src/Kinematics.h"
#include "../src/TrajFile.h"
#include "../src/Z1Protocol.h"

int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s <assets_dir> [q1..q6]\n", argv[0]);
    return 2;
  }
  z1::Kinematics kin;
  QString err;
  if (!kin.load(argv[1], &err)) {
    std::fprintf(stderr, "load: %s\n", qPrintable(err));
    return 1;
  }
  std::printf("links %lld, joints %lld\n", (long long)kin.links().size(), (long long)kin.joints().size());

  QVector<double> q(z1::DofCount, 0.0);
  for (int i = 0; i < 6 && i + 2 < argc; ++i)
    q[z1::J1 + i] = QString(argv[i + 2]).toDouble();
  const auto pose = kin.forward(q);
  // link06 frame relative to link00 (the arm base): what Z1Model::forwardKinematics(q, 6) returns
  int base = -1, l6 = -1;
  for (int i = 0; i < kin.links().size(); ++i) {
    if (kin.links()[i].name == "link00") base = i;
    if (kin.links()[i].name == "link06") l6 = i;
  }
  const QMatrix4x4 T = pose[base].inverted() * pose[l6];
  std::printf("T(link00 -> link06):\n");
  for (int r = 0; r < 4; ++r)
    std::printf("  % .4f % .4f % .4f % .4f\n", T(r, 0), T(r, 1), T(r, 2), T(r, 3));

  int fail = 0;
  // dof mapping for links
  for (int i = 0; i < kin.links().size(); ++i)
    std::printf("  %-14s dof %d\n", qPrintable(kin.links()[i].name), kin.dofForLink(i));

  // teach file round trip
  QTemporaryDir tmp;
  z1::Take t;
  for (int i = 0; i < 60; ++i) {
    std::array<double, 14> r{};
    for (int k = 0; k < 14; ++k) r[k] = 0.001 * i * (k + 1) - 0.5;
    t.arm.append(r);
    t.rail.append({0.001 * i, 0.25});
  }
  if (!z1::trajfile::write(tmp.path(), "rt_test", t, &err)) { std::printf("write: %s\n", qPrintable(err)); ++fail; }
  z1::Take back;
  if (!z1::trajfile::read(tmp.path(), "rt_test", &back, &err)) { std::printf("read: %s\n", qPrintable(err)); ++fail; }
  if (back.arm.size() != t.arm.size() || back.rail.size() != t.rail.size()) { std::printf("size mismatch\n"); ++fail; }
  for (int i = 0; i < back.arm.size() && !fail; ++i)
    for (int k = 0; k < 14; ++k)
      if (std::abs(back.arm[i][k] - t.arm[i][k]) > 1e-6) { std::printf("value mismatch\n"); ++fail; break; }
  std::printf("traj round trip: %s, names %s\n", fail ? "FAIL" : "ok",
              qPrintable(z1::trajfile::list(tmp.path()).join(",")));

  // Cartesian jog: hold each axis 0.5 s from a mid-reach pose, release, let it settle. The tips must
  // move by the ramped distance along that axis only (base frame), orientation held / turned about it.
  z1::CartesianJog cj;
  if (!cj.init(&kin, &err)) { std::printf("cartesian: %s\n", qPrintable(err)); ++fail; }
  const double vmax[z1::DofCount] = {0.2, 1.5, 1.5, 1.5, 2.0, 2.0, 2.5, 3.0};
  const double amax[z1::DofCount] = {0, 12, 12, 12, 16, 16, 20, 0};
  const double dt = 0.004;
  // 0.1 s ramp up, cruise, ramp down at twice the rate: speed * (hold - 0.05 + 0.025)
  const double hold = 0.5, wantPos = 0.2 * (hold - 0.025), wantOri = 0.3 * (hold - 0.025);
  for (int axis = 0; axis < 6; ++axis)
    for (int dir : {+1, -1}) {
      QVector<double> cq(z1::DofCount, 0.0), cv(z1::DofCount, 0.0);
      const double start[6] = {0.3, 1.2, -1.2, -0.3, 0.2, 0.1};
      for (int i = 0; i < 6; ++i) cq[z1::J1 + i] = start[i];
      const QMatrix4x4 T0 = cj.tipPose(cq);
      cj.reset();
      cj.setDir(axis, dir);
      int ticks = 0, blocked = -1;
      for (; ticks < 2000 && (ticks < hold / dt || cj.active()); ++ticks) {
        if (ticks == int(hold / dt)) cj.setDir(axis, 0);
        blocked = qMax(blocked, cj.step(cq, cv, dt, vmax, amax));
      }
      const QMatrix4x4 T1 = cj.tipPose(cq);
      const QVector3D dp = T1.column(3).toVector3D() - T0.column(3).toVector3D();
      const QQuaternion R0 = QQuaternion::fromRotationMatrix(T0.toGenericMatrix<3, 3>());
      const QQuaternion R1 = QQuaternion::fromRotationMatrix(T1.toGenericMatrix<3, 3>());
      QVector3D rax; float rdeg;
      (R1 * R0.conjugated()).getAxisAndAngle(&rax, &rdeg);
      const QVector3D dr = rax * float(qDegreesToRadians(rdeg));
      QVector3D wantDp, wantDr;
      if (axis < 3) wantDp[axis] = float(dir * wantPos); else wantDr[axis - 3] = float(dir * wantOri);
      // Off the axis: < 1 mm / 0.3°. Along it, near a singularity the joint acceleration cap can
      // stop the tips a few mm late; the line itself must hold.
      const double ep = (dp - wantDp).length(), er = (dr - wantDr).length();
      QVector3D offP = dp, offR = dr;
      if (axis < 3) offP[axis] = 0; else offR[axis - 3] = 0;
      const bool ok = offP.length() < 0.001 && offR.length() < 0.005 && ep < 0.005 && er < 0.01 &&
                      blocked < 0 && ticks < 2000;
      std::printf("cartesian %-5s %+d: dp (% .4f % .4f % .4f) dr (% .4f % .4f % .4f) err %.4f m %.4f rad, %d ticks: %s\n",
                  z1::CartesianJog::axisName(axis), dir, dp.x(), dp.y(), dp.z(), dr.x(), dr.y(), dr.z(), ep, er,
                  ticks, ok ? "ok" : "FAIL");
      fail += !ok;
    }
  std::printf("SendCmd %zu bytes, RecvState %zu bytes\n", sizeof(z1::proto::SendCmd), sizeof(z1::proto::RecvState));
  return fail;
}
