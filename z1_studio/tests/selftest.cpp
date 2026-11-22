// Headless checks for the parts that don't need a GPU: model loading, forward kinematics,
// teach-file round trip, protocol layout.
//     z1_studio_selftest <assets_dir> [q1 .. q6]   prints the flange pose for the given joints
#include <QCoreApplication>
#include <QDir>
#include <QTemporaryDir>
#include <QtMath>
#include <cstdio>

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
  std::printf("SendCmd %zu bytes, RecvState %zu bytes\n", sizeof(z1::proto::SendCmd), sizeof(z1::proto::RecvState));
  return fail;
}
