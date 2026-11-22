// Headless check of the live link against sim_ctrl / z1_ctrl in SDK mode (run without `k`):
//     z1_studio_linktest [ip]
// Mirrors the arm for 1 s, takes joint control, swings J1 by +0.3 rad and back over 4 s, holds,
// releases. Prints the arm's state along the way.
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QTimer>
#include <cmath>
#include <cstdio>

#include "../src/Z1Link.h"

int main(int argc, char **argv) {
  QCoreApplication app(argc, argv);
  z1::Z1Link link;
  QString err;
  if (!link.open(argc > 1 ? argv[1] : "127.0.0.1", &err)) {
    std::fprintf(stderr, "%s\n", qPrintable(err));
    return 1;
  }
  QElapsedTimer t;
  t.start();
  std::array<double, 7> q0{}, q{}, dq{};
  bool started = false;
  double lastPrint = -1;
  QTimer tick;
  tick.setTimerType(Qt::PreciseTimer);
  QObject::connect(&tick, &QTimer::timeout, [&] {
    const double s = t.elapsed() / 1000.0;
    if (s > 1.0 && !started) {
      if (!link.alive()) {
        std::printf("no state from the controller after 1 s\n");
        app.exit(1);
        return;
      }
      q0 = q = link.q();
      dq = {};
      link.takeControl();
      started = true;
    }
    if (started && link.phase() == z1::Z1Link::Phase::Tracking) {
      const double u = std::clamp((s - 1.5) / 4.0, 0.0, 1.0);     // 0..1 over 4 s
      q = q0;
      q[0] = q0[0] + 0.3 * std::sin(M_PI * u);
      dq = {};
      dq[0] = (s > 1.5 && s < 5.5) ? 0.3 * M_PI / 4.0 * std::cos(M_PI * u) : 0.0;
    }
    if (s > 6.5 && link.phase() == z1::Z1Link::Phase::Tracking)
      link.release();
    link.tick(q, dq);
    if (s - lastPrint >= 0.5) {
      lastPrint = s;
      const auto a = link.q();
      std::printf("t=%4.1f phase=%d alive=%d arm=%-10s cmdJ1=% .3f armJ1=% .3f J2=% .3f J3=% .3f\n", s,
                  int(link.phase()), link.alive(), z1::proto::stateName(link.armState()), q[0], a[0],
                  a[1], a[2]);
      std::fflush(stdout);
    }
    if (s > 8.0)
      app.exit(link.hasState() ? 0 : 1);
  });
  tick.start(4);
  return app.exec();
}
