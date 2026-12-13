// UI self-test (Z1_STUDIO_UITEST=<dir>): drives the real window with synthetic mouse events
// (drag J2, J4, the carriage; record, save, reload, play) and prints the resulting joint values.
// Takes are written to <dir>; screenshots go there too. Exit code = number of failed checks.
#include "UiSelfTest.h"

#include <QCoreApplication>
#include <QDir>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QQuickItem>
#include <QQuickWindow>
#include <QTimer>
#include <QVariant>
#include <QtMath>

#include <algorithm>
#include <cstdio>
#include <functional>
#include <memory>

#include "Controller.h"

namespace z1 {
namespace {
struct Runner {
  QQuickWindow *win;
  QQuickItem *view;
  Controller *studio;
  QString dir;
  int fails = 0;
  bool j4Grabbable = true;
  QList<std::function<int()>> steps;   // each returns ms to wait before the next

  QPointF linkPoint(const char *link, const char *child, double t) {
    int a = -1, b = -1;
    for (int i = 0; i < studio->linkCount(); ++i) {
      if (studio->linkName(i) == QLatin1String(link)) a = i;
      if (studio->linkName(i) == QLatin1String(child)) b = i;
    }
    QVariant ret;
    QMetaObject::invokeMethod(view, "linkScreenPoint", Q_RETURN_ARG(QVariant, ret),
                              Q_ARG(QVariant, a), Q_ARG(QVariant, b), Q_ARG(QVariant, t));
    return ret.toPointF();
  }
  int dofUnder(QPointF p) {
    QVariant ret;
    QMetaObject::invokeMethod(view, "pickDof", Q_RETURN_ARG(QVariant, ret), Q_ARG(QVariant, p.x()),
                              Q_ARG(QVariant, p.y()));
    return ret.toMap().value("dof", -1).toInt();
  }
  void mouse(QEvent::Type type, QPointF p, Qt::MouseButtons buttons) {
    QMouseEvent e(type, p, win->mapToGlobal(p), type == QEvent::MouseMove ? Qt::NoButton : Qt::LeftButton,
                  buttons, Qt::NoModifier);
    QCoreApplication::sendEvent(win, &e);
  }
  // press at p, move in 20 steps by delta, hold the button for holdMs, release
  // (onRelease runs right after the release, e.g. to note where the joint was let go)
  void drag(QPointF p, QPointF delta, int holdMs, std::function<void()> onRelease = {}) {
    mouse(QEvent::MouseMove, p, Qt::NoButton);
    mouse(QEvent::MouseButtonPress, p, Qt::LeftButton);
    for (int i = 1; i <= 20; ++i)
      mouse(QEvent::MouseMove, p + delta * (i / 20.0), Qt::LeftButton);
    QTimer::singleShot(holdMs, win, [this, p, delta, onRelease] {
      mouse(QEvent::MouseButtonRelease, p + delta, Qt::NoButton);
      if (onRelease)
        onRelease();
    });
  }
  void key(QEvent::Type type, int k, bool autoRepeat = false) {
    QKeyEvent e(type, k, Qt::NoModifier, QString(), autoRepeat);
    QCoreApplication::sendEvent(win, &e);
  }
  // hold a key for ms, with auto-repeat press/release pairs every 30 ms like a real keyboard
  void holdKey(int k, int ms) {
    key(QEvent::KeyPress, k);
    for (int t = 30; t < ms; t += 30)
      QTimer::singleShot(t, win, [this, k] {
        key(QEvent::KeyRelease, k, true);
        key(QEvent::KeyPress, k, true);
      });
    QTimer::singleShot(ms, win, [this, k] { key(QEvent::KeyRelease, k); });
  }
  static QQuickItem *findItem(QQuickItem *item, const QString &name) {
    if (!item) return nullptr;
    if (item->objectName() == name) return item;
    for (QQuickItem *c : item->childItems())
      if (QQuickItem *hit = findItem(c, name)) return hit;
    return nullptr;
  }
  QPointF itemCenter(const QString &name) {
    auto *it = findItem(win->contentItem(), name);
    return it ? it->mapToScene(QPointF(it->width() / 2, it->height() / 2)) : QPointF();
  }
  QPointF sliderCenter(int dof) {
    auto *sl = findItem(win->contentItem(), QString("dofSlider_%1").arg(dof));
    return sl ? sl->mapToScene(QPointF(sl->width() / 2, sl->height() / 2)) : QPointF();
  }
  double sliderWidth(int dof) {
    auto *sl = findItem(win->contentItem(), QString("dofSlider_%1").arg(dof));
    return sl ? sl->width() : 1;
  }
  void check(bool ok, const QString &what) {
    std::printf("%s  %s\n", ok ? "ok  " : "FAIL", qPrintable(what));
    std::fflush(stdout);
    fails += !ok;
  }
  void shot(const QString &name) { win->grabWindow().save(QDir(dir).filePath(name)); }
};
}  // namespace

void startUiSelfTest(QQuickWindow *win, Controller *studio, const QString &dir) {
  auto r = std::make_shared<Runner>();
  r->win = win;
  r->view = win->findChild<QQuickItem *>("robotView");
  r->studio = studio;
  r->dir = dir;
  QDir().mkpath(dir);
  studio->useTakesDir(dir, false);   // don't touch the user's saved folder
  studio->setSpeedScale(1.0);
  auto before = std::make_shared<QVector<double>>();
  auto snap = [r, before] {
    before->clear();
    for (int d = 0; d < DofCount; ++d) before->append(r->studio->dofValue(d));
  };
  auto moved = [r, before](int d) { return r->studio->dofValue(d) - before->at(d); };

  // Sliders: a click moves nothing; a drag moves by the distance dragged.
  auto resetFrom = std::make_shared<double>(0);
  r->steps << [r, snap] {
    snap();
    r->check(!r->sliderCenter(J2).isNull(), "J2 slider found");
    const QPointF c = r->sliderCenter(J2) + QPointF(r->sliderWidth(J2) * 0.4, 0);   // far from the handle
    r->mouse(QEvent::MouseButtonPress, c, Qt::LeftButton);
    QTimer::singleShot(300, r->win, [r, c] { r->mouse(QEvent::MouseButtonRelease, c, Qt::NoButton); });
    return 700;
  } << [r, moved, snap] {
    r->check(std::abs(moved(J2)) < 1e-9, QString("click on the J2 track doesn't jump (%1 rad)").arg(moved(J2), 0, 'g', 3));
    snap();
    const QPointF c = r->sliderCenter(J2);
    r->mouse(QEvent::MouseButtonPress, c, Qt::LeftButton);
    for (int i = 1; i <= 10; ++i)
      r->mouse(QEvent::MouseMove, c + QPointF(6 * i, 0), Qt::LeftButton);
    QTimer::singleShot(1500, r->win, [r, c] { r->mouse(QEvent::MouseButtonRelease, c + QPointF(60, 0), Qt::NoButton); });
    return 1900;
  } << [r, moved, resetFrom] {
    const double range = r->studio->dofMax(J2) - r->studio->dofMin(J2);
    // the visual track is a bit narrower than the item, so allow some slack
    const double expect = 60.0 / r->sliderWidth(J2) * range;
    r->check(moved(J2) > expect * 0.9 && moved(J2) < expect * 1.4,
             QString("drag 60 px on the J2 slider: +%1 rad (≈ %2)").arg(moved(J2), 0, 'f', 3).arg(expect, 0, 'f', 3));
    // Reset button on the row: J2 back to 0 at the speed limit, not in one jump.
    const QPointF b = r->itemCenter("dofReset_2");
    r->check(!b.isNull(), "J2 reset button found");
    *resetFrom = r->studio->dofValue(J2);
    r->mouse(QEvent::MouseButtonPress, b, Qt::LeftButton);
    r->mouse(QEvent::MouseButtonRelease, b, Qt::NoButton);
    return 150;
  } << [r, resetFrom] {
    const double q = r->studio->dofValue(J2);
    r->check(std::abs(r->studio->dofTarget(J2)) < 1e-9 && q > 1e-3 && q < *resetFrom - 1e-3,
             QString("reset: J2 moving to 0 gradually (%1 -> %2 rad after 150 ms)").arg(*resetFrom, 0, 'f', 3).arg(q, 0, 'f', 3));
    return 2500;
  } << [r] {
    r->check(std::abs(r->studio->dofValue(J2)) < 1e-3,
             QString("reset: J2 at 0 (%1 rad)").arg(r->studio->dofValue(J2), 0, 'f', 4));
    return 100;
  };

  // Keyboard jog (z1_ctrl joint-mode keys): 0.5 rad/s while held, stop on release.
  auto keyAt = std::make_shared<double>(0);
  r->steps << [r, snap] {
    snap();
    r->holdKey(Qt::Key_Q, 1000);
    return 1000 + 5;
  } << [r, moved, keyAt] {
    *keyAt = r->studio->dofValue(J1);
    r->check(moved(J1) > 0.42 && moved(J1) < 0.52, QString("hold q 1 s: J1 +%1 rad (z1_ctrl: 0.5 rad/s)").arg(moved(J1), 0, 'f', 3));
    r->check(std::abs(moved(J2)) < 1e-9, "q moves only J1");
    return 300;
  } << [r, keyAt, snap] {
    r->check(std::abs(r->studio->dofValue(J1) - *keyAt) < 0.01,
             QString("J1 stops on key release (%1 rad after)").arg(r->studio->dofValue(J1) - *keyAt, 0, 'f', 4));
    snap();
    r->holdKey(Qt::Key_A, 1000);
    return 1300;
  } << [r, moved, snap] {
    r->check(moved(J1) < -0.42, QString("hold a: J1 %1 rad").arg(moved(J1), 0, 'f', 3));
    snap();
    r->holdKey(Qt::Key_X, 1000);
    return 1500;
  } << [r, moved, snap] {
    r->check(moved(Rail) > 0.1 && moved(Rail) < 0.2, QString("hold x: rail +%1 m (0.2 m/s, 0.5 m/s²)").arg(moved(Rail), 0, 'f', 3));
    snap();
    r->holdKey(Qt::Key_Up, 500);
    return 800;
  } << [r, moved] {
    r->check(moved(Gripper) < -0.4, QString("hold up: gripper %1 rad").arg(moved(Gripper), 0, 'f', 3));
    r->holdKey(Qt::Key_Equal, 50);        // calibration: carriage to the - limit
    r->holdKey(Qt::Key_QuoteLeft, 50);    // back to start: all joints 0
    return 4500;
  } << [r] {
    double maxJ = 0;
    for (int d = J1; d < DofCount; ++d)
      maxJ = std::max(maxJ, std::abs(r->studio->dofValue(d)));
    r->check(maxJ < 1e-6, QString("` homes every joint (max |q| %1)").arg(maxJ, 0, 'g', 3));
    r->check(std::abs(r->studio->dofValue(Rail) + 0.498) < 1e-6,
             QString("= sends the carriage to -0.498 m (%1)").arg(r->studio->dofValue(Rail), 0, 'f', 4));
    r->studio->setDofTarget(Rail, 0.0);
    return 3000;
  };

  // Release stop: whip the upper arm far, let go after 150 ms; the joint must stop right there.
  auto atRelease = std::make_shared<double>(0);
  r->steps << [r, snap, atRelease] {
    snap();
    r->drag(r->linkPoint("link02", "link03", 0.5), QPointF(0, -250), 150,
            [r, atRelease] { *atRelease = r->studio->dofValue(J2); });
    return 500;
  } << [r, moved, atRelease] {
    const double during = *atRelease - (r->studio->dofValue(J2) - moved(J2));
    const double after = r->studio->dofValue(J2) - *atRelease;
    r->check(std::abs(during) > 0.05, QString("joint moves while held (%1 rad)").arg(during, 0, 'f', 3));
    r->check(std::abs(after) < 0.035, QString("stops on release (%1 rad after)").arg(after, 0, 'f', 4));
    r->check(std::abs(r->studio->dofTarget(J2) - r->studio->dofValue(J2)) < 1e-6,
             "at rest at the brake point");
    return 100;
  };
  r->steps << [r, snap] {   // J2: grab the upper arm and pull it up
    snap();
    r->drag(r->linkPoint("link02", "link03", 0.5), QPointF(0, -120), 1100);
    return 1500;
  } << [r, moved, snap] {
    r->check(std::abs(moved(J2)) > 0.2, QString("drag upper arm moves J2 (%1 rad)").arg(moved(J2), 0, 'f', 3));
    r->check(std::abs(moved(J1)) < 1e-6 && std::abs(moved(J3)) < 1e-6, "only J2 moved");
    r->shot("ui_1_j2.png");
    snap();
    r->j4Grabbable = r->dofUnder(r->linkPoint("link04", "link05", 0.5)) == J4;
    r->drag(r->linkPoint("link04", "link05", 0.5), QPointF(0, 90), 1100);   // wrist pitch
    return 1500;
  } << [r, moved, snap] {
    if (r->j4Grabbable)
      r->check(std::abs(moved(J4)) > 0.1, QString("drag link04 moves J4 (%1 rad)").arg(moved(J4), 0, 'f', 3));
    else
      std::printf("skip  drag link04: the part isn't under the pointer at this window size\n");
    snap();
    r->drag(r->linkPoint("carriage", "link00", 0.0), QPointF(160, 0), 3000);
    return 3600;
  } << [r, moved, snap] {
    r->check(std::abs(moved(Rail)) > 0.05, QString("drag carriage moves the rail (%1 m)").arg(moved(Rail), 0, 'f', 3));
    r->shot("ui_2_moved.png");
    // record: start, drag J2 back down, stop
    r->studio->startRecording();
    snap();
    r->drag(r->linkPoint("link02", "link03", 0.5), QPointF(0, 120), 1600);
    return 2000;
  } << [r] {
    r->studio->stopRecording();
    r->check(r->studio->hasPendingTake(), QString("recorded %1 s").arg(r->studio->pendingSeconds(), 0, 'f', 2));
    const QString err = r->studio->saveTake("uitest", true);
    r->check(err.isEmpty(), "saved Traj_uitest.csv " + err);
    r->check(r->studio->takes().contains("uitest"), "take listed");
    r->check(r->studio->loadTake("uitest"), "take loads");
    r->studio->play();
    return 600;
  } << [r] {
    r->check(r->studio->playing() && r->studio->playPosition() > 0.2,
             QString("playing (%1 s)").arg(r->studio->playPosition(), 0, 'f', 2));
    r->shot("ui_3_play.png");
    return 2500;
  } << [r] {
    r->check(!r->studio->playing(), "playback finished");
    std::printf("%d failed\n", r->fails);
    QCoreApplication::exit(r->fails);
    return 0;
  };

  // Live mode against z1_ctrl / sim_ctrl (Z1_STUDIO_UITEST_LIVE=<ip>): replaces the offline end.
  const QString liveHost = qEnvironmentVariable("Z1_STUDIO_UITEST_LIVE");
  // (the live steps reuse atRelease from the offline release check)
  if (!liveHost.isEmpty()) {
    r->steps.removeLast();
    r->steps << [r, liveHost] {
      r->studio->closeTake();
      r->studio->setLive(true);
      r->check(r->studio->connectLink(liveHost, false), "link opened to " + liveHost);
      return 1500;
    } << [r, snap] {
      r->check(r->studio->linkAlive(), "arm state received: " + r->studio->linkStatus());
      r->check(r->studio->controlling(), "connecting takes control: " + r->studio->linkStatus());
      double gap = 0;
      for (int d = J1; d <= J6; ++d)
        gap = std::max(gap, std::abs(r->studio->dofValue(d) - r->studio->dofActual(d)));
      r->check(gap < 0.03, QString("control starts at the arm's pose (gap %1 rad)").arg(gap, 0, 'f', 4));
      snap();
      r->studio->startRecording();
      r->drag(r->linkPoint("link02", "link03", 0.5), QPointF(0, -120), 1500);
      return 3000;
    } << [r, moved] {
      r->studio->stopRecording();
      const double armMoved = r->studio->dofActual(J2) - r->studio->dofValue(J2);
      r->check(std::abs(moved(J2)) > 0.2, QString("command J2 moved %1 rad").arg(moved(J2), 0, 'f', 3));
      r->check(std::abs(armMoved) < 0.05, QString("arm follows (|arm - cmd| = %1 rad)").arg(std::abs(armMoved), 0, 'f', 3));
      r->check(r->studio->hasPendingTake(), QString("live take recorded (%1 s)").arg(r->studio->pendingSeconds(), 0, 'f', 2));
      r->check(r->studio->saveTake("uitest_live", true).isEmpty(), "live take saved");
      r->shot("ui_4_live.png");
      return 100;
    } << [r, atRelease] {   // whip and let go: the Gazebo arm must stop where it was let go
      r->drag(r->linkPoint("link02", "link03", 0.5), QPointF(0, 250), 150,
              [r, atRelease] { *atRelease = r->studio->dofValue(J2); });
      return 800;
    } << [r, atRelease] {
      const double cmdAfter = r->studio->dofValue(J2) - *atRelease;
      const double armGap = r->studio->dofActual(J2) - r->studio->dofValue(J2);
      r->check(std::abs(cmdAfter) < 0.035, QString("live: command stops on release (%1 rad after)").arg(cmdAfter, 0, 'f', 4));
      r->check(std::abs(armGap) < 0.03, QString("live: arm settles at it (gap %1 rad)").arg(armGap, 0, 'f', 4));
      r->holdKey(Qt::Key_QuoteLeft, 50);   // back to start, done by the controller
      return 6000;
    } << [r, snap] {
      QString qs;
      for (int d = J1; d <= J6; ++d)
        qs += QString::number(r->studio->dofActual(d), 'f', 3) + " ";
      r->check(r->studio->linkStatus().contains("JOINTCTRL") && std::abs(r->studio->dofActual(J2)) < 0.1,
               "live: ` -> controller back to start, back in JOINTCTRL (q " + qs.trimmed() + ")");
      r->check(r->studio->controlling() && r->studio->linkStatus().contains("Driving"),
               "live: still in control after back to start (" + r->studio->linkStatus() + ")");
      snap();
      r->drag(r->linkPoint("link02", "link03", 0.5), QPointF(0, -120), 1500);
      return 2500;
    } << [r, moved] {
      const double gap = r->studio->dofActual(J2) - r->studio->dofValue(J2);
      r->check(std::abs(moved(J2)) > 0.2 && std::abs(gap) < 0.03,
               QString("live: drag after home moves the arm (J2 +%1, gap %2)").arg(moved(J2), 0, 'f', 3).arg(gap, 0, 'f', 4));
      r->studio->calibrate(true);          // what the confirm dialog does after =: PASSIVE, then CALIBRATION
      r->check(!r->studio->controlling(), "live: = releases the arm for calibration (" + r->studio->linkStatus() + ")");
      return 2500;
    } << [r] {
      r->check(r->studio->controlling() && r->studio->linkStatus().contains("Driving"),
               "live: control taken again after calibration (" + r->studio->linkStatus() + ")");
      r->studio->disconnectLink();
      std::printf("%d failed\n", r->fails);
      QCoreApplication::exit(r->fails);
      return 0;
    };
  }

  auto next = std::make_shared<std::function<void()>>();
  *next = [r, next] {
    if (r->steps.isEmpty()) return;
    const int wait = r->steps.takeFirst()();
    QTimer::singleShot(wait, *next);
  };
  QTimer::singleShot(2500, *next);
}

}  // namespace z1
