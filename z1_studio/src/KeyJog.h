// Keyboard jog, the joint-mode keys of `z1_ctrl k` / `sim_ctrl k`:
//   q/a w/s e/d r/f t/g y/h   joints 1-6  + / -   (hold to move, release to stop)
//   down / up                 gripper     + / -
//   x / z                     rail        + / -
//   `                         back to start      =   calibration
// Application-wide event filter, so it works whatever has focus, except text fields.
// Key auto-repeat is ignored: a key moves its joint from press to release. Losing window focus
// stops everything.
#pragma once

#include <QHash>
#include <QObject>
#include <QSet>

namespace z1 {
class Controller;

class KeyJog : public QObject {
  Q_OBJECT
public:
  explicit KeyJog(Controller *studio, QObject *parent = nullptr);

  Q_INVOKABLE void setSuspended(bool suspended) {
    suspended_ = suspended;
    if (suspended)
      releaseAll();
  }

protected:
  bool eventFilter(QObject *obj, QEvent *e) override;

private:
  void update(int dof);
  void releaseAll();
  bool suspended_ = false;
  Controller *studio_;
  QHash<int, QPair<int, int>> map_;   // Qt key -> (dof, direction)
  QSet<int> held_;
};
}  // namespace z1
