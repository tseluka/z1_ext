// Cartesian jog of the jaw tips, like the CARTESIAN state of `z1_ctrl k` (key 3): hold an axis and
// the tips move at a fixed speed, release it and they stop.
//   x / y / z            translate along the arm base frame (link00) at 0.2 m/s
//   roll / pitch / yaw   rotate about the base frame's x / y / z axes, around the tips, at 0.3 rad/s
// The goal pose lives in the arm base frame, so sliding the rail carries it along.
//
// Each tick the held twist moves a goal pose; the joint velocities come from the damped
// least-squares inverse of the geometric Jacobian (J1-J6), with a small pull toward the goal so
// the tips don't drift. A joint at its limit is locked and the rest re-solved; if the goal can't be
// followed (limit, singularity) it is dragged along with the arm instead of winding up.
// Pure C++/Qt-core math: no rendering, usable from the headless self-test.
#pragma once

#include <QMatrix4x4>
#include <QQuaternion>
#include <QString>
#include <QVector3D>
#include <QVector>

#include "Kinematics.h"

namespace z1 {

class CartesianJog {
public:
  enum Axis { X, Y, Z, Roll, Pitch, Yaw, AxisCount };
  static constexpr double TIP_X = 0.200;       // jaw tips, along link06's x axis from its origin
  static constexpr double POS_SPEED = 0.2;     // m/s    (z1_ctrl State_Cartesian::_posSpeed)
  static constexpr double ORI_SPEED = 0.3;     // rad/s  (State_Cartesian::_oriSpeed)

  bool init(const Kinematics *kin, QString *error);
  static const char *axisName(int axis);

  void setDir(int axis, int dir);   // -1 / 0 / +1 while held
  int dir(int axis) const { return axis >= 0 && axis < AxisCount ? dir_[axis] : 0; }
  bool held() const;                // any axis held
  bool active() const { return active_; }   // held, or still ramping down
  bool stalled() const { return stalled_; }
  void reset();                     // forget everything (no ramp): playback, controller took over

  // One tick: moves q[J1..J6] and sets v[J1..J6]. Per dof: vmax (rad/s), amax to speed up and
  // brake to slow down (rad/s²).
  // Returns the dof locked at a joint limit this tick, or -1.  With joints locked, if the rest can
  // only move the tips well off the commanded direction, the arm holds still instead: stalled().
  int step(QVector<double> &q, QVector<double> &v, double dt, const double *vmax, const double *amax,
           const double *brake);

  // Jaw-tip pose in the arm base frame (link00).
  QMatrix4x4 tipPose(const QVector<double> &q) const;

private:
  const Kinematics *kin_ = nullptr;
  int base_ = -1, flange_ = -1;     // link00, link06
  int dir_[AxisCount] = {};
  double twist_[AxisCount] = {};    // commanded (ramped) twist: v xyz, w xyz
  bool active_ = false;
  bool stalled_ = false;
  QVector3D goalP_;
  QQuaternion goalR_;
};

}  // namespace z1
