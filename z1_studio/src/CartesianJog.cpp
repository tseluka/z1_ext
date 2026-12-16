#include "CartesianJog.h"

#include <QCoreApplication>
#include <QtMath>

#include <algorithm>
#include <cmath>

namespace z1 {
namespace {
constexpr double POS_ACC = 2.0;      // m/s²: full speed in 0.1 s, like the keyboard joint jog
constexpr double ORI_ACC = 3.0;      // rad/s²
constexpr double STOP_GAIN = 5.0;    // releasing / reversing ramps down this much faster (~20 ms)
constexpr double KP = 20.0;          // 1/s, pull toward the goal pose
constexpr double MAX_POS_ERR = 0.005;   // m: beyond this the goal follows the arm instead
constexpr double MAX_ORI_ERR = 0.03;    // rad
constexpr double DAMPING2 = 1e-4;    // λ² of the damped least squares
constexpr double LIMIT_MARGIN = 1e-4;   // rad
constexpr double ROT_LENGTH = 0.2;      // m
constexpr double MIN_COS = 0.9;         // achieved vs commanded motion: within ~25°

// Solves A x = b (6x6, partial pivoting). A and b are overwritten.
bool solve6(double A[6][6], double b[6]) {
  for (int c = 0; c < 6; ++c) {
    int p = c;
    for (int r = c + 1; r < 6; ++r)
      if (std::abs(A[r][c]) > std::abs(A[p][c]))
        p = r;
    if (std::abs(A[p][c]) < 1e-12)
      return false;
    if (p != c) {
      std::swap(A[p], A[c]);
      std::swap(b[p], b[c]);
    }
    for (int r = c + 1; r < 6; ++r) {
      const double f = A[r][c] / A[c][c];
      for (int k = c; k < 6; ++k)
        A[r][k] -= f * A[c][k];
      b[r] -= f * b[c];
    }
  }
  for (int r = 5; r >= 0; --r) {
    double s = b[r];
    for (int k = r + 1; k < 6; ++k)
      s -= A[r][k] * b[k];
    b[r] = s / A[r][r];
  }
  return true;
}

// Rotation vector (axis * angle, rad) of a unit quaternion, shortest way round.
QVector3D rotationVector(QQuaternion e) {
  if (e.scalar() < 0)
    e = -e;
  const QVector3D v = e.vector();
  const float s = v.length();
  if (s < 1e-9f)
    return v * 2.0f;
  return v / s * float(2.0 * std::atan2(double(s), double(e.scalar())));
}

QQuaternion fromRotationVector(const QVector3D &w) {
  const float a = w.length();
  if (a < 1e-12f)
    return {};
  return QQuaternion::fromAxisAndAngle(w / a, qRadiansToDegrees(a));
}
}  // namespace

bool CartesianJog::init(const Kinematics *kin, QString *error) {
  kin_ = kin;
  base_ = flange_ = -1;
  for (int i = 0; i < kin->links().size(); ++i) {
    if (kin->links()[i].name == QLatin1String("link00"))
      base_ = i;
    if (kin->links()[i].name == QLatin1String("link06"))
      flange_ = i;
  }
  if (base_ < 0 || flange_ < 0) {
    if (error)
      *error = QCoreApplication::translate("Studio", "model.json has no link00 / link06");
    kin_ = nullptr;
    return false;
  }
  return true;
}

const char *CartesianJog::axisName(int axis) {
  static const char *names[AxisCount] = {"x", "y", "z", "roll", "pitch", "yaw"};
  return axis >= 0 && axis < AxisCount ? names[axis] : "?";
}

void CartesianJog::setDir(int axis, int dir) {
  if (axis >= 0 && axis < AxisCount)
    dir_[axis] = dir > 0 ? 1 : dir < 0 ? -1 : 0;
}

bool CartesianJog::held() const {
  return std::any_of(std::begin(dir_), std::end(dir_), [](int d) { return d != 0; });
}

void CartesianJog::reset() {
  std::fill(std::begin(dir_), std::end(dir_), 0);
  std::fill(std::begin(twist_), std::end(twist_), 0.0);
  active_ = false;
  stalled_ = false;
}

QMatrix4x4 CartesianJog::tipPose(const QVector<double> &q) const {
  if (!kin_)
    return {};
  const auto pose = kin_->forward(q);
  QMatrix4x4 t = pose[base_].inverted() * pose[flange_];
  t.translate(float(TIP_X), 0, 0);
  return t;
}

int CartesianJog::step(QVector<double> &q, QVector<double> &v, double dt, const double *vmax,
                       const double *amax, const double *brake) {
  if (!kin_)
    return -1;
  if (!active_ && !held())
    return -1;

  // 1. Ramp the commanded twist toward the held directions.
  bool twisting = false;
  for (int a = 0; a < AxisCount; ++a) {
    const bool lin = a < 3;
    const double want = dir_[a] * (lin ? POS_SPEED : ORI_SPEED);
    const bool speedingUp = want * twist_[a] >= 0 && std::abs(want) > std::abs(twist_[a]);
    const double dv = (lin ? POS_ACC : ORI_ACC) * (speedingUp ? 1.0 : STOP_GAIN) * dt;
    twist_[a] = qBound(twist_[a] - dv, want, twist_[a] + dv);
    twisting |= twist_[a] != 0.0;
  }

  // 2. Where the tips are (arm base frame), and the goal they should be at.
  const auto pose = kin_->forward(q);
  const QMatrix4x4 baseInv = pose[base_].inverted();
  QMatrix4x4 tip = baseInv * pose[flange_];
  tip.translate(float(TIP_X), 0, 0);
  const QVector3D p = tip.column(3).toVector3D();
  const QQuaternion R = QQuaternion::fromRotationMatrix(tip.toGenericMatrix<3, 3>()).normalized();
  if (!active_) {
    goalP_ = p;
    goalR_ = R;
    active_ = true;
  }
  const QVector3D lin{float(twist_[0]), float(twist_[1]), float(twist_[2])};
  const QVector3D ang{float(twist_[3]), float(twist_[4]), float(twist_[5])};

  QVector3D ep = goalP_ - p;
  if (ep.length() > MAX_POS_ERR) {
    ep *= float(MAX_POS_ERR / ep.length());
    goalP_ = p + ep;
  }
  QVector3D er = rotationVector(goalR_ * R.conjugated());
  if (er.length() > MAX_ORI_ERR) {
    er *= float(MAX_ORI_ERR / er.length());
    goalR_ = (fromRotationVector(er) * R).normalized();
  }
  double xd[6];
  for (int k = 0; k < 3; ++k) {
    xd[k] = lin[k] + KP * ep[k];
    xd[3 + k] = ang[k] + KP * er[k];
  }

  // 3. Geometric Jacobian of the tips for J1..J6, in the base frame.
  double J[6][6];
  for (int i = 0; i < 6; ++i) {
    const Joint &j = kin_->dofJoint(J1 + i);
    const QMatrix4x4 f = baseInv * pose[j.parentLink] * j.origin;
    const QVector3D axis = f.mapVector(j.axis).normalized();
    const QVector3D lv = QVector3D::crossProduct(axis, p - f.column(3).toVector3D());
    for (int k = 0; k < 3; ++k) {
      J[k][i] = lv[k];
      J[3 + k][i] = axis[k];
    }
  }

  stalled_ = false;
  // 4. qd = Jᵀ (J Jᵀ + λ²I)⁻¹ xd, locking joints that would leave their range.
  bool locked[6] = {};
  double qd[6] = {};
  int blocked = -1;
  for (int iter = 0; iter < 6; ++iter) {
    double A[6][6], y[6];
    for (int r = 0; r < 6; ++r) {
      for (int c = 0; c < 6; ++c) {
        double s = r == c ? DAMPING2 : 0.0;
        for (int i = 0; i < 6; ++i)
          if (!locked[i])
            s += J[r][i] * J[c][i];
        A[r][c] = s;
      }
      y[r] = xd[r];
    }
    if (!solve6(A, y))
      std::fill(std::begin(y), std::end(y), 0.0);
    for (int i = 0; i < 6; ++i) {
      qd[i] = 0;
      if (!locked[i])
        for (int r = 0; r < 6; ++r)
          qd[i] += J[r][i] * y[r];
    }
    bool again = false;
    for (int i = 0; i < 6; ++i) {
      const Joint &j = kin_->dofJoint(J1 + i);
      const double nq = q[J1 + i] + qd[i] * dt;
      if (!locked[i] && ((qd[i] > 0 && nq > j.upper - LIMIT_MARGIN) ||
                         (qd[i] < 0 && nq < j.lower + LIMIT_MARGIN))) {
        locked[i] = true;
        blocked = J1 + i;
        again = true;
      }
    }
    if (!again)
      break;
  }
  // With joints locked the rest may only manage a different motion (y+ from home also lifts the
  // tips): if the motion achieved is more than ~25° off the commanded one, stop instead of wandering.
  if (blocked >= 0) {
    double dot = 0, got2 = 0, want2 = 0;
    for (int r = 0; r < 6; ++r) {
      double a = 0;
      for (int i = 0; i < 6; ++i)
        a += J[r][i] * qd[i];
      const double w2 = r < 3 ? 1.0 : ROT_LENGTH * ROT_LENGTH;   // rotation as tip motion at ROT_LENGTH
      dot += a * xd[r] * w2;
      got2 += a * a * w2;
      want2 += xd[r] * xd[r] * w2;
    }
    if (dot < MIN_COS * std::sqrt(got2 * want2)) {
      std::fill(std::begin(qd), std::end(qd), 0.0);
      stalled_ = true;
    }
  }

  // 5. Speed and acceleration limits, each applied to the whole vector so the tips keep their
  // line (only the pace changes; the goal pull makes up any lag).
  double k = 1.0;
  for (int i = 0; i < 6; ++i)
    if (std::abs(qd[i]) > vmax[J1 + i])
      k = std::min(k, vmax[J1 + i] / std::abs(qd[i]));
  double ka = 1.0;
  for (int i = 0; i < 6; ++i) {
    const double want = qd[i] * k, cur = v[J1 + i];
    const double lim = (want * cur < 0 || std::abs(want) < std::abs(cur)) ? brake[J1 + i] : amax[J1 + i];
    const double dv = std::abs(want - cur);
    if (dv > lim * dt)
      ka = std::min(ka, lim * dt / dv);
  }
  // The goal only advances as fast as the arm can follow (time scaling), so at the joint speed cap
  // it doesn't run ahead and the tips stop on release instead of catching up afterwards.
  goalP_ += lin * float(k * dt);
  goalR_ = (fromRotationVector(ang * float(k * dt)) * goalR_).normalized();
  for (double &t : twist_)
    t *= k;   // ramp from the speed actually reached
  bool still = !held() && !twisting;
  for (int i = 0; i < 6; ++i) {
    const int d = J1 + i;
    double w = v[d] + ka * (qd[i] * k - v[d]);
    const Joint &j = kin_->dofJoint(d);
    const double nq = qBound(j.lower, q[d] + w * dt, j.upper);
    if (nq != q[d] + w * dt)
      w = 0;
    q[d] = nq;
    v[d] = w;
    still &= std::abs(w) < 0.01;
  }
  if (still) {   // released and settled on the goal
    for (int d = J1; d <= J6; ++d)
      v[d] = 0;
    active_ = false;
  }
  return blocked;
}

}  // namespace z1
