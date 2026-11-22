// Kinematic tree of the Z1 on its rail, loaded from assets/model.json (tools/bake_model.py).
// Pure C++/Qt-core: no rendering. Forward kinematics gives every link's pose in the URDF world
// frame (metres, Z up).
#pragma once

#include <QMatrix4x4>
#include <QString>
#include <QVector3D>
#include <QVector>

namespace z1 {

// Degrees of freedom the app drives, in this order everywhere (UI, limiter, files).
enum Dof { Rail = 0, J1, J2, J3, J4, J5, J6, Gripper, DofCount };

struct Joint {
  QString name, type, parent, child;
  QMatrix4x4 origin;      // parent link -> joint frame
  QVector3D axis;         // in the joint frame
  double lower = 0, upper = 0, velocity = 0;
  int parentLink = -1, childLink = -1;
  int dof = -1;           // index into Dof, or -1 for fixed joints
  bool prismatic() const { return type == QLatin1String("prismatic"); }
};

struct Link {
  QString name;
  QString mesh;           // absolute path of the .z1m, empty if none
  int parentJoint = -1;
};

class Kinematics {
public:
  // assetsDir holds model.json and meshes/. Returns false and sets *error on failure.
  bool load(const QString &assetsDir, QString *error);

  const QVector<Link> &links() const { return links_; }
  const QVector<Joint> &joints() const { return joints_; }
  const Joint &dofJoint(int dof) const { return joints_[dofJoint_[dof]]; }

  // World pose of every link for the given dof values (size DofCount).
  QVector<QMatrix4x4> forward(const QVector<double> &q) const;
  // World frame of the joint driving `dof` (before its own motion is applied).
  QMatrix4x4 jointFrame(const QVector<double> &q, int dof) const;
  // The dof that moves `link` (walking up through fixed joints), or -1 for the static base.
  int dofForLink(int link) const;

  static const char *dofName(int dof);

private:
  QMatrix4x4 motion(const Joint &j, double v) const;
  QVector<Link> links_;
  QVector<Joint> joints_;
  QVector<int> order_;              // joints sorted parent-before-child
  int dofJoint_[DofCount] = {};
  int root_ = -1;
};

}  // namespace z1
