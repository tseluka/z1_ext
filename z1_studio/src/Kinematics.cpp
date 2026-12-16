#include "Kinematics.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QHash>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QtMath>

namespace z1 {
namespace {
const char *const DOF_JOINTS[DofCount] = {"rail_joint", "joint1", "joint2", "joint3",
                                          "joint4",     "joint5", "joint6", "jointGripper"};

QVector3D vec3(const QJsonValue &v) {
  const QJsonArray a = v.toArray();
  return QVector3D(float(a.at(0).toDouble()), float(a.at(1).toDouble()), float(a.at(2).toDouble()));
}

// URDF origin: translate, then fixed-axis roll/pitch/yaw (= Rz(yaw) * Ry(pitch) * Rx(roll)).
QMatrix4x4 originMatrix(const QVector3D &xyz, const QVector3D &rpy) {
  QMatrix4x4 m;
  m.translate(xyz);
  m.rotate(qRadiansToDegrees(rpy.z()), 0, 0, 1);
  m.rotate(qRadiansToDegrees(rpy.y()), 0, 1, 0);
  m.rotate(qRadiansToDegrees(rpy.x()), 1, 0, 0);
  return m;
}
}  // namespace

const char *Kinematics::dofName(int dof) {
  static const char *const names[DofCount] = {"Rail", "J1", "J2", "J3", "J4", "J5", "J6", "Gripper"};
  return (dof >= 0 && dof < DofCount) ? names[dof] : "?";
}

bool Kinematics::load(const QString &assetsDir, QString *error) {
  QFile f(QDir(assetsDir).filePath("model.json"));
  if (!f.open(QIODevice::ReadOnly)) {
    *error = QCoreApplication::translate("Studio", "Cannot open %1: %2").arg(f.fileName(), f.errorString());
    return false;
  }
  QJsonParseError pe;
  const QJsonObject doc = QJsonDocument::fromJson(f.readAll(), &pe).object();
  if (pe.error != QJsonParseError::NoError) {
    *error = QStringLiteral("%1: %2").arg(f.fileName(), pe.errorString());
    return false;
  }

  links_.clear();
  joints_.clear();
  QHash<QString, int> linkIndex;
  for (const QJsonValue &v : doc.value("links").toArray()) {
    const QJsonObject o = v.toObject();
    Link l;
    l.name = o.value("name").toString();
    if (o.contains("mesh"))
      l.mesh = QDir(assetsDir).filePath(o.value("mesh").toString());
    linkIndex.insert(l.name, links_.size());
    links_.append(l);
  }
  for (int &d : dofJoint_)
    d = -1;
  for (const QJsonValue &v : doc.value("joints").toArray()) {
    const QJsonObject o = v.toObject();
    Joint j;
    j.name = o.value("name").toString();
    j.type = o.value("type").toString();
    j.parent = o.value("parent").toString();
    j.child = o.value("child").toString();
    j.origin = originMatrix(vec3(o.value("xyz")), vec3(o.value("rpy")));
    j.axis = vec3(o.value("axis")).normalized();
    j.lower = o.value("lower").toDouble();
    j.upper = o.value("upper").toDouble();
    j.velocity = o.value("velocity").toDouble();
    j.parentLink = linkIndex.value(j.parent, -1);
    j.childLink = linkIndex.value(j.child, -1);
    if (j.parentLink < 0 || j.childLink < 0) {
      *error = QCoreApplication::translate("Studio", "Joint %1 references an unknown link").arg(j.name);
      return false;
    }
    for (int d = 0; d < DofCount; ++d)
      if (j.name == QLatin1String(DOF_JOINTS[d])) {
        j.dof = d;
        dofJoint_[d] = joints_.size();
      }
    links_[j.childLink].parentJoint = joints_.size();
    joints_.append(j);
  }
  for (int d = 0; d < DofCount; ++d)
    if (dofJoint_[d] < 0) {
      *error = QCoreApplication::translate("Studio", "model.json has no joint %1").arg(DOF_JOINTS[d]);
      return false;
    }

  // Root = the link nobody points at; order joints breadth-first from it.
  root_ = -1;
  for (int i = 0; i < links_.size(); ++i)
    if (links_[i].parentJoint < 0) {
      root_ = i;
      break;
    }
  order_.clear();
  QVector<int> frontier{root_};
  while (!frontier.isEmpty()) {
    const int link = frontier.takeFirst();
    for (int ji = 0; ji < joints_.size(); ++ji)
      if (joints_[ji].parentLink == link) {
        order_.append(ji);
        frontier.append(joints_[ji].childLink);
      }
  }
  return true;
}

QMatrix4x4 Kinematics::motion(const Joint &j, double v) const {
  QMatrix4x4 m;
  if (j.dof < 0)
    return m;
  if (j.prismatic())
    m.translate(j.axis * float(v));
  else
    m.rotate(float(qRadiansToDegrees(v)), j.axis);
  return m;
}

QVector<QMatrix4x4> Kinematics::forward(const QVector<double> &q) const {
  QVector<QMatrix4x4> pose(links_.size());
  for (int ji : order_) {
    const Joint &j = joints_[ji];
    const double v = j.dof >= 0 ? q.value(j.dof) : 0.0;
    pose[j.childLink] = pose[j.parentLink] * j.origin * motion(j, v);
  }
  return pose;
}

QMatrix4x4 Kinematics::jointFrame(const QVector<double> &q, int dof) const {
  const Joint &j = dofJoint(dof);
  return forward(q)[j.parentLink] * j.origin;
}

int Kinematics::dofForLink(int link) const {
  while (link >= 0) {
    const int ji = links_[link].parentJoint;
    if (ji < 0)
      return -1;
    if (joints_[ji].dof >= 0)
      return joints_[ji].dof;
    link = joints_[ji].parentLink;
  }
  return -1;
}

}  // namespace z1
