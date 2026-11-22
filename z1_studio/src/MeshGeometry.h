// QML geometry that loads one baked link mesh (.z1m, see tools/bake_model.py).
// Positions, normals and per-vertex colours; meshes are cached, so the live "ghost" robot
// shares the data of the main one.
#pragma once

#include <QQuick3DGeometry>
#include <QVector3D>
#include <QtQml/qqmlregistration.h>

namespace z1 {

class MeshGeometry : public QQuick3DGeometry {
  Q_OBJECT
  QML_ELEMENT
  Q_PROPERTY(QString source READ source WRITE setSource NOTIFY sourceChanged)

public:
  explicit MeshGeometry(QQuick3DObject *parent = nullptr);
  QString source() const { return source_; }
  void setSource(const QString &path);

signals:
  void sourceChanged();

private:
  QString source_;
};

}  // namespace z1
