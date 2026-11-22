#include "MeshGeometry.h"

#include <QFile>
#include <QHash>
#include <QSharedPointer>
#include <QtEndian>
#include <QDebug>

#include <cstring>

namespace z1 {
namespace {
struct MeshData {
  QByteArray vertices;   // 10 floats per vertex: position, normal, rgba
  QByteArray indices;    // uint32
  QVector3D lo, hi;
};

constexpr int IN_STRIDE = 28;            // file: 6 x f32 + 4 x u8
constexpr int OUT_STRIDE = 10 * 4;       // GPU: 10 x f32 (Qt Quick 3D has no u8 attributes)

QSharedPointer<MeshData> loadZ1m(const QString &path) {
  static QHash<QString, QSharedPointer<MeshData>> cache;
  if (auto hit = cache.value(path))
    return hit;

  QFile f(path);
  if (!f.open(QIODevice::ReadOnly)) {
    qWarning() << "z1m: cannot open" << path << f.errorString();
    return {};
  }
  const QByteArray raw = f.readAll();
  if (raw.size() < 12 || !raw.startsWith("Z1M1")) {
    qWarning() << "z1m: bad header" << path;
    return {};
  }
  const quint32 nv = qFromLittleEndian<quint32>(raw.constData() + 4);
  const quint32 ni = qFromLittleEndian<quint32>(raw.constData() + 8);
  if (quint64(raw.size()) != 12 + quint64(nv) * IN_STRIDE + quint64(ni) * 4) {
    qWarning() << "z1m: size mismatch" << path;
    return {};
  }

  auto mesh = QSharedPointer<MeshData>::create();
  mesh->vertices.resize(int(nv) * OUT_STRIDE);
  float *out = reinterpret_cast<float *>(mesh->vertices.data());
  const uchar *in = reinterpret_cast<const uchar *>(raw.constData()) + 12;
  float lo[3] = {1e9f, 1e9f, 1e9f}, hi[3] = {-1e9f, -1e9f, -1e9f};
  for (quint32 i = 0; i < nv; ++i, in += IN_STRIDE, out += 10) {
    for (int k = 0; k < 6; ++k)
      out[k] = qFromLittleEndian<float>(in + 4 * k);
    for (int k = 0; k < 4; ++k)
      out[6 + k] = in[24 + k] / 255.0f;
    for (int k = 0; k < 3; ++k) {
      lo[k] = qMin(lo[k], out[k]);
      hi[k] = qMax(hi[k], out[k]);
    }
  }
  mesh->indices = raw.mid(12 + int(nv) * IN_STRIDE);
  if (QSysInfo::ByteOrder == QSysInfo::BigEndian) {
    quint32 *idx = reinterpret_cast<quint32 *>(mesh->indices.data());
    for (quint32 i = 0; i < ni; ++i)
      idx[i] = qFromLittleEndian(idx[i]);
  }
  mesh->lo = QVector3D(lo[0], lo[1], lo[2]);
  mesh->hi = QVector3D(hi[0], hi[1], hi[2]);
  cache.insert(path, mesh);
  return mesh;
}
}  // namespace

MeshGeometry::MeshGeometry(QQuick3DObject *parent) : QQuick3DGeometry(parent) {}

void MeshGeometry::setSource(const QString &path) {
  if (path == source_)
    return;
  source_ = path;
  clear();
  if (const auto mesh = loadZ1m(path)) {
    setPrimitiveType(PrimitiveType::Triangles);
    setStride(OUT_STRIDE);
    setVertexData(mesh->vertices);
    setIndexData(mesh->indices);
    addAttribute(Attribute::PositionSemantic, 0, Attribute::F32Type);
    addAttribute(Attribute::NormalSemantic, 12, Attribute::F32Type);
    addAttribute(Attribute::ColorSemantic, 24, Attribute::F32Type);
    addAttribute(Attribute::IndexSemantic, 0, Attribute::U32Type);
    setBounds(mesh->lo, mesh->hi);
  }
  update();
  emit sourceChanged();
}

}  // namespace z1
