#include "TrajFile.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QRegularExpression>
#include <QSaveFile>
#include <QTextStream>

#include <cmath>

namespace z1::trajfile {
namespace {
template <size_t N>
bool writeRows(const QString &path, const QVector<std::array<double, N>> &rows, QString *error) {
  QSaveFile f(path);   // writes a temp file and renames it into place (also on Windows)
  if (!f.open(QIODevice::WriteOnly | QIODevice::Text)) {
    *error = f.errorString();
    return false;
  }
  QByteArray buf;
  buf.reserve(rows.size() * int(N) * 12);
  for (int i = 0; i < rows.size(); ++i) {
    buf += QByteArray::number(i) + ", ";
    for (double v : rows[i])
      buf += QByteArray::number(v, 'f', 6) + ", ";
    buf += '\n';
  }
  f.write(buf);
  if (!f.commit()) {
    *error = f.errorString();
    return false;
  }
  return true;
}

template <size_t N>
bool readRows(const QString &path, QVector<std::array<double, N>> *rows, QString *error) {
  QFile f(path);
  if (!f.open(QIODevice::ReadOnly | QIODevice::Text)) {
    *error = f.errorString();
    return false;
  }
  rows->clear();
  int lineNo = 0;
  while (!f.atEnd()) {
    ++lineNo;
    const QByteArray line = f.readLine().trimmed();
    if (line.isEmpty())
      continue;
    const QList<QByteArray> cols = line.split(',');
    // index + N values (+ an empty field after the trailing comma)
    if (cols.size() < int(N) + 1) {
      *error = QCoreApplication::translate("Studio", "%1 line %2: expected %3 values").arg(path).arg(lineNo).arg(N);
      return false;
    }
    std::array<double, N> r{};
    for (size_t k = 0; k < N; ++k) {
      bool ok = false;
      r[k] = cols[int(k) + 1].trimmed().toDouble(&ok);
      if (!ok || !std::isfinite(r[k])) {
        *error = QCoreApplication::translate("Studio", "%1 line %2: bad number").arg(path).arg(lineNo);
        return false;
      }
    }
    rows->append(r);
  }
  return true;
}
}  // namespace

bool validName(const QString &name) {
  static const QRegularExpression re(QStringLiteral("^[A-Za-z0-9_-]+$"));
  return re.match(name).hasMatch();
}

QString armPath(const QString &dir, const QString &name) {
  return QDir(dir).filePath(QStringLiteral("Traj_%1.csv").arg(name));
}

QString railPath(const QString &dir, const QString &name) {
  return QDir(dir).filePath(QStringLiteral("Rail_%1.csv").arg(name));
}

bool write(const QString &dir, const QString &name, const Take &take, QString *error) {
  if (!validName(name)) {
    *error = QCoreApplication::translate("Studio", "Use letters, digits, _ and - only.");
    return false;
  }
  if (!QDir().mkpath(dir)) {
    *error = QCoreApplication::translate("Studio", "Cannot create %1").arg(dir);
    return false;
  }
  if (!writeRows(armPath(dir, name), take.arm, error))
    return false;
  if (!take.rail.isEmpty())
    return writeRows(railPath(dir, name), take.rail, error);
  QFile::remove(railPath(dir, name));   // an old rail file would no longer match
  return true;
}

bool read(const QString &dir, const QString &name, Take *take, QString *error) {
  if (!readRows(armPath(dir, name), &take->arm, error))
    return false;
  take->rail.clear();
  if (QFileInfo::exists(railPath(dir, name)) && !readRows(railPath(dir, name), &take->rail, error))
    return false;
  return true;
}

QStringList list(const QString &dir) {
  QStringList out;
  const QFileInfoList files =
      QDir(dir).entryInfoList({QStringLiteral("Traj_*.csv")}, QDir::Files, QDir::Time);
  for (const QFileInfo &fi : files) {
    const QString n = fi.completeBaseName().mid(5);
    if (validName(n))
      out << n;
  }
  return out;
}

}  // namespace z1::trajfile
