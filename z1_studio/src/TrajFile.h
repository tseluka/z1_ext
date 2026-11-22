// Teach files, the same format the real teach mode (key 7) writes and teach-repeat (key 8)
// reads, one row per 4 ms controller tick:
//
//     Traj_<name>.csv :  <i>, q1..q6, gripperQ, qd1..qd6, gripperQd,
//     Rail_<name>.csv :  <i>, x, xd,          (Z1 Studio only: the arm's file has no rail column)
#pragma once

#include <QString>
#include <QVector>

#include <array>

namespace z1 {

constexpr double DT = 1.0 / 250.0;   // controller tick (ctrlComp->dt on z1_ctrl)
constexpr int MIN_ROWS = 50;         // 0.2 s; shorter takes are dropped

struct Take {
  QVector<std::array<double, 14>> arm;   // q1..q6, gripperQ, qd1..qd6, gripperQd
  QVector<std::array<double, 2>> rail;   // x, xd (may be empty)
  double seconds() const { return arm.size() * DT; }
};

namespace trajfile {
bool validName(const QString &name);           // letters, digits, _ and - (Unitree reads it with cin >>)
QString armPath(const QString &dir, const QString &name);
QString railPath(const QString &dir, const QString &name);
bool write(const QString &dir, const QString &name, const Take &take, QString *error);
bool read(const QString &dir, const QString &name, Take *take, QString *error);
QStringList list(const QString &dir);          // names of Traj_*.csv, newest first
}  // namespace trajfile

}  // namespace z1
