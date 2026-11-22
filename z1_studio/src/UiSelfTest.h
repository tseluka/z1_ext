#pragma once
#include <QString>
class QQuickWindow;
namespace z1 {
class Controller;
void startUiSelfTest(QQuickWindow *win, Controller *studio, const QString &dir);
}
