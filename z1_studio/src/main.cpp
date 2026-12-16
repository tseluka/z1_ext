// Z1 Studio: pose, teach and drive the Unitree Z1 (on the z1_ext rail) without Gazebo.
#include <QDir>
#include <QFileInfo>
#include <QGuiApplication>
#include <QQmlApplicationEngine>
#include <QQmlContext>
#include <QQuickStyle>
#include <QQuickWindow>
#include <QTimer>

#include "Controller.h"
#include "KeyJog.h"
#include "Language.h"
#include "PadJog.h"
#include "UiSelfTest.h"

namespace {
// assets/ next to the executable (deployed builds), else in the source tree (dev builds).
QString findAssets() {
  const QStringList candidates = {
      QDir(QCoreApplication::applicationDirPath()).filePath("assets"),
      QDir(QCoreApplication::applicationDirPath()).filePath("../share/z1_studio/assets"),
      QStringLiteral(Z1_STUDIO_SOURCE_DIR "/assets"),
  };
  for (const QString &c : candidates)
    if (QFileInfo::exists(QDir(c).filePath("model.json")))
      return QDir(c).absolutePath();
  return candidates.first();
}
}  // namespace

int main(int argc, char *argv[]) {
  QGuiApplication app(argc, argv);
  QGuiApplication::setOrganizationName("z1_ext");
  QGuiApplication::setApplicationName("Z1 Studio");
  QQuickStyle::setStyle("Basic");

  z1::Language language;
  qmlRegisterSingletonInstance("Z1Studio.Core", 1, 0, "Language", &language);
  z1::Controller studio(findAssets());
  qmlRegisterSingletonInstance("Z1Studio.Core", 1, 0, "Studio", &studio);
  z1::KeyJog keyJog(&studio);
  qmlRegisterSingletonInstance("Z1Studio.Core", 1, 0, "KeyJog", &keyJog);
  z1::PadJog padJog(&studio);
  qmlRegisterSingletonInstance("Z1Studio.Core", 1, 0, "Pad", &padJog);

  QQmlApplicationEngine engine;
  QObject::connect(&language, &z1::Language::codeChanged, &engine, &QQmlEngine::retranslate);
  QObject::connect(&language, &z1::Language::codeChanged, &studio, &z1::Controller::linkChanged);
  QObject::connect(&engine, &QQmlApplicationEngine::objectCreationFailed, &app,
                   [] { QCoreApplication::exit(1); }, Qt::QueuedConnection);
  engine.loadFromModule("Z1Studio", "Main");

  // Test hook: Z1_STUDIO_SCREENSHOT=out.png [Z1_STUDIO_SCREENSHOT_MS=3000] grabs the window and quits.
  const QString shot = qEnvironmentVariable("Z1_STUDIO_SCREENSHOT");
  if (!shot.isEmpty() && !engine.rootObjects().isEmpty()) {
    auto *win = qobject_cast<QQuickWindow *>(engine.rootObjects().first());
    const int ms = qEnvironmentVariableIntValue("Z1_STUDIO_SCREENSHOT_MS");
    QTimer::singleShot(ms > 0 ? ms : 3000, &app, [win, shot] {
      if (win)
        win->grabWindow().save(shot);
      QCoreApplication::quit();
    });
  }
  const QString uitest = qEnvironmentVariable("Z1_STUDIO_UITEST");
  if (!uitest.isEmpty() && !engine.rootObjects().isEmpty())
    z1::startUiSelfTest(qobject_cast<QQuickWindow *>(engine.rootObjects().first()), &studio, uitest);
  return app.exec();
}
