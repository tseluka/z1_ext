#pragma once

#include <QCoreApplication>
#include <QSettings>
#include <QTranslator>

namespace z1 {

class Language : public QObject {
  Q_OBJECT
  Q_PROPERTY(QString code READ code WRITE setCode NOTIFY codeChanged)

public:
  Language() { setCode(QSettings().value("language", "en").toString()); }

  QString code() const { return code_; }
  void setCode(const QString &code) {
    if (code == code_)
      return;
    if (code == "ka") {
      if (!georgian_.load(":/i18n/z1_studio_ka.qm") || !QCoreApplication::installTranslator(&georgian_)) {
        qWarning("Cannot load Georgian translations");
        return;
      }
    } else if (code == "en") {
      QCoreApplication::removeTranslator(&georgian_);
    } else {
      return;
    }
    code_ = code;
    QSettings().setValue("language", code);
    emit codeChanged();
  }

signals:
  void codeChanged();

private:
  QTranslator georgian_;
  QString code_ = "en";
};

}  // namespace z1
