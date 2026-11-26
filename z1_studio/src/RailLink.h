// The real stepper rail: an Arduino Uno running ~/Arduino/jk_stepper/jk_stepper.ino (TB6600 + NEMA 23)
// on a USB serial port, 115200 baud. Hold-to-run, the same protocol as z1_gamepad.py:
//   'j' = left (-x), 'k' = right (+x), repeated every 50 ms while held; 's' = stop.
// The Uno ramps down on its own after 200 ms without a j / k, so a stalled or dead app stops the
// carriage. Open loop: the Uno has no position feedback, so the model's rail doesn't track it.
// Opening the port resets the Uno; commands wait until it prints "ready" (or 2.5 s).
// Native serial (POSIX termios / Win32), so it needs no Qt SerialPort.
#pragma once

#include <QByteArray>
#include <QElapsedTimer>
#include <QObject>
#include <QStringList>
#include <QTimer>

class QSocketNotifier;

namespace z1 {

class RailLink : public QObject {
  Q_OBJECT
public:
  explicit RailLink(QObject *parent = nullptr);
  ~RailLink() override;

  static QStringList ports();
  static QString defaultPort();   // the first Arduino, else the first ttyACM / COM port

  bool open(const QString &port, QString *error);
  void close();
  bool isOpen() const;
  bool ready() const { return isOpen() && ready_; }
  QString port() const { return port_; }
  void drive(int dir);            // -1 left (j), 0 stop, +1 right (k)
  int sending() const;            // what the Uno is being told: -1 / 0 / +1

signals:
  void changed();                 // opened, ready, closed
  void line(const QString &text); // a line printed by the Uno
  void lost(const QString &why);  // the port failed (unplugged): already closed

private:
  void tick();
  void readAvailable();
  bool writeByte(char c);
  void fail(const QString &why);

#ifdef Q_OS_WIN
  void *h_ = nullptr;             // HANDLE
#else
  int fd_ = -1;
  QSocketNotifier *notifier_ = nullptr;
#endif
  QString port_;
  QTimer timer_;
  QElapsedTimer opened_, lastBeat_;
  bool ready_ = false;
  int want_ = 0;
  char sent_ = 0;
  QByteArray buf_;
};

}  // namespace z1
