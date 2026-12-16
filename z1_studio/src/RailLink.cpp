#include "RailLink.h"

#include <QCoreApplication>
#include <algorithm>

#include <QDir>
#include <QFile>
#include <QFileInfo>

#ifdef Q_OS_WIN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <QSocketNotifier>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace z1 {
namespace {
constexpr int TICK_MS = 25;
constexpr int HEARTBEAT_MS = 45;    // ~every 50 ms on the 25 ms tick; the Uno stops after 200 ms of silence
constexpr int RESET_MS = 2500;      // opening the port resets the Uno; it prints "ready" after ~1.6 s
}  // namespace

RailLink::RailLink(QObject *parent) : QObject(parent) {
  timer_.setInterval(TICK_MS);
  timer_.setTimerType(Qt::PreciseTimer);
  connect(&timer_, &QTimer::timeout, this, &RailLink::tick);
}

RailLink::~RailLink() { close(); }

QStringList RailLink::ports() {
  QStringList out;
#ifdef Q_OS_WIN
  // Every DOS device name; the COMn ones are the serial ports.
  std::wstring buf(65536, L'\0');
  const DWORD n = QueryDosDeviceW(nullptr, buf.data(), DWORD(buf.size()));
  for (const QString &name : QString::fromWCharArray(buf.data(), int(n)).split(QChar(0), Qt::SkipEmptyParts))
    if (name.startsWith(QLatin1String("COM")))
      out << name;
  std::sort(out.begin(), out.end(), [](const QString &a, const QString &b) {
    return a.mid(3).toInt() < b.mid(3).toInt();
  });
#else
  // Stable names first (by-id says "Arduino"), then the raw devices they don't already cover.
  QStringList seen;
  const QDir byId(QStringLiteral("/dev/serial/by-id"));
  for (const QFileInfo &f : byId.entryInfoList(QDir::System | QDir::Files, QDir::Name)) {
    out << f.absoluteFilePath();
    seen << f.canonicalFilePath();
  }
  const QDir dev(QStringLiteral("/dev"));
  for (const QFileInfo &f : dev.entryInfoList({"ttyACM*", "ttyUSB*"}, QDir::System, QDir::Name))
    if (!seen.contains(f.absoluteFilePath()))
      out << f.absoluteFilePath();
#endif
  return out;
}

QString RailLink::defaultPort() {
  const QStringList all = ports();
  for (const QString &p : all)
    if (p.contains(QLatin1String("Arduino"), Qt::CaseInsensitive))
      return p;
  for (const QString &p : all)
    if (p.contains(QLatin1String("ttyACM")))
      return p;
#ifdef Q_OS_WIN
  return all.isEmpty() ? QStringLiteral("COM3") : all.last();   // COM1 is usually a built-in port
#else
  return all.isEmpty() ? QStringLiteral("/dev/ttyACM0") : all.first();
#endif
}

bool RailLink::isOpen() const {
#ifdef Q_OS_WIN
  return h_ != nullptr;
#else
  return fd_ >= 0;
#endif
}

bool RailLink::open(const QString &port, QString *error) {
  close();
#ifdef Q_OS_WIN
  const QString path = port.startsWith(QLatin1String("\\\\")) ? port : QStringLiteral("\\\\.\\") + port;
  HANDLE h = CreateFileW(reinterpret_cast<LPCWSTR>(path.utf16()), GENERIC_READ | GENERIC_WRITE, 0, nullptr,
                         OPEN_EXISTING, 0, nullptr);
  if (h == INVALID_HANDLE_VALUE) {
    const DWORD e = GetLastError();
    *error = e == ERROR_ACCESS_DENIED ? QCoreApplication::translate("Studio", "%1 is busy (close the Arduino Serial Monitor)").arg(port)
                                      : QCoreApplication::translate("Studio", "cannot open %1 (error %2)").arg(port).arg(e);
    return false;
  }
  DCB dcb{};
  dcb.DCBlength = sizeof dcb;
  GetCommState(h, &dcb);
  dcb.BaudRate = CBR_115200;
  dcb.ByteSize = 8;
  dcb.Parity = NOPARITY;
  dcb.StopBits = ONESTOPBIT;
  dcb.fBinary = TRUE;
  dcb.fParity = FALSE;
  dcb.fOutxCtsFlow = dcb.fOutxDsrFlow = FALSE;
  dcb.fDsrSensitivity = FALSE;
  dcb.fOutX = dcb.fInX = FALSE;
  dcb.fDtrControl = DTR_CONTROL_ENABLE;
  dcb.fRtsControl = RTS_CONTROL_ENABLE;
  COMMTIMEOUTS t{};
  t.ReadIntervalTimeout = MAXDWORD;     // reads return at once with what's there
  t.WriteTotalTimeoutConstant = 50;
  if (!SetCommState(h, &dcb) || !SetCommTimeouts(h, &t)) {
    *error = QCoreApplication::translate("Studio", "cannot configure %1 (error %2)").arg(port).arg(GetLastError());
    CloseHandle(h);
    return false;
  }
  h_ = h;
#else
  const int fd = ::open(QFile::encodeName(port).constData(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    const int e = errno;
    *error = e == EACCES ? QCoreApplication::translate("Studio", "no permission for %1 (add yourself to the uucp / dialout group)").arg(port)
             : e == EBUSY ? QCoreApplication::translate("Studio", "%1 is busy (close the Arduino Serial Monitor)").arg(port)
                          : QCoreApplication::translate("Studio", "cannot open %1: %2").arg(port, QString::fromLocal8Bit(std::strerror(e)));
    return false;
  }
  termios tio{};
  if (tcgetattr(fd, &tio) != 0) {
    *error = QCoreApplication::translate("Studio", "%1 is not a serial port").arg(port);
    ::close(fd);
    return false;
  }
  cfmakeraw(&tio);
  tio.c_cflag |= CLOCAL | CREAD;
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  cfsetispeed(&tio, B115200);
  cfsetospeed(&tio, B115200);
  tcsetattr(fd, TCSANOW, &tio);
  tcflush(fd, TCIOFLUSH);
  fd_ = fd;
  notifier_ = new QSocketNotifier(fd_, QSocketNotifier::Read, this);
  connect(notifier_, &QSocketNotifier::activated, this, &RailLink::readAvailable);
#endif
  port_ = port;
  ready_ = false;
  want_ = 0;
  sent_ = 0;
  buf_.clear();
  opened_.start();
  timer_.start();
  emit changed();
  return true;
}

void RailLink::close() {
  if (!isOpen())
    return;
  writeByte('s');
  timer_.stop();
#ifdef Q_OS_WIN
  CloseHandle(h_);
  h_ = nullptr;
#else
  delete notifier_;
  notifier_ = nullptr;
  ::close(fd_);
  fd_ = -1;
#endif
  ready_ = false;
  want_ = 0;
  sent_ = 0;
  emit changed();
}

void RailLink::drive(int dir) { want_ = dir > 0 ? 1 : dir < 0 ? -1 : 0; }

int RailLink::sending() const { return !ready() ? 0 : sent_ == 'j' ? -1 : sent_ == 'k' ? 1 : 0; }

bool RailLink::writeByte(char c) {
#ifdef Q_OS_WIN
  DWORD n = 0;
  return h_ && WriteFile(h_, &c, 1, &n, nullptr) && n == 1;
#else
  if (fd_ < 0)
    return false;
  const ssize_t n = ::write(fd_, &c, 1);
  return n == 1 || (n < 0 && errno == EAGAIN);   // a full buffer just skips one heartbeat
#endif
}

void RailLink::fail(const QString &why) {
#ifdef Q_OS_WIN
  if (h_) {
    CloseHandle(h_);
    h_ = nullptr;
  }
#else
  delete notifier_;
  notifier_ = nullptr;
  if (fd_ >= 0)
    ::close(fd_);
  fd_ = -1;
#endif
  timer_.stop();
  ready_ = false;
  want_ = 0;
  sent_ = 0;
  emit changed();
  emit lost(why);
}

void RailLink::readAvailable() {
  char tmp[256];
  [[maybe_unused]] bool got = false;
  for (;;) {
#ifdef Q_OS_WIN
    DWORD n = 0;
    if (!h_ || !ReadFile(h_, tmp, sizeof tmp, &n, nullptr)) {
      fail(QCoreApplication::translate("Studio", "rail Uno disconnected (%1)").arg(port_));
      return;
    }
    if (n == 0)
      break;
#else
    // Raw tty with VMIN = 0: an empty read returns 0, not EAGAIN. Only called when the notifier
    // says readable, so nothing at all on the first read means hang-up (unplugged).
    const ssize_t n = ::read(fd_, tmp, sizeof tmp);
    if ((n < 0 && (errno == EAGAIN || errno == EINTR)) || (n == 0 && got))
      break;
    if (n <= 0) {
      fail(QCoreApplication::translate("Studio", "rail Uno disconnected (%1)").arg(port_));
      return;
    }
    got = true;
#endif
    buf_.append(tmp, int(n));
  }
  int nl;
  while ((nl = buf_.indexOf('\n')) >= 0) {
    const QString text = QString::fromLatin1(buf_.left(nl)).trimmed();
    buf_.remove(0, nl + 1);
    if (text.isEmpty())
      continue;
    if (!ready_ && text.startsWith(QLatin1String("ready"))) {
      ready_ = true;
      emit changed();
    }
    emit line(text);
  }
  if (buf_.size() > 4096)
    buf_.clear();
}

void RailLink::tick() {
#ifdef Q_OS_WIN
  readAvailable();
  if (!isOpen())
    return;
#endif
  if (!ready_) {
    if (opened_.elapsed() < RESET_MS)
      return;
    ready_ = true;   // no "ready" line (other sketch, or no reset): go anyway
    emit changed();
  }
  const char c = want_ < 0 ? 'j' : want_ > 0 ? 'k' : 's';
  if (c != sent_ || (c != 's' && lastBeat_.elapsed() >= HEARTBEAT_MS)) {
    if (!writeByte(c)) {
      fail(QCoreApplication::translate("Studio", "rail Uno disconnected (%1)").arg(port_));
      return;
    }
    sent_ = c;
    lastBeat_.start();
  }
}

}  // namespace z1
