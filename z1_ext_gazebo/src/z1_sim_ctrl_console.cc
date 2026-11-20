// sim_ctrl console: runs `sim_ctrl k` inside gzclient, so the sim needs no second terminal.
//
// Unitree's Keyboard reader (z1_controller/include/control/keyboard.h) reads raw bytes from its
// tty and treats a key as released after 80 ms without a character. So sim_ctrl gets a pseudo-
// terminal (forkpty), like z1_controller/sim/z1_gamepad.py does, and this widget writes into it:
//   - printable keys as typed, Enter = \r, Backspace = 0x7f, arrows = ESC [ A/B/C/D;
//   - a held key is resent every 25 ms after 150 ms (taps stay single characters, e.g. when
//     typing a teach-repeat name; holds jog smoothly); only the latest key repeats, matching the
//     one-key-at-a-time reader;
//   - losing focus stops the repeat, so the arm stops within 80 ms.
// sim_ctrl starts once the sim is live, and dies with gzclient (PR_SET_PDEATHSIG) or on close.
#include "z1_sim_ctrl_console.hh"

#include <dirent.h>
#include <fcntl.h>
#include <pty.h>
#include <signal.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <fstream>

#include <QApplication>
#include <QFontDatabase>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QRegularExpression>
#include <QScrollBar>
#include <QVBoxLayout>

namespace z1_ext
{
namespace
{
std::string Env(pid_t pid, const std::string &name)
{
  std::ifstream f("/proc/" + std::to_string(pid) + "/environ", std::ios::binary);
  std::string entry;
  while (std::getline(f, entry, '\0'))
    if (entry.compare(0, name.size() + 1, name + "=") == 0)
      return entry.substr(name.size() + 1);
  return "";
}

std::string MasterUri()
{
  const char *m = std::getenv("ROS_MASTER_URI");
  return m ? m : "";
}
}  // namespace

// ---------------------------------------------------------------- KeyTerm

KeyTerm::KeyTerm(QWidget *parent) : QPlainTextEdit(parent)
{
  setReadOnly(true);
  setUndoRedoEnabled(false);
  setMaximumBlockCount(2000);
  setFocusPolicy(Qt::StrongFocus);
  setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
  delay_.setSingleShot(true);
  delay_.setInterval(150);
  repeat_.setInterval(25);
  QObject::connect(&delay_, &QTimer::timeout, [this] { repeat_.start(); });
  qApp->installEventFilter(this);   // to tell real clicks from hover focus steals
  QObject::connect(&repeat_, &QTimer::timeout, [this] {
    if (sink)
      sink(held_bytes_);
  });
}

// Stops sending; keeps down_key_ so a key still held after a focus steal can resume.
void KeyTerm::StopRepeat()
{
  delay_.stop();
  repeat_.stop();
}

bool KeyTerm::eventFilter(QObject *o, QEvent *e)
{
  if (e->type() == QEvent::MouseButtonPress || e->type() == QEvent::MouseButtonDblClick)
    click_.start();
  return QPlainTextEdit::eventFilter(o, e);
}

// Gazebo's main window has single-letter shortcuts (t, r, s, ...). Claim every key while focused
// so they reach sim_ctrl instead.
bool KeyTerm::event(QEvent *e)
{
  if (e->type() == QEvent::ShortcutOverride)
  {
    e->accept();
    return true;
  }
  return QPlainTextEdit::event(e);
}

void KeyTerm::keyPressEvent(QKeyEvent *e)
{
  e->accept();
  QByteArray b;
  bool repeat = true;
  switch (e->key())
  {
    case Qt::Key_Up: b = "\x1b[A"; break;
    case Qt::Key_Down: b = "\x1b[B"; break;
    case Qt::Key_Right: b = "\x1b[C"; break;
    case Qt::Key_Left: b = "\x1b[D"; break;
    case Qt::Key_Return:
    case Qt::Key_Enter: b = "\r"; repeat = false; break;
    case Qt::Key_Backspace: b = "\x7f"; break;
    case Qt::Key_Escape: b = "\x1b"; repeat = false; break;
    case Qt::Key_Tab: b = "\t"; repeat = false; break;
    default: b = e->text().toUtf8(); break;
  }
  if (b.isEmpty() || !sink)
    return;
  if (e->isAutoRepeat())
  {
    // We do our own repeat. Auto-repeat only resumes it for the key we saw really pressed here
    // (focus was stolen while it stayed down). Auto-repeats with no real press behind them, e.g.
    // a key XWayland thinks is stuck, are ignored.
    if (repeat && e->key() == down_key_ && !delay_.isActive() && !repeat_.isActive())
      repeat_.start();
    return;
  }
  sink(b);
  StopRepeat();
  down_key_ = 0;
  if (repeat)
  {
    down_key_ = e->key();
    held_bytes_ = b;
    delay_.start();
  }
}

void KeyTerm::keyReleaseEvent(QKeyEvent *e)
{
  e->accept();
  if (!e->isAutoRepeat() && e->key() == down_key_)
  {
    StopRepeat();
    down_key_ = 0;
  }
}

void KeyTerm::focusInEvent(QFocusEvent *e)
{
  setStyleSheet("QPlainTextEdit { border: 2px solid #43a047; }");
  QPlainTextEdit::focusInEvent(e);
}

void KeyTerm::focusOutEvent(QFocusEvent *e)
{
  StopRepeat();   // always: a release delivered elsewhere must never leave a key repeating
  // Gazebo's 3D view grabs focus whenever the mouse merely passes over it (reported as a mouse
  // focus change). Only a real click, Tab or switching windows should take the keyboard away
  // from sim_ctrl, so take it back when no mouse button was pressed just now.
  const bool by_mouse_or_code =
      e->reason() == Qt::MouseFocusReason || e->reason() == Qt::OtherFocusReason;
  const bool clicked_just_now = click_.isValid() && click_.elapsed() < 300;
  const bool hover_steal = by_mouse_or_code && !clicked_just_now;
  if (hover_steal && isVisible() && window()->isActiveWindow())
  {
    QTimer::singleShot(0, this, [this] {
      QWidget *f = QApplication::focusWidget();
      if (f != this && (!f || f->window() == window()) && !QApplication::activeModalWidget() &&
          !QApplication::activePopupWidget())
        setFocus(Qt::OtherFocusReason);
    });
  }
  setStyleSheet("QPlainTextEdit { border: 2px solid #3a3a3a; }");
  QPlainTextEdit::focusOutEvent(e);
}

void KeyTerm::hideEvent(QHideEvent *e)
{
  StopRepeat();
  QPlainTextEdit::hideEvent(e);
}

// ---------------------------------------------------------------- SimCtrlConsole

SimCtrlConsole::SimCtrlConsole(const std::string &exe, QWidget *parent)
  : QWidget(parent), exe_(exe)
{
  setStyleSheet(
      "QWidget { background: #1e1e1e; color: #ddd; }"
      "QPlainTextEdit { background: #111; color: #ddd; border: 2px solid #3a3a3a; }"
      "QPushButton { padding: 3px 10px; color: white; background: #455a64; border: none;"
      "              border-radius: 3px; }");
  state_ = new QLabel("<b>sim_ctrl</b> &nbsp; waiting for the sim...");
  restart_ = new QPushButton("Restart controller");
  auto *hint = new QLabel("<span style='color:#999'>click the console, then use the sim_ctrl "
                          "keys (` 1 2 3 ... q/a w/s ..., x/z rail)</span>");
  term_ = new KeyTerm;
  term_->sink = [this](const QByteArray &b) {
    if (master_ >= 0 && ::write(master_, b.constData(), b.size()) < 0)
    {
      // child gone; Poll() reports it
    }
  };
  QObject::connect(restart_, &QPushButton::clicked, [this] { Restart(); });

  auto *head = new QHBoxLayout;
  head->addWidget(state_);
  head->addWidget(restart_);
  head->addWidget(hint, 1);
  auto *col = new QVBoxLayout;
  col->setContentsMargins(6, 4, 6, 6);
  col->addLayout(head);
  col->addWidget(term_, 1);
  setLayout(col);
  setMinimumHeight(150);

  poll_.setInterval(200);
  QObject::connect(&poll_, &QTimer::timeout, [this] { Poll(); });
  poll_.start();
}

SimCtrlConsole::~SimCtrlConsole()
{
  Stop(1000);
}

void SimCtrlConsole::FocusTerm()
{
  term_->setFocus(Qt::OtherFocusReason);
}

void SimCtrlConsole::SimLive()
{
  if (auto_done_)
    return;
  auto_done_ = true;
  Start();
  if (pid_ > 0)
    FocusTerm();
}

void SimCtrlConsole::Restart()
{
  Stop(1000);
  Start();
  FocusTerm();
}

// Another sim_ctrl on the same ROS master would fight ours over the joint commands.
pid_t SimCtrlConsole::OtherSimCtrl() const
{
  const std::string uri = MasterUri();
  DIR *d = opendir("/proc");
  if (!d)
    return -1;
  pid_t found = -1;
  while (dirent *e = readdir(d))
  {
    const pid_t pid = std::atoi(e->d_name);
    if (pid <= 0 || pid == pid_)
      continue;
    std::ifstream comm("/proc/" + std::string(e->d_name) + "/comm");
    std::string name;
    if (!std::getline(comm, name) || name != "sim_ctrl")
      continue;
    const std::string other = Env(pid, "ROS_MASTER_URI");
    if (other.empty() || uri.empty() || other == uri)
    {
      found = pid;
      break;
    }
  }
  closedir(d);
  return found;
}

void SimCtrlConsole::Start()
{
  if (pid_ > 0)
    return;
  if (const pid_t other = OtherSimCtrl(); other > 0)
  {
    Note(QString("Another sim_ctrl is already running (pid %1), probably in an old terminal. "
                 "Quit it (Ctrl-C there), then press Restart controller.").arg(other));
    state_->setText("<b>sim_ctrl</b> &nbsp; <span style='color:#fdd835'>not started: another "
                    "sim_ctrl is running</span>");
    return;
  }
  if (access(exe_.c_str(), X_OK) != 0)
  {
    Note(QString("Can't run %1: %2. Build it: cd z1_controller && mkdir -p build_sim && "
                 "cd build_sim && cmake .. && make")
             .arg(QString::fromStdString(exe_), QString::fromLocal8Bit(std::strerror(errno))));
    state_->setText("<b>sim_ctrl</b> &nbsp; <span style='color:#e53935'>not built</span>");
    return;
  }

  // Everything the child needs, prepared before fork (only async-signal-safe calls after it).
  const std::string dir = exe_.substr(0, exe_.rfind('/'));
  const std::string exe = exe_;
  const pid_t parent = getpid();
  struct winsize ws = {};
  ws.ws_row = 40;
  ws.ws_col = 160;
  int master = -1;
  const pid_t pid = forkpty(&master, nullptr, nullptr, &ws);
  if (pid < 0)
  {
    Note(QString("forkpty failed: %1").arg(QString::fromLocal8Bit(std::strerror(errno))));
    return;
  }
  if (pid == 0)
  {
    prctl(PR_SET_PDEATHSIG, SIGTERM);
    if (getppid() != parent)
      _exit(1);   // gzclient died between fork and prctl
    for (int fd = 3; fd < 1024; ++fd)
      ::close(fd);   // don't hold gzclient's sockets
    if (chdir(dir.c_str()) != 0)
      _exit(126);
    execl(exe.c_str(), exe.c_str(), "k", static_cast<char *>(nullptr));
    _exit(127);
  }

  pid_ = pid;
  master_ = master;
  fcntl(master_, F_SETFL, fcntl(master_, F_GETFL) | O_NONBLOCK);
  fcntl(master_, F_SETFD, FD_CLOEXEC);
  notifier_ = new QSocketNotifier(master_, QSocketNotifier::Read, this);
  QObject::connect(notifier_, &QSocketNotifier::activated, [this] { OnReadable(); });
  Note(QString("started %1 k (pid %2)").arg(QString::fromStdString(exe_)).arg(pid_));
  state_->setText(QString("<b>sim_ctrl</b> &nbsp; <span style='color:#66bb6a'>running</span> "
                          "(pid %1)").arg(pid_));
}

void SimCtrlConsole::Stop(int grace_ms)
{
  term_->StopRepeat();
  if (pid_ > 0)
  {
    kill(pid_, SIGINT);
    int status = 0;
    bool gone = false;
    for (int t = 0; t < grace_ms && !gone; t += 20)
    {
      gone = waitpid(pid_, &status, WNOHANG) == pid_;
      if (!gone)
        usleep(20000);
    }
    if (!gone)
    {
      kill(pid_, SIGKILL);
      waitpid(pid_, &status, 0);
    }
    pid_ = -1;
  }
  if (notifier_)
  {
    notifier_->setEnabled(false);
    delete notifier_;
    notifier_ = nullptr;
  }
  if (master_ >= 0)
  {
    ::close(master_);
    master_ = -1;
  }
}

void SimCtrlConsole::OnReadable()
{
  char buf[4096];
  QByteArray data;
  while (true)
  {
    const ssize_t n = ::read(master_, buf, sizeof(buf));
    if (n > 0)
    {
      data.append(buf, static_cast<int>(n));
      continue;
    }
    if (n < 0 && (errno == EAGAIN || errno == EINTR))
      break;
    notifier_->setEnabled(false);   // EOF / EIO: child closed the pty; Poll() reaps it
    break;
  }
  if (!data.isEmpty())
    Append(QString::fromUtf8(data));
}

void SimCtrlConsole::Poll()
{
  if (pid_ <= 0)
    return;
  int status = 0;
  if (waitpid(pid_, &status, WNOHANG) != pid_)
    return;
  OnReadable();   // last output
  pid_ = -1;
  const QString how = WIFEXITED(status) ? QString("exited (code %1)").arg(WEXITSTATUS(status))
                                        : QString("killed (signal %1)").arg(WTERMSIG(status));
  Stop(0);
  Note("sim_ctrl " + how);
  state_->setText("<b>sim_ctrl</b> &nbsp; <span style='color:#fdd835'>" + how +
                  "</span> - press Restart controller");
}

void SimCtrlConsole::Append(const QString &raw)
{
  static const QRegularExpression ansi("\x1b(\\[[0-9;?]*[ -/]*[@-~]|[()][0-9A-Za-z]|[=>78])");
  QString text = raw;
  text.remove(ansi);
  text.replace("\r\n", "\n");
  text.remove('\r');
  text.remove('\a');
  QScrollBar *bar = term_->verticalScrollBar();
  const bool at_end = bar->value() == bar->maximum();
  QTextCursor c(term_->document());
  c.movePosition(QTextCursor::End);
  c.insertText(text);
  if (at_end)
    bar->setValue(bar->maximum());
}

void SimCtrlConsole::Note(const QString &text)
{
  Append("\n[panel] " + text + "\n");
}
}  // namespace z1_ext

