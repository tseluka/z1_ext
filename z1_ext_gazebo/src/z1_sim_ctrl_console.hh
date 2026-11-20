// sim_ctrl console for the Gazebo teach panel: runs `sim_ctrl k` in a pseudo-terminal inside
// gzclient, shows its output and forwards key presses to it. See z1_sim_ctrl_console.cc.
#ifndef Z1_EXT_GAZEBO_Z1_SIM_CTRL_CONSOLE_HH
#define Z1_EXT_GAZEBO_Z1_SIM_CTRL_CONSOLE_HH

#include <sys/types.h>

#include <functional>
#include <string>

#include <QByteArray>
#include <QElapsedTimer>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSocketNotifier>
#include <QTimer>
#include <QWidget>

namespace z1_ext
{
// Read-only text view that turns key presses into terminal bytes while it has focus.
class KeyTerm : public QPlainTextEdit
{
public:
  explicit KeyTerm(QWidget *parent = nullptr);
  std::function<void(const QByteArray &)> sink;
  void StopRepeat();

protected:
  bool event(QEvent *e) override;
  bool eventFilter(QObject *o, QEvent *e) override;
  void keyPressEvent(QKeyEvent *e) override;
  void keyReleaseEvent(QKeyEvent *e) override;
  void focusInEvent(QFocusEvent *e) override;
  void focusOutEvent(QFocusEvent *e) override;
  void hideEvent(QHideEvent *e) override;

private:
  QElapsedTimer click_;     // last mouse button press anywhere in the app
  int down_key_ = 0;        // last key really pressed here and not yet released
  QByteArray held_bytes_;
  QTimer delay_;    // hold this long before repeating, so taps stay single characters
  QTimer repeat_;   // then resend every 25 ms (the reader drops a key after 80 ms of silence)
};

class SimCtrlConsole : public QWidget
{
public:
  SimCtrlConsole(const std::string &exe, QWidget *parent = nullptr);
  ~SimCtrlConsole() override;

  // Called by the panel whenever the sim is live (clock + joint states); starts sim_ctrl once.
  void SimLive();
  void FocusTerm();

private:
  void Start();
  void Stop(int grace_ms);
  void Restart();
  void OnReadable();
  void Poll();
  void Append(const QString &text);
  void Note(const QString &text);
  pid_t OtherSimCtrl() const;

  std::string exe_;
  pid_t pid_ = -1;
  int master_ = -1;
  bool auto_done_ = false;
  QSocketNotifier *notifier_ = nullptr;
  QTimer poll_;
  QLabel *state_ = nullptr;
  QPushButton *restart_ = nullptr;
  KeyTerm *term_ = nullptr;
};
}  // namespace z1_ext

#endif
