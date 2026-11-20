// Teach panel for the Gazebo Z1 (gzclient GUI plugin, loaded by launch/include/z1_gui.launch).
//
// Same recorder as z1_controller/sim/z1_teach_sim.py, with buttons instead of keys: it only
// listens to the joint states, never commands the arm. On Stop it asks for a name and writes
//
//     <Z1_TEACH_DIR>/Traj_<name>.csv      (default z1_controller/config)
//
// which is the file the real teach mode (key 7) writes and teach-repeat (key 8) reads. One row
// per 4 ms control tick on sim time (/clock):
//
//     <i>, q1..q6, gripperQ, qd1..qd6, gripperQd,
//
// q and qd low-passed at 3 Hz like LowlevelState::getQFiltered()/getQdFiltered() on the real
// arm; gripper columns raw. The rail isn't recorded.
//
// It also runs `sim_ctrl k` itself in a console docked at the bottom of the window
// (z1_sim_ctrl_console.cc), so the sim needs no second terminal. Z1_SIM_CTRL_ENABLE=0 turns that
// off (launch arg sim_ctrl:=false), e.g. when z1_gamepad.py starts its own sim_ctrl.
#include "z1_teach_panel.hh"

#include <sys/stat.h>
#include <unistd.h>

#include <chrono>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace z1_ext
{
namespace
{
constexpr double DT = 1.0 / 250.0;     // controller tick (ctrlComp->dt)
constexpr double FILTER_FC = 3.0;      // Hz, LowlevelState's LPFilter cutoff
constexpr size_t MIN_ROWS = 50;        // 0.2 s; shorter takes are dropped
const char *const JOINT_NAMES[7] = {"Joint01", "Joint02", "Joint03", "Joint04",
                                    "Joint05", "Joint06", "gripper"};
const char *const TOPICS[7] = {
    "/z1_gazebo/Joint01_controller/state", "/z1_gazebo/Joint02_controller/state",
    "/z1_gazebo/Joint03_controller/state", "/z1_gazebo/Joint04_controller/state",
    "/z1_gazebo/Joint05_controller/state", "/z1_gazebo/Joint06_controller/state",
    "/z1_gazebo/gripper_controller/state"};

double Now()
{
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}
}  // namespace

TeachPanel::TeachPanel()
{
  seen_t_.fill(-1e9);
  started_ = Now();

  const char *dir = std::getenv("Z1_TEACH_DIR");
  config_dir_ = (dir && *dir) ? dir : "/z1_ext/z1_controller/config";

  // --- UI ---
  // Gazebo parents GUI plugins to its OpenGL view, which Ogre paints straight to the screen, so
  // any widget on it glitches (black / stale) while the window resizes. The panel is therefore
  // built as its own widget and docked as a toolbar on the main window (Dock()); this plugin
  // widget stays 0x0 inside the GL view.
  setFixedSize(0, 0);
  panel_ = new QFrame;
  panel_->setObjectName("z1panel");
  panel_->setStyleSheet(
      "QFrame#z1panel { background-color: #1e1e1e; }"
      "QLabel { color: white; background: transparent; }"
      "QPushButton { padding: 3px 10px; color: white; background: #455a64; border: none;"
      "              border-radius: 3px; }"
      "QPushButton:disabled { color: #777; background: #3a3a3a; }"
      "QPushButton#z1start:enabled { background: #c62828; font-weight: bold; }"
      "QPushButton#z1stop:enabled { background: #2e7d32; font-weight: bold; }");
  auto *title = new QLabel("<b>Z1 teach</b>");
  status_ = new QLabel("waiting for Gazebo...");
  // buttons first; the status takes what's left and is clipped on narrow windows
  status_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
  status_->setMinimumWidth(0);
  start_ = new QPushButton("Start recording");
  stop_ = new QPushButton("Stop recording");
  start_->setObjectName("z1start");
  stop_->setObjectName("z1stop");
  start_->setEnabled(false);
  stop_->setEnabled(false);
  connect(start_, SIGNAL(clicked()), this, SLOT(OnStart()));
  connect(stop_, SIGNAL(clicked()), this, SLOT(OnStop()));

  auto *row = new QHBoxLayout;
  row->setContentsMargins(8, 3, 8, 3);
  row->setSpacing(12);
  row->addWidget(title);
  row->addWidget(start_);
  row->addWidget(stop_);
  row->addWidget(status_, 1);
  panel_->setLayout(row);
  panel_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);   // fill the toolbar
  QTimer::singleShot(0, this, SLOT(Dock()));

  // --- ROS ---
  if (!ros::isInitialized())
  {
    int argc = 0;
    ros::init(argc, nullptr, "gazebo_gui_teach",
              ros::init_options::NoSigintHandler | ros::init_options::AnonymousName);
  }
  nh_.reset(new ros::NodeHandle);
  nh_->setCallbackQueue(&queue_);
  for (int i = 0; i < 7; ++i)
    subs_.push_back(nh_->subscribe<unitree_legged_msgs::MotorState>(
        TOPICS[i], 1, boost::bind(&TeachPanel::OnJoint, this, _1, i)));
  subs_.push_back(nh_->subscribe("/clock", 10, &TeachPanel::OnClock, this));
  spinner_.reset(new ros::AsyncSpinner(1, &queue_));
  spinner_->start();

  auto *timer = new QTimer(this);
  connect(timer, SIGNAL(timeout()), this, SLOT(Refresh()));
  timer->start(100);
}

TeachPanel::~TeachPanel()
{
  if (dock_)
    delete dock_.data();      // stops sim_ctrl
  if (toolbar_)
    delete toolbar_.data();   // owns panel_
  else if (panel_ && !panel_->parent())
    delete panel_.data();
  if (spinner_)
    spinner_->stop();
  for (auto &s : subs_)
    s.shutdown();
}

// Put the panel in a toolbar on Gazebo's main window: plain Qt, never painted over by Ogre.
void TeachPanel::Dock()
{
  QMainWindow *win = nullptr;
  for (QWidget *w : QApplication::topLevelWidgets())
    if ((win = qobject_cast<QMainWindow *>(w)))
      break;
  if (!win)
  {
    if (++dock_tries_ < 50)   // main window not up yet: retry for ~5 s
    {
      QTimer::singleShot(100, this, SLOT(Dock()));
      return;
    }
    // Last resort: the old overlay in the 3D view (glitches on resize, but usable).
    setMinimumSize(0, 0);
    setMaximumSize(QWIDGETSIZE_MAX, QWIDGETSIZE_MAX);
    panel_->setParent(this);
    auto *l = new QHBoxLayout;
    l->setContentsMargins(0, 0, 0, 0);
    l->addWidget(panel_);
    setLayout(l);
    move(10, 10);
    resize(panel_->sizeHint());
    panel_->show();
    return;
  }
  toolbar_ = new QToolBar("Z1 teach", win);
  toolbar_->setObjectName("z1_teach_toolbar");
  toolbar_->setMovable(false);
  toolbar_->setFloatable(false);
  toolbar_->setStyleSheet("QToolBar { background: #1e1e1e; border: none; padding: 0; }");
  toolbar_->addWidget(panel_);
  win->addToolBar(Qt::TopToolBarArea, toolbar_);
  toolbar_->show();

  const char *enable = std::getenv("Z1_SIM_CTRL_ENABLE");
  if (enable && (std::string(enable) == "0" || std::string(enable) == "false"))
    return;
  const char *exe = std::getenv("Z1_SIM_CTRL");
  dock_ = new QDockWidget("sim_ctrl", win);
  dock_->setObjectName("z1_sim_ctrl_dock");
  dock_->setFeatures(QDockWidget::NoDockWidgetFeatures);
  dock_->setTitleBarWidget(new QWidget);   // the console has its own header
  console_ = new SimCtrlConsole((exe && *exe) ? exe : "/z1_ext/z1_controller/build_sim/sim_ctrl");
  dock_->setWidget(console_);
  win->addDockWidget(Qt::BottomDockWidgetArea, dock_);
  win->resizeDocks({dock_}, {220}, Qt::Vertical);
}

void TeachPanel::OnJoint(const unitree_legged_msgs::MotorState::ConstPtr &msg, int i)
{
  std::lock_guard<std::mutex> lock(mutex_);
  q_[i] = msg->q;
  dq_[i] = msg->dq;
  seen_t_[i] = Now();
}

void TeachPanel::OnClock(const rosgraph_msgs::Clock::ConstPtr &msg)
{
  const double now = msg->clock.toSec();
  std::lock_guard<std::mutex> lock(mutex_);
  last_clock_ = Now();
  if (!MissingLocked().empty())
    return;
  if (!have_tick_ || now < next_tick_ - 1.0)   // first tick / sim reset
  {
    next_tick_ = now;
    have_tick_ = true;
  }
  while (next_tick_ <= now)
  {
    TickLocked();
    next_tick_ += DT;
  }
  last_tick_ = Now();
}

// Arm joints with no state message in the last 0.5 s (the gripper is optional).
std::vector<std::string> TeachPanel::MissingLocked() const
{
  std::vector<std::string> out;
  const double now = Now();
  for (int i = 0; i < 6; ++i)
    if (now - seen_t_[i] > 0.5)
      out.push_back(JOINT_NAMES[i]);
  return out;
}

void TeachPanel::TickLocked()
{
  static const double w = 1.0 / (1.0 + 1.0 / (2.0 * M_PI * DT * FILTER_FC));
  for (int j = 0; j < 6; ++j)
  {
    if (!have_filter_)
    {
      qf_[j] = q_[j];
      dqf_[j] = dq_[j];
    }
    else
    {
      qf_[j] = w * q_[j] + (1 - w) * qf_[j];
      dqf_[j] = w * dq_[j] + (1 - w) * dqf_[j];
    }
  }
  have_filter_ = true;
  if (recording_)
  {
    Row r;
    for (int j = 0; j < 6; ++j)
    {
      r[j] = qf_[j];
      r[7 + j] = dqf_[j];
    }
    r[6] = q_[6];
    r[13] = dq_[6];
    rows_.push_back(r);
  }
}

void TeachPanel::Refresh()
{
  bool live, recording;
  size_t n;
  std::array<double, 6> qf;
  std::vector<std::string> missing;
  bool clock_ok;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double now = Now();
    live = now - last_tick_ < 1.0;
    clock_ok = now - last_clock_ < 1.0;
    if (!live && clock_ok)
      missing = MissingLocked();
    recording = recording_;
    n = rows_.size();
    qf = qf_;
  }

  QString text;
  if (recording)
  {
    QString qs;
    for (double v : qf)
      qs += QString().sprintf("%+.2f ", v);
    text = QString("<span style='background:#c62828; padding:2px'>&nbsp;● REC&nbsp;</span>"
                   "&nbsp; %1 s &nbsp; %2 rows &nbsp; <span style='color:#aaa'>q: %3</span>")
               .arg(n * DT, 0, 'f', 2)
               .arg(n)
               .arg(qs.trimmed());
  }
  else if (live)
    text = "<span style='color:#aaa'>IDLE - press Start recording</span>";
  else if (Now() - started_ < 3.0)
    text = "<span style='color:#aaa'>waiting for Gazebo...</span>";
  else if (!clock_ok)
    text = "<span style='color:#fdd835'>No sim clock: press Play</span>";
  else
  {
    QString names;
    for (auto &m : missing)
      names += (names.isEmpty() ? "" : ",") + QString::fromStdString(m);
    text = QString("<span style='color:#fdd835'>No state from %1: restart the sim "
                   "(one roslaunch only)</span>").arg(names);
  }
  status_->setText(text);
  if (live && console_)
    console_->SimLive();   // starts sim_ctrl the first time the sim is up
  start_->setEnabled(!busy_ && !recording && live);
  stop_->setEnabled(!busy_ && recording);
}

void TeachPanel::OnStart()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (recording_ || Now() - last_tick_ >= 1.0)
      return;
    rows_.clear();
    recording_ = true;
  }
  QApplication::beep();
  Refresh();
  if (console_)
    console_->FocusTerm();   // back to jogging without another click
}

void TeachPanel::OnStop()
{
  std::vector<Row> rows;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!recording_)
      return;
    recording_ = false;
    rows.swap(rows_);
  }
  QApplication::beep();
  busy_ = true;
  Refresh();
  SaveDialog(std::move(rows));
  busy_ = false;
  Refresh();
  if (console_)
    console_->FocusTerm();
}

void TeachPanel::SaveDialog(std::vector<Row> rows)
{
  const double secs = rows.size() * DT;
  if (rows.size() < MIN_ROWS)
  {
    QMessageBox::information(panel_, "Z1 teach",
                             QString("Take too short (%1 s), discarded.").arg(secs, 0, 'f', 2));
    return;
  }

  const QRegExp name_re("^[A-Za-z0-9_-]+$");   // Unitree reads the name with `cin >>`
  QString name;
  std::string path;
  while (true)
  {
    bool ok = false;
    name = QInputDialog::getText(
               panel_, "Save take",
               QString("Recorded %1 rows (%2 s).\n\nName of this record:")
                   .arg(rows.size())
                   .arg(secs, 0, 'f', 2),
               QLineEdit::Normal, name, &ok)
               .trimmed();
    if (!ok || name.isEmpty())
    {
      if (QMessageBox::question(panel_, "Z1 teach", "Discard this take?",
                                QMessageBox::Yes | QMessageBox::No,
                                QMessageBox::No) == QMessageBox::Yes)
        return;
      continue;
    }
    if (!name_re.exactMatch(name))
    {
      QMessageBox::warning(panel_, "Z1 teach", "Use letters, digits, _ and - only.");
      continue;
    }
    path = config_dir_ + "/Traj_" + name.toStdString() + ".csv";
    if (access(path.c_str(), F_OK) == 0 &&
        QMessageBox::question(panel_, "Z1 teach",
                              QString("Traj_%1.csv exists. Overwrite?").arg(name),
                              QMessageBox::Yes | QMessageBox::No,
                              QMessageBox::No) != QMessageBox::Yes)
      continue;
    std::string err;
    if (!WriteTraj(path, rows, &err))
    {
      QMessageBox::critical(panel_, "Z1 teach",
                            QString("Could not write %1:\n%2")
                                .arg(QString::fromStdString(path), QString::fromStdString(err)));
      continue;
    }
    break;
  }

  QString msg = QString("Saved z1_controller/config/Traj_%1.csv\n\n"
                        "Replay: in sim_ctrl / z1_ctrl press 2, then 8, then type %1")
                    .arg(name);
  if (name.size() > 10)
    msg += "\n\n(SDK teachRepeat() only takes names up to 10 characters; keys 7/8 are fine.)";
  QMessageBox::information(panel_, "Z1 teach", msg);
}

bool TeachPanel::WriteTraj(const std::string &path, const std::vector<Row> &rows,
                           std::string *err) const
{
  const std::string tmp = path + ".tmp";
  FILE *f = std::fopen(tmp.c_str(), "w");
  if (!f)
  {
    *err = std::strerror(errno);
    return false;
  }
  for (size_t i = 0; i < rows.size(); ++i)
  {
    std::fprintf(f, "%zu, ", i);
    for (double v : rows[i])
      std::fprintf(f, "%.6f, ", v);
    std::fputc('\n', f);
  }
  const bool ok = std::fflush(f) == 0 && !std::ferror(f);
  std::fclose(f);
  if (!ok || std::rename(tmp.c_str(), path.c_str()) != 0)
  {
    *err = std::strerror(errno);
    std::remove(tmp.c_str());
    return false;
  }
  // gzclient runs as root in the container; give the file to whoever owns config/ on the host.
  struct stat st;
  if (stat(config_dir_.c_str(), &st) == 0 && chown(path.c_str(), st.st_uid, st.st_gid) != 0)
  {
    // not fatal: the file is written, just root-owned
  }
  return true;
}

GZ_REGISTER_GUI_PLUGIN(TeachPanel)
}  // namespace z1_ext
