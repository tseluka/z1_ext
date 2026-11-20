// Teach panel for the Gazebo Z1: Start / Stop recording buttons in the gzclient window.
// See z1_teach_panel.cc for what it records and where it writes.
#ifndef Z1_EXT_GAZEBO_Z1_TEACH_PANEL_HH
#define Z1_EXT_GAZEBO_Z1_TEACH_PANEL_HH

#include <array>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#ifndef Q_MOC_RUN   // moc chokes on boost/gazebo headers
#include <gazebo/gui/GuiPlugin.hh>
#include <gazebo/gui/qt.h>
#include <QInputDialog>
#include <QMainWindow>
#include <QPointer>
#include <QDockWidget>
#include <QToolBar>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <rosgraph_msgs/Clock.h>
#include <unitree_legged_msgs/MotorState.h>
#endif

#include "z1_sim_ctrl_console.hh"

namespace z1_ext
{
class TeachPanel : public gazebo::GUIPlugin
{
  Q_OBJECT

public:
  TeachPanel();
  ~TeachPanel() override;

private slots:
  void OnStart();
  void OnStop();
  void Refresh();
  void Dock();

private:
  using Row = std::array<double, 14>;   // q1..q6, gripperQ, qd1..qd6, gripperQd

  void OnJoint(const unitree_legged_msgs::MotorState::ConstPtr &msg, int i);
  void OnClock(const rosgraph_msgs::Clock::ConstPtr &msg);
  std::vector<std::string> MissingLocked() const;
  void TickLocked();
  void SaveDialog(std::vector<Row> rows);
  bool WriteTraj(const std::string &path, const std::vector<Row> &rows, std::string *err) const;

  // ROS side. Our own queue + spinner, so we never depend on who else spins in gzclient.
  std::unique_ptr<ros::NodeHandle> nh_;
  ros::CallbackQueue queue_;
  std::unique_ptr<ros::AsyncSpinner> spinner_;
  std::vector<ros::Subscriber> subs_;

  // Shared with the ROS callbacks, guarded by mutex_.
  mutable std::mutex mutex_;
  std::array<double, 7> q_{}, dq_{};
  std::array<double, 7> seen_t_;          // steady-clock seconds of each joint's last message
  std::array<double, 6> qf_{}, dqf_{};
  bool have_filter_ = false;
  bool have_tick_ = false;
  double next_tick_ = 0.0;
  double last_tick_ = -1e9;               // steady-clock seconds of the last recorded tick
  double last_clock_ = -1e9;              // steady-clock seconds of the last /clock message
  bool recording_ = false;
  std::vector<Row> rows_;

  std::string config_dir_;
  double started_ = 0.0;                  // steady-clock seconds the panel came up
  bool busy_ = false;                     // save dialog open

  QPointer<QFrame> panel_;
  QPointer<QToolBar> toolbar_;
  QPointer<QDockWidget> dock_;            // sim_ctrl console (unless Z1_SIM_CTRL_ENABLE=0)
  SimCtrlConsole *console_ = nullptr;     // owned by dock_
  int dock_tries_ = 0;
  QLabel *status_ = nullptr;
  QPushButton *start_ = nullptr;
  QPushButton *stop_ = nullptr;
};
}  // namespace z1_ext

#endif
