#ifndef RAIL_TELEOP_H
#define RAIL_TELEOP_H

#include <atomic>
#include <chrono>
#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <sensor_msgs/JointState.h>

// Keyboard jog for the 7th-axis rail (z1_ext_gazebo/launch/z1_rail.launch).
// Turns a -1/0/+1 key direction into a trapezoidal motion profile (rail_speed, rail_accel),
// like the step pulses a TB6600 would get, and publishes the profile position to
// /z1_gazebo/rail_controller/command (std_msgs/Float64, metres), soft-limited to
// rail_lower .. rail_upper.
// requestHome() (called when the arm enters calibration) homes like the real axis: drive to
// the - limit switch at rail_home_speed, stop when it trips (rail_switch_pos, read from
// /z1_gazebo/joint_states), then back off rail_home_backoff.
class RailTeleop{
public:
    RailTeleop();
    // direction: +1 / -1 while a jog key is held, 0 otherwise. Call periodically.
    void update(double direction);
    // Thread-safe; may be called from the FSM thread.
    void requestHome(){_homeRequested = true;}
private:
    enum class Mode{WAITING, ON, OFF};
    enum class Home{IDLE, SEEK, BACKOFF};
    void _jointStateCallback(const sensor_msgs::JointState::ConstPtr& msg);
    void _publish();
    // Advances _target/_vel by dt toward velocity vWant, never passing [lo, hi]
    // (decelerates in time to stop at the bounds).
    void _step(double vWant, double lo, double hi, double dt);

    ros::CallbackQueue _queue;   // own queue: IOROS's spinOnce() never runs our callback
    ros::NodeHandle _nh;
    ros::Subscriber _sub;
    ros::Publisher _pub;
    Mode _mode = Mode::WAITING;
    Home _home = Home::IDLE;
    double _target = 0.0;     // m, profile position (what is commanded)
    double _vel = 0.0;        // m/s, profile velocity
    double _measured = 0.0;   // m, rail_joint position from joint_states
    double _speed;            // m/s, jog speed
    double _accel;            // m/s^2
    double _lower, _upper;    // m, soft limits (inside the +-0.52 hard stops)
    double _homeSpeed;        // m/s, speed toward the switch
    double _switchPos;        // m, rail_joint position where the - switch trips
    double _backoff;          // m, distance moved off the switch after it trips
    double _homeGoal = 0.0;
    bool _moving = false;     // a jog key was held on the previous update
    std::atomic<bool> _homeRequested{false};
    std::chrono::steady_clock::time_point _last;
};

#endif
