#include "RailTeleop.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <std_msgs/Float64.h>

RailTeleop::RailTeleop(){
    _nh.setCallbackQueue(&_queue);
    ros::NodeHandle pnh("~");
    pnh.param("rail_speed", _speed, 0.2);
    pnh.param("rail_accel", _accel, 0.5);
    pnh.param("rail_lower", _lower, -0.50);
    pnh.param("rail_upper", _upper, 0.50);
    pnh.param("rail_home_speed", _homeSpeed, 0.05);
    // - switch at x = -0.615 m, its dog at carriage x - 0.112 m -> trips at q = -0.503 m.
    pnh.param("rail_switch_pos", _switchPos, -0.503);
    pnh.param("rail_home_backoff", _backoff, 0.005);
    _speed = std::abs(_speed); _accel = std::max(std::abs(_accel), 1e-3);
    _pub = _nh.advertise<std_msgs::Float64>("/z1_gazebo/rail_controller/command", 1);
    // Start from the carriage's current position so the profile never makes it jump, and keep
    // listening: homing watches the measured position for the switch.
    // joint_states only arrives once Gazebo is running (not paused).
    _sub = _nh.subscribe("/z1_gazebo/joint_states", 1, &RailTeleop::_jointStateCallback, this);
    _last = std::chrono::steady_clock::now();
}

void RailTeleop::_jointStateCallback(const sensor_msgs::JointState::ConstPtr& msg){
    auto it = std::find(msg->name.begin(), msg->name.end(), "rail_joint");
    size_t i = it - msg->name.begin();
    bool found = it != msg->name.end() && i < msg->position.size();
    if(found) _measured = msg->position[i];
    if(_mode != Mode::WAITING) return;
    if(found){
        _target = std::min(std::max(_measured, _lower), _upper);
        _mode = Mode::ON;
        std::cout << "[rail] keyboard jog on: hold x = +x, z = -x (" << _speed << " m/s, "
                  << _accel << " m/s^2, " << _lower << " .. " << _upper << " m), carriage at "
                  << _measured << " m; calibration (=) homes to the - limit switch" << std::endl;
        if(_target != _measured) _publish();   // started outside the soft limits
    }else{
        _mode = Mode::OFF;   // plain z1.launch: no rail in this model
        std::cout << "[rail] no rail_joint in /z1_gazebo/joint_states, rail jog off" << std::endl;
        _sub.shutdown();
    }
}

void RailTeleop::_publish(){
    std_msgs::Float64 msg;
    msg.data = _target;
    _pub.publish(msg);
}

void RailTeleop::_step(double vWant, double lo, double hi, double dt){
    // Fastest speed from which the profile can still stop at the bound ahead: v^2 = 2 a d.
    double vMaxUp = std::sqrt(2.0 * _accel * std::max(hi - _target, 0.0));
    double vMaxDn = std::sqrt(2.0 * _accel * std::max(_target - lo, 0.0));
    vWant = std::min(std::max(vWant, -vMaxDn), vMaxUp);
    double dv = _accel * dt;
    _vel += std::min(std::max(vWant - _vel, -dv), dv);
    _target = std::min(std::max(_target + _vel * dt, lo), hi);
    if(_target == lo || _target == hi) _vel = 0.0;
}

void RailTeleop::update(double direction){
    auto now = std::chrono::steady_clock::now();
    double dt = std::min(std::chrono::duration<double>(now - _last).count(), 0.05);
    _last = now;
    if(_mode != Mode::OFF) _queue.callAvailable();
    if(_mode == Mode::OFF) _homeRequested = false;
    if(_mode != Mode::ON) return;   // a home request made while WAITING is kept

    if(_homeRequested.exchange(false)){
        _home = Home::SEEK;
        std::cout << "[rail] calibration: seeking the - limit switch at " << _homeSpeed << " m/s" << std::endl;
    }
    if(direction != 0.0 && _home != Home::IDLE){
        _home = Home::IDLE;
        std::cout << "[rail] calibration cancelled by jog" << std::endl;
    }

    double before = _target, vBefore = _vel;
    if(_home == Home::SEEK){
        // May run past the soft limit to reach the switch, but not into the hard stop.
        double lo = _switchPos - 0.010;
        if(_measured <= _switchPos){
            _vel = 0.0; _target = _measured;   // switch tripped: the driver stops the pulses
            _homeGoal = _measured + _backoff;
            _home = Home::BACKOFF;
            std::cout << "[rail] - limit switch at " << _measured << " m, backing off "
                      << _backoff * 1000.0 << " mm" << std::endl;
        }else if(_target <= lo && std::abs(_measured - _target) < 1e-3){
            _home = Home::IDLE;
            std::cout << "[rail] calibration failed: no switch before " << lo << " m" << std::endl;
        }else{
            _step(-_homeSpeed, lo, _upper, dt);
        }
    }else if(_home == Home::BACKOFF){
        _step(_homeSpeed, _target, _homeGoal, dt);
        if(_target >= _homeGoal){
            _home = Home::IDLE;
            std::cout << "[rail] homed at " << _target << " m" << std::endl;
        }
    }else{
        _step(direction * _speed, std::min(_lower, _target), std::max(_upper, _target), dt);
        if(direction != 0.0) _moving = true;
        else if(_moving && _vel == 0.0){
            _moving = false;
            std::cout << "[rail] target " << _target << " m" << std::endl;
        }
    }
    if(_target != before || _vel != vBefore) _publish();
}
