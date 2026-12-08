#pragma once

#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include "motion_shaper.hpp"

class SimMotionInterpreter {
  using Steady = std::chrono::steady_clock;
public:
  explicit SimMotionInterpreter(rclcpp::Node & node) : node_(node) {
    MotionLimits limits;
    limits.kp = node_.declare_parameter("heading_kp", 1.0);
    node_.declare_parameter("heading_ki", 0.0);
    limits.kd = node_.declare_parameter("heading_kd", 0.1);
    limits.max_speed = node_.declare_parameter("max_lin_vel", 0.5);
    limits.acceleration = node_.declare_parameter("max_lin_accel", 0.08);
    limits.max_yaw_rate = node_.declare_parameter("max_yaw_rate", 0.6);
    limits.yaw_acceleration = node_.declare_parameter("max_yaw_accel", 0.8);
    limits.heading_rate = node_.declare_parameter("max_heading_rate", 1.0);
    limits.filter_time = node_.declare_parameter("command_filter_time", 0.15);
    limits.heading_epsilon = node_.declare_parameter("heading_epsilon", 0.002);
    origin_rotation_ = node_.declare_parameter("origin_rotation", -0.6021965548550632);
    command_timeout_ = node_.declare_parameter("command_timeout", 0.25);
    odom_timeout_ = node_.declare_parameter("odom_timeout", 0.5);
    const auto rate = node_.declare_parameter<int64_t>("control_loop_frequency", 100);
    for (double value : {limits.max_speed,limits.acceleration,limits.max_yaw_rate,
         limits.yaw_acceleration,limits.heading_rate,limits.filter_time,
         limits.heading_epsilon,command_timeout_,odom_timeout_})
      if (!std::isfinite(value) || value <= 0.0) throw std::invalid_argument("Motion limits and timeouts must be positive and finite");
    if (rate <= 0 || !std::isfinite(origin_rotation_) || !std::isfinite(limits.kp) ||
        !std::isfinite(limits.kd) || limits.kp < 0 || limits.kd < 0)
      throw std::invalid_argument("Invalid heading gains, rotation or control frequency");
    shaper_ = MotionShaper(limits);
    cmd_pub_ = node_.create_publisher<geometry_msgs::msg::Twist>("nonholo_cmd_vel",10);
    const auto qos = rclcpp::QoS(1);
    cmd_sub_ = node_.create_subscription<geometry_msgs::msg::Twist>("holo_cmd_vel",qos,
      [this](geometry_msgs::msg::Twist::SharedPtr msg) {
        have_command_ = std::isfinite(msg->linear.x) && std::isfinite(msg->linear.y);
        command_time_ = Steady::now();
        vx_ = msg->linear.x; vy_ = msg->linear.y;
        if (!have_command_ || std::hypot(vx_,vy_) < 1e-6) stop();
      });
    odom_sub_ = node_.create_subscription<nav_msgs::msg::Odometry>("odom",qos,
      [this](nav_msgs::msg::Odometry::SharedPtr msg) {
        const auto &q = msg->pose.pose.orientation;
        tf2::Quaternion quaternion(q.x,q.y,q.z,q.w);
        have_odom_ = std::isfinite(quaternion.length2()) && quaternion.length2() > 1e-12 &&
                     std::isfinite(msg->twist.twist.angular.z);
        if (!have_odom_) { stop(); return; }
        quaternion.normalize();
        double roll,pitch;
        tf2::Matrix3x3(quaternion).getRPY(roll,pitch,yaw_);
        yaw_ = MotionShaper::wrap(yaw_-origin_rotation_);
        yaw_velocity_ = msg->twist.twist.angular.z;
        odom_time_ = Steady::now();
      });
    last_time_ = node_.get_clock()->now().seconds();
    last_progress_ = last_tick_ = Steady::now();
    timer_ = node_.create_wall_timer(std::chrono::duration<double>(1.0/rate),[this](){ tick(); });
  }
private:
  void stop() { shaper_.reset(); cmd_pub_->publish(geometry_msgs::msg::Twist()); }
  void tick() {
    const auto wall = Steady::now();
    const double time = node_.get_clock()->now().seconds();
    const double dt = time-last_time_;
    if (dt > 0.0) last_progress_ = wall;
    const bool stale = !have_command_ || !have_odom_ ||
      std::chrono::duration<double>(wall-command_time_).count() > command_timeout_ ||
      std::chrono::duration<double>(wall-odom_time_).count() > odom_timeout_ ||
      std::chrono::duration<double>(wall-last_progress_).count() > 0.25 ||
      std::chrono::duration<double>(wall-last_tick_).count() > 0.25;
    last_time_ = time; last_tick_ = wall;
    if (stale || dt < 0.0 || dt > 0.1 || std::hypot(vx_,vy_) < 1e-6) { stop(); return; }
    if (dt == 0.0) return;
    const auto shaped = shaper_.step(vx_,vy_,yaw_,yaw_velocity_,dt);
    geometry_msgs::msg::Twist message;
    message.linear.x = shaped.speed;
    message.angular.z = shaped.yaw_rate;
    cmd_pub_->publish(message);
  }
  rclcpp::Node & node_;
  MotionShaper shaper_;
  double origin_rotation_, command_timeout_, odom_timeout_;
  double vx_=0,vy_=0,yaw_=0,yaw_velocity_=0,last_time_=0;
  bool have_command_=false,have_odom_=false;
  Steady::time_point command_time_{},odom_time_{},last_tick_{},last_progress_{};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

