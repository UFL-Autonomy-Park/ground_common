#include "rclcpp/rclcpp.hpp"
#include "unitree_msgs/msg/high_cmd.hpp"
#include "unitree_msgs/msg/high_state.hpp"
#include "unitree_legged_sdk/unitree_legged_sdk.h"
#include "unitree_msgs/msg/low_cmd.hpp"
#include "unitree_msgs/msg/low_state.hpp"
#include "convert.h"
#include <termios.h>
#include <unistd.h>
#include <memory>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/empty.hpp"
#include "nav_msgs/msg/odometry.hpp"

using std::placeholders::_1;


// using Twist = geometry_msgs::msg::Twist;
using namespace UNITREE_LEGGED_SDK;

class UnitreeVelocityInterface : public rclcpp::Node
{
  public:

    UnitreeVelocityInterface()
    : Node("unitree_velocity_interface")
    {
      sdk_publisher_ = this->create_publisher<unitree_msgs::msg::HighCmd>("high_cmd", 10);
      odom_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>("platform/odometry", 10);

      twist_subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, std::bind(&UnitreeVelocityInterface::twist_callback, this, std::placeholders::_1));

      high_subscription_ = this->create_subscription<unitree_msgs::msg::HighState>(
      "high_state", 10, std::bind(&UnitreeVelocityInterface::state_callback, this, std::placeholders::_1));

      // The dead man's switch (ground_sign_of_life): the lab PC publishes
      // /sign_of_life at 5 Hz, and the robot moves only while it arrives
      sign_of_life_subscription_ = this->create_subscription<std_msgs::msg::Empty>(
      "/sign_of_life", rclcpp::SensorDataQoS(), std::bind(&UnitreeVelocityInterface::sign_of_life_callback, this, std::placeholders::_1));

      this->declare_parameter<std::string>("base_link_id", "base_link");
      this->get_parameter("base_link_id", base_link_id_);

      this->declare_parameter<std::string>("odom_frame_id", "odom");
      this->get_parameter("odom_frame_id", odom_link_id_);

      command_pub_frequency_ = this->declare_parameter<std::int64_t>("command_pub_frequency", 100);
      command_timeout_ = this->declare_parameter<double>("command_timeout", 0.25);
      sign_of_life_timeout_s_ = this->declare_parameter<double>("sign_of_life_timeout_s", 0.6);

      if (!(sign_of_life_timeout_s_ > 0.0))
      {
        throw std::invalid_argument(
          "sign_of_life_timeout_s must be greater than zero."
        );
      }

      if (command_pub_frequency_ <= 0.0)
      {
        throw std::invalid_argument(
          "command_pub_frequency must be greater than zero."
        );
      }
      
      double period = 1.0/static_cast<double>(command_pub_frequency_);
      auto rate = std::chrono::duration<double>(period);

      timer_ = this->create_wall_timer(rate, std::bind(&UnitreeVelocityInterface::command_pub_timer, this));

      latest_high_cmd_ = make_zero_command();
    }

  private:
  void command_pub_timer()
    {
      if (!sign_of_life_alive() || !command_received_) {
        command_received_ = false;
        publish_zeros();
        return;
      }

      const auto now = std::chrono::steady_clock::now();

      const double command_age = std::chrono::duration<double>(now - last_command_time_).count();

      if (command_age > command_timeout_) {
        command_received_ = false;
        publish_zeros();
        return;
      }

      sdk_publisher_->publish(latest_high_cmd_);

    }
  void twist_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {

    if (!sign_of_life_alive()) {
      return;
    }

    auto high_cmd_ros = make_zero_command();

    high_cmd_ros.euler[0] = static_cast<float>(msg->angular.x);
    high_cmd_ros.euler[1] = static_cast<float>(msg->angular.y);
    high_cmd_ros.velocity[0] = static_cast<float>(msg->linear.x);
    high_cmd_ros.velocity[1] = static_cast<float>(msg->linear.y);
    high_cmd_ros.yaw_speed = static_cast<float>(msg->angular.z);

    latest_high_cmd_ = high_cmd_ros;
    last_command_time_ = std::chrono::steady_clock::now();
    command_received_ = true;
  }

  void state_callback(const unitree_msgs::msg::HighState::SharedPtr msg)
  {

    auto odom_msg = nav_msgs::msg::Odometry();
    odom_msg.header.stamp = this->get_clock()->now();
    odom_msg.header.frame_id = odom_link_id_; //"odom";
    odom_msg.child_frame_id = base_link_id_;//"base_link";

    //Position from leg odometry
    odom_msg.pose.pose.position.x = msg->position[0];
    odom_msg.pose.pose.position.y = msg->position[1];
    odom_msg.pose.pose.position.z = msg->position[2];
    //Linear velocity
    odom_msg.twist.twist.linear.x = msg->velocity[0];
    odom_msg.twist.twist.linear.y = msg->velocity[1];
    odom_msg.twist.twist.linear.z = msg->velocity[2];
    //Angular velocity
    odom_msg.twist.twist.angular.z = msg->yaw_speed;
    //Orientation
    odom_msg.pose.pose.orientation.x = 0.0;
    odom_msg.pose.pose.orientation.y = 0.0;
    odom_msg.pose.pose.orientation.z = 0.0;
    odom_msg.pose.pose.orientation.w = 1.0;

    //Add appropriate covariance - this is important for fusion
    //Lower values = higher confidence
    odom_msg.pose.covariance = {0.1, 0, 0, 0, 0, 0,
                           0, 0.1, 0, 0, 0, 0,
                           0, 0, 0.1, 0, 0, 0,
                           0, 0, 0, 0.1, 0, 0,
                           0, 0, 0, 0, 0.1, 0,
                           0, 0, 0, 0, 0, 0.1};

    odom_msg.twist.covariance = {0.1, 0, 0, 0, 0, 0,
                            0, 0.1, 0, 0, 0, 0,
                            0, 0, 0.1, 0, 0, 0,
                            0, 0, 0, 0.1, 0, 0,
                            0, 0, 0, 0, 0.1, 0,
                            0, 0, 0, 0, 0, 0.1};

    odom_publisher_->publish(odom_msg);
  }

  void sign_of_life_callback(const std_msgs::msg::Empty::SharedPtr)
  {
    last_sign_of_life_time_ = std::chrono::steady_clock::now();
    sign_of_life_received_ = true;
  }

  bool sign_of_life_alive() const
  {
    if (!sign_of_life_received_) {
      return false;
    }
    const double age = std::chrono::duration<double>(std::chrono::steady_clock::now() - last_sign_of_life_time_).count();
    return age <= sign_of_life_timeout_s_;
  }

  unitree_msgs::msg::HighCmd make_zero_command() const
  {
    unitree_msgs::msg::HighCmd zero_command;

    // Unitree high-level command header.
    zero_command.head[0] = 0xFE;
    zero_command.head[1] = 0xEF;
    zero_command.level_flag = 0;

    // High-level walking mode.
    zero_command.mode = 2;
    zero_command.gait_type = 1;
    zero_command.speed_level = 0;
    zero_command.foot_raise_height = 0.0;
    zero_command.body_height = 0.0;

    zero_command.euler[0] = 0.0;
    zero_command.euler[1] = 0.0;
    zero_command.euler[2] = 0.0;

    zero_command.velocity[0] = 0.0;
    zero_command.velocity[1] = 0.0;
    zero_command.yaw_speed = 0.0;

    zero_command.reserve = 0;

    return zero_command;
  }

  void publish_zeros()
  {
    sdk_publisher_->publish(make_zero_command());
  }

  // Timers
  rclcpp::TimerBase::SharedPtr timer_;

  // Publishers
  rclcpp::Publisher<unitree_msgs::msg::HighCmd>::SharedPtr sdk_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;

  // Subscribers
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_subscription_;
  rclcpp::Subscription<unitree_msgs::msg::HighState>::SharedPtr high_subscription_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr sign_of_life_subscription_;

  // ROS parameters
  std::string odom_link_id_;
  std::string base_link_id_;
  std::int64_t command_pub_frequency_;
  double command_timeout_;
  double sign_of_life_timeout_s_;

  // Safety checks
  bool sign_of_life_received_{false};
  std::chrono::steady_clock::time_point last_sign_of_life_time_;
  bool command_received_{false}; 

  // Variable storage
  unitree_msgs::msg::HighCmd latest_high_cmd_;
  std::chrono::steady_clock::time_point last_command_time_;

};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<UnitreeVelocityInterface>());
  rclcpp::shutdown();
  return 0;
}
