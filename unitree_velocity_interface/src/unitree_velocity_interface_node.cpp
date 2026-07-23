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

#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/bool.hpp"
#include "unitree_msgs/msg/high_state.hpp"
#include "nav_msgs/msg/odometry.hpp"

using std::placeholders::_1;


// using Twist = geometry_msgs::msg::Twist;
using namespace UNITREE_LEGGED_SDK;
bool estop;


class UnitreeVelocityInterface : public rclcpp::Node
{
  public:

    UnitreeVelocityInterface()
    : Node("unitree_velocity_interface"), count_(0)
    {
      sdk_publisher_ = this->create_publisher<unitree_msgs::msg::HighCmd>("high_cmd", 10);
      odom_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>("platform/odometry", 10);

      twist_subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, std::bind(&UnitreeVelocityInterface::twist_callback, this, std::placeholders::_1));

      high_subscription_ = this->create_subscription<unitree_msgs::msg::HighState>(
      "high_state", 10, std::bind(&UnitreeVelocityInterface::state_callback, this, std::placeholders::_1));

      estop_subscription_ = this->create_subscription<std_msgs::msg::Bool>(
      "/estop", 10, std::bind(&UnitreeVelocityInterface::estop_callback, this, std::placeholders::_1));

      this->declare_parameter<std::string>("base_link_id", "base_link");
      this->get_parameter("base_link_id", base_link_id_);

      this->declare_parameter<std::string>("odom_frame_id", "odom");
      this->get_parameter("odom_frame_id", odom_link_id_);


      estop = false;
    }

  private:
  void twist_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    unitree_msgs::msg::HighCmd high_cmd_ros;

    const float vel_x = msg->linear.x;
    const float vel_y = msg->linear.y;
    const float ang_x = msg->angular.x;
    const float ang_y = msg->angular.y;
    const float ang_z = msg->angular.z;

    high_cmd_ros.head[0] = 0xFE;
  	high_cmd_ros.head[1] = 0xEF;
		high_cmd_ros.level_flag = 0;
  	high_cmd_ros.mode = 2;
    high_cmd_ros.gait_type = 1;
    high_cmd_ros.speed_level = 0;
    high_cmd_ros.foot_raise_height = 0;
    high_cmd_ros.body_height = 0;

    if (estop){
      high_cmd_ros.euler[0] = 0;
      high_cmd_ros.euler[1] = 0;
      high_cmd_ros.euler[2] = 0;
      high_cmd_ros.velocity[0] = 0;
      high_cmd_ros.velocity[1] = 0;
      high_cmd_ros.yaw_speed = 0;
      high_cmd_ros.reserve = 0;

      sdk_publisher_->publish(high_cmd_ros);
    }
    else{
      high_cmd_ros.euler[0] = ang_x;
      high_cmd_ros.euler[1] = ang_y;
      high_cmd_ros.euler[2] = 0;
      high_cmd_ros.velocity[0] = vel_x;
      high_cmd_ros.velocity[1] = vel_y;
      high_cmd_ros.yaw_speed = ang_z;
      high_cmd_ros.reserve = 0;

      sdk_publisher_->publish(high_cmd_ros);
    }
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

  void estop_callback(const std_msgs::msg::Bool::SharedPtr msg)
  {
    estop = msg->data;
  }

  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Publisher<unitree_msgs::msg::HighCmd>::SharedPtr sdk_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_subscription_;
  rclcpp::Subscription<unitree_msgs::msg::HighState>::SharedPtr high_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_subscription_;

  std::string odom_link_id_;
  std::string base_link_id_;

  size_t count_;

};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<UnitreeVelocityInterface>());
  rclcpp::shutdown();
  return 0;
}
