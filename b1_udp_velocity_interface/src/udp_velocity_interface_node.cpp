#include "rclcpp/rclcpp.hpp"
#include "ros2_unitree_legged_msgs/msg/high_cmd.hpp"
#include "ros2_unitree_legged_msgs/msg/high_state.hpp"
#include "unitree_legged_sdk/unitree_legged_sdk.h"
#include "ros2_unitree_legged_msgs/msg/low_cmd.hpp"
#include "ros2_unitree_legged_msgs/msg/low_state.hpp"
#include "convert.h"
#include <termios.h>
#include <unistd.h>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/bool.hpp"

using std::placeholders::_1;


// using Twist = geometry_msgs::msg::Twist;
using namespace UNITREE_LEGGED_SDK;
bool estop;


class UdpVelocityInterface : public rclcpp::Node
{
  public:

    UdpVelocityInterface()
    : Node("udp_velocity_interface"), count_(0)
    {
      sdk_publisher_ = this->create_publisher<ros2_unitree_legged_msgs::msg::HighCmd>("high_cmd", 10);

      twist_subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, std::bind(&UdpVelocityInterface::twist_callback, this, std::placeholders::_1));

      estop_subscription_ = this->create_subscription<std_msgs::msg::Bool>(
      "/estop", 10, std::bind(&UdpVelocityInterface::estop_callback, this, std::placeholders::_1));

      estop = false;
    }

  private:
  void twist_callback(const geometry_msgs::msg::Twist::SharedPtr msg) const
  {
    ros2_unitree_legged_msgs::msg::HighCmd high_cmd_ros;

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

  void estop_callback(const std_msgs::msg::Bool::SharedPtr msg) const
  {
    estop = msg->data;
  }

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<ros2_unitree_legged_msgs::msg::HighCmd>::SharedPtr sdk_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_subscription_;
  size_t count_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<UdpVelocityInterface>());
  rclcpp::shutdown();
  return 0;
}


// 	// std::cout << "WARNING: Control level is set to HIGH-level." << std::endl
//         //       << "Make sure the robot is standing on the ground." << std::endl
//         //       << "Press Enter to continue..." << std::endl;
//     	// std::cin.ignore();
//         rclcpp::init(argc, argv);
//         auto node = rclcpp::Node::make_shared("keyboard_input_node");
//         // rclcpp::Publisher<Twist>::SharedPtr pub;
//         rclcpp::Rate loop_rate(100);
//         ros2_unitree_legged_msgs::msg::HighCmd high_cmd_ros;
//
//         // pub = node->create_publisher<Twist>("cmd_vel", 1);
//         auto pub = node->create_publisher<ros2_unitree_legged_msgs::msg::HighCmd>("high_cmd", 1);
//         // Twist is not working as far as I know with Ros2
// 	// Twist twist;
//
// 	long count = 0;
//
// 	while (rclcpp::ok())
// 	{
// 		// twist.linear.x = 0.0;
// 		// twist.linear.y = 0.0;
// 		// twist.linear.z = 0.0;
// 		// twist.angular.x = 0.0;
// 		// twist.angular.y = 0.0;
// 		// twist.angular.z = 0.0;
// 		high_cmd_ros.head[0] = 0xFE;
//         	high_cmd_ros.head[1] = 0xEF;
// 		high_cmd_ros.level_flag = 0;
//         	high_cmd_ros.mode = 0;
// 	        high_cmd_ros.gait_type = 0;
// 	        high_cmd_ros.speed_level = 0;
// 	        high_cmd_ros.foot_raise_height = 0;
// 	        high_cmd_ros.body_height = 0;
// 	        high_cmd_ros.euler[0] = 0;
// 	        high_cmd_ros.euler[1] = 0;
// 	        high_cmd_ros.euler[2] = 0;
// 	        high_cmd_ros.velocity[0] = 0.0f;
// 	        high_cmd_ros.velocity[1] = 0.0f;
// 	        high_cmd_ros.yaw_speed = 0.0f;
// 	        high_cmd_ros.reserve = 0;
//
// 		int ch = 0;
//
// 		ch = getch();
//
// 		printf("%ld\n", count++);
// 		printf("ch = %d\n\n", ch);
//
// 		switch (ch)
// 		{
// 		case 'q':
// 			printf("already quit!\n");
// 			return 0;
//
// 		case 'w':
// 			// twist.linear.x = 0.5;
// 			high_cmd_ros.mode = 2;
//             		high_cmd_ros.gait_type = 1;
// 			high_cmd_ros.velocity[0] = 0.5f;
// 			printf("move forward!\n");
// 			break;
//
// 		case 's':
// 			// twist.linear.x = -0.5;
// 			high_cmd_ros.mode = 2;
//             		high_cmd_ros.gait_type = 1;
// 			high_cmd_ros.velocity[0] = -0.5f;
// 			printf("move backward!\n");
// 			break;
//
// 		case 'a':
// 			// twist.linear.y = 0.5;
// 			high_cmd_ros.mode = 2;
//             		high_cmd_ros.gait_type = 1;
// 			high_cmd_ros.velocity[1] = 0.5f;
// 			printf("move left!\n");
// 			break;
//
// 		case 'd':
// 			// twist.linear.y = -0.5;
// 			high_cmd_ros.mode = 2;
//             		high_cmd_ros.gait_type = 1;
// 			high_cmd_ros.velocity[1] = -0.5f;
// 			printf("move right!\n");
// 			break;
//
// 		case 'j':
// 			// twist.angular.z = 1.0;
// 			// high_cmd_ros.mode = 1;
// 			// high_cmd_ros.euler[0] = 0.2;
// 			high_cmd_ros.mode = 2;
//             		high_cmd_ros.gait_type = 1;
// 			high_cmd_ros.velocity[1] = 0.1f;
// 			high_cmd_ros.yaw_speed = 1;
// 			printf("turn left!\n");
// 			break;
//
// 		case 'l':
// 			// twist.angular.z = -1.0;
// 			high_cmd_ros.mode = 2;
//             		high_cmd_ros.gait_type = 1;
// 			high_cmd_ros.velocity[1] = 0.1f;
// 			high_cmd_ros.yaw_speed = -1;
// 			// high_cmd_ros.mode = 1;
// 			// high_cmd_ros.euler[0] = -0.2;
// 			printf("turn right!\n");
// 			break;
//
// 		default:
// 			printf("Stop!\n");
// 			break;
// 		}
//
// 		// pub->publish(twist);
// 		pub->publish(high_cmd_ros);
//
// 		rclcpp::spin_some(node);
// 		loop_rate.sleep();
// 	}
//
// 	return 0;
// }
