#include "rclcpp/rclcpp.hpp"
#include "ros2_unitree_legged_msgs/msg/high_cmd.hpp"
#include "ros2_unitree_legged_msgs/msg/high_state.hpp"
#include "unitree_legged_sdk/unitree_legged_sdk.h"
#include "ros2_unitree_legged_msgs/msg/low_cmd.hpp"
#include "ros2_unitree_legged_msgs/msg/low_state.hpp"
#include "convert.h"
// #include "geometry_msgs/msg/twist.hpp"
#include <termios.h>
#include <unistd.h>

// using Twist = geometry_msgs::msg::Twist;
using namespace UNITREE_LEGGED_SDK;

int getch()
{
        char buf = 0;
        struct termios old = {0};
        if (tcgetattr(0, &old) < 0)
                perror("tcsetattr()");
        old.c_lflag &= ~ICANON;
        old.c_lflag &= ~ECHO;
        old.c_cc[VMIN] = 1;
        old.c_cc[VTIME] = 0;
        if (tcsetattr(0, TCSANOW, &old) < 0)
                perror("tcsetattr ICANON");
        if (read(0, &buf, 1) < 0)
                perror ("read()");
        old.c_lflag |= ICANON;
        old.c_lflag |= ECHO;
        if (tcsetattr(0, TCSADRAIN, &old) < 0)
                perror ("tcsetattr ~ICANON");
        return (buf);
}

int main(int argc, char **argv)
{
	// std::cout << "WARNING: Control level is set to HIGH-level." << std::endl
        //       << "Make sure the robot is standing on the ground." << std::endl
        //       << "Press Enter to continue..." << std::endl;
    	// std::cin.ignore();
        rclcpp::init(argc, argv);
        auto node = rclcpp::Node::make_shared("keyboard_input_node");
        // rclcpp::Publisher<Twist>::SharedPtr pub;
        rclcpp::Rate loop_rate(100);
        ros2_unitree_legged_msgs::msg::HighCmd high_cmd_ros;

        // pub = node->create_publisher<Twist>("cmd_vel", 1);
        auto pub = node->create_publisher<ros2_unitree_legged_msgs::msg::HighCmd>("high_cmd", 1);
        // Twist is not working as far as I know with Ros2
	// Twist twist;

	long count = 0;

	while (rclcpp::ok())
	{
		// twist.linear.x = 0.0;
		// twist.linear.y = 0.0;
		// twist.linear.z = 0.0;
		// twist.angular.x = 0.0;
		// twist.angular.y = 0.0;
		// twist.angular.z = 0.0;
		high_cmd_ros.head[0] = 0xFE;
        	high_cmd_ros.head[1] = 0xEF;
		high_cmd_ros.level_flag = 0;
        	high_cmd_ros.mode = 0;
	        high_cmd_ros.gait_type = 0;
	        high_cmd_ros.speed_level = 0;
	        high_cmd_ros.foot_raise_height = 0;
	        high_cmd_ros.body_height = 0;
	        high_cmd_ros.euler[0] = 0;
	        high_cmd_ros.euler[1] = 0;
	        high_cmd_ros.euler[2] = 0;
	        high_cmd_ros.velocity[0] = 0.0f;
	        high_cmd_ros.velocity[1] = 0.0f;
	        high_cmd_ros.yaw_speed = 0.0f;
	        high_cmd_ros.reserve = 0;

		int ch = 0;

		ch = getch();

		printf("%ld\n", count++);
		printf("ch = %d\n\n", ch);

		switch (ch)
		{
		case 'q':
			printf("already quit!\n");
			return 0;

		case 'w':
			// twist.linear.x = 0.5;
			high_cmd_ros.mode = 2;
            		high_cmd_ros.gait_type = 1;
			high_cmd_ros.velocity[0] = 0.5f;
			printf("move forward!\n");
			break;

		case 's':
			// twist.linear.x = -0.5;
			high_cmd_ros.mode = 2;
            		high_cmd_ros.gait_type = 1;
			high_cmd_ros.velocity[0] = -0.5f;
			printf("move backward!\n");
			break;

		case 'a':
			// twist.linear.y = 0.5;
			high_cmd_ros.mode = 2;
            		high_cmd_ros.gait_type = 1;
			high_cmd_ros.velocity[1] = 0.5f;
			printf("move left!\n");
			break;

		case 'd':
			// twist.linear.y = -0.5;
			high_cmd_ros.mode = 2;
            		high_cmd_ros.gait_type = 1;
			high_cmd_ros.velocity[1] = -0.5f;
			printf("move right!\n");
			break;

		case 'j':
			// twist.angular.z = 1.0;
			// high_cmd_ros.mode = 1;
			// high_cmd_ros.euler[0] = 0.2;
			high_cmd_ros.mode = 2;
            		high_cmd_ros.gait_type = 1;
			high_cmd_ros.velocity[1] = 0.1f;
			high_cmd_ros.yaw_speed = 1;
			printf("turn left!\n");
			break;

		case 'l':
			// twist.angular.z = -1.0;
			high_cmd_ros.mode = 2;
            		high_cmd_ros.gait_type = 1;
			high_cmd_ros.velocity[1] = 0.1f;
			high_cmd_ros.yaw_speed = -1;
			// high_cmd_ros.mode = 1;
			// high_cmd_ros.euler[0] = -0.2;
			printf("turn right!\n");
			break;

		default:
			printf("Stop!\n");
			break;
		}

		// pub->publish(twist);
		pub->publish(high_cmd_ros);

		rclcpp::spin_some(node);
		loop_rate.sleep();
	}

	return 0;
}
