// SPDX-License-Identifier: MPL-2.0
//Joystick velocity commands for one ground robot, in the Autonomy Park frame
//(right stick up: -x, left: -y, looking down the park toward the sheds), on autonomy_park/setpoint_velocity/cmd_vel,
//only while the deadman button (L1) is held. On release, or if joy messages
//stop while it is held, zero velocity for stop_duration_s, then nothing, so
//another program (an experiment) can command the robot. holonomic_interpreter
//turns the command into the robot's own. Tested only on the Unitree Go1.
#include <chrono>
#include <cmath>
#include <memory>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"

#include "ground_teleop/teleop_mapping.hpp"

namespace ground_teleop {

class Teleop : public rclcpp::Node {
public:
    Teleop() : Node("teleop") {
        //No defaults: ground_bringup/param/dualsense.yaml must be loaded
        config_.x_axis = static_cast<int>(declare_parameter<int64_t>("x_axis"));
        config_.y_axis = static_cast<int>(declare_parameter<int64_t>("y_axis"));
        config_.x_axis_sign = declare_parameter<double>("x_axis_sign");
        config_.y_axis_sign = declare_parameter<double>("y_axis_sign");
        config_.deadman_button = static_cast<int>(declare_parameter<int64_t>("deadman_button"));
        config_.velocity_max_mps = declare_parameter<double>("velocity_max_mps");
        joy_timeout_s_ = declare_parameter<double>("joy_timeout_s");
        stop_duration_s_ = declare_parameter<double>("stop_duration_s");
        const double publish_rate_hz = declare_parameter<double>("publish_rate_hz");
        if (!(config_.velocity_max_mps > 0.0) || !(joy_timeout_s_ > 0.0) || !(stop_duration_s_ > 0.0) || !(publish_rate_hz > 0.0)) {
            throw std::invalid_argument("velocity_max_mps, joy_timeout_s, stop_duration_s and publish_rate_hz must be positive");
        }
        if (std::abs(config_.x_axis_sign) != 1.0 || std::abs(config_.y_axis_sign) != 1.0) {
            throw std::invalid_argument("x_axis_sign and y_axis_sign must be 1 or -1");
        }

        cmd_publisher_ = create_publisher<geometry_msgs::msg::TwistStamped>("autonomy_park/setpoint_velocity/cmd_vel", 10);
        joy_sub_ = create_subscription<sensor_msgs::msg::Joy>("/joy", 10, std::bind(&Teleop::joy_callback, this, std::placeholders::_1));
        timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / publish_rate_hz), std::bind(&Teleop::timer_callback, this));

        RCLCPP_INFO(get_logger(), "Hold L1 (button %d) to drive %s: right stick up is park %sx, left is park %sy, up to %.2f m/s",
                    config_.deadman_button, get_namespace(), config_.x_axis_sign > 0 ? "+" : "-",
                    config_.y_axis_sign > 0 ? "+" : "-", config_.velocity_max_mps);
    }

private:
    enum class State { IDLE, DRIVING, STOPPING };

    void joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg) {
        const TeleopCommand command = map_joy(msg->axes, msg->buttons, config_);
        if (!command.error.empty()) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "%s", command.error.c_str());
        }
        if (command.deadman_held) {
            state_ = State::DRIVING;
            last_joy_ = std::chrono::steady_clock::now();
            x_mps_ = command.x_mps;
            y_mps_ = command.y_mps;
            publish(x_mps_, y_mps_);
        } else if (state_ == State::DRIVING) {
            start_stopping("L1 released");
        }
    }

    void timer_callback() {
        const auto now = std::chrono::steady_clock::now();
        if (state_ == State::DRIVING && std::chrono::duration<double>(now - last_joy_).count() > joy_timeout_s_) {
            start_stopping("no joy message while L1 held");
        }
        if (state_ == State::STOPPING) {
            if (std::chrono::duration<double>(now - stop_start_).count() > stop_duration_s_) {
                state_ = State::IDLE;
                return;
            }
            publish(0.0, 0.0);
        }
    }

    void start_stopping(const char *why) {
        RCLCPP_INFO(get_logger(), "%s: stopping", why);
        state_ = State::STOPPING;
        stop_start_ = std::chrono::steady_clock::now();
        publish(0.0, 0.0);
    }

    void publish(double x_mps, double y_mps) {
        geometry_msgs::msg::TwistStamped cmd;
        cmd.header.stamp = now();
        cmd.header.frame_id = "autonomy_park";
        cmd.twist.linear.x = x_mps;
        cmd.twist.linear.y = y_mps;
        cmd_publisher_->publish(cmd);
    }

    TeleopConfig config_{};
    double joy_timeout_s_;
    double stop_duration_s_;
    State state_{State::IDLE};
    double x_mps_{0.0};
    double y_mps_{0.0};
    std::chrono::steady_clock::time_point last_joy_;
    std::chrono::steady_clock::time_point stop_start_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_publisher_;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace ground_teleop

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ground_teleop::Teleop>());
    rclcpp::shutdown();
    return 0;
}
