// SPDX-License-Identifier: MPL-2.0
//The robot's position, heading and velocity in the Autonomy Park frame, from
//robot_localization's odometry/global (east, north at the park origin; the
//twist in the robot's body frame):
//  autonomy_park/pose   PoseStamped, z 0, yaw only (0 along park +x, counterclockwise positive)
//  autonomy_park/twist  TwistStamped, linear x and y in the park frame, z 0; angular z the yaw rate
//  TF autonomy_park -> <namespace>/map (static: the park rotation)
//Both topics keep odometry/global's stamp.
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/static_transform_broadcaster.h"

#include "ground_cmd_interface/park_frame.hpp"

namespace ground_cmd_interface {

class GroundCmdInterface : public rclcpp::Node {
public:
    GroundCmdInterface() : Node("ground_cmd_interface") {
        //No defaults: ground_bringup/param/park_frame.yaml must be loaded.
        //The origin is navsat_transform's datum (localization.launch.py);
        //declared here only so it is logged next to the rotation
        const double origin_lat_deg = declare_parameter<double>("origin_lat_deg");
        const double origin_lon_deg = declare_parameter<double>("origin_lon_deg");
        const double origin_rotation_deg = declare_parameter<double>("origin_rotation_deg");
        if (!std::isfinite(origin_rotation_deg)) {
            throw std::invalid_argument("origin_rotation_deg must be finite");
        }
        park_frame_ = std::make_unique<const ParkFrame>(origin_rotation_deg);

        std::string ns = get_namespace();
        while (!ns.empty() && ns.front() == '/') {
            ns.erase(0, 1);
        }
        if (ns.empty()) {
            throw std::invalid_argument("ground_cmd_interface must run in the robot's namespace");
        }
        map_frame_id_ = ns + "/map";

        pose_publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>("autonomy_park/pose", 1);
        twist_publisher_ = create_publisher<geometry_msgs::msg::TwistStamped>("autonomy_park/twist", 1);
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "odometry/global", rclcpp::SensorDataQoS(),
            std::bind(&GroundCmdInterface::odom_callback, this, std::placeholders::_1));

        static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
        geometry_msgs::msg::TransformStamped tf;
        tf.header.stamp = now();
        tf.header.frame_id = "autonomy_park";
        tf.child_frame_id = map_frame_id_;
        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, park_frame_->rotation_rad());
        tf.transform.rotation.x = q.x();
        tf.transform.rotation.y = q.y();
        tf.transform.rotation.z = q.z();
        tf.transform.rotation.w = q.w();
        static_broadcaster_->sendTransform(tf);

        RCLCPP_INFO(get_logger(), "Park origin %.7f, %.7f, rotation %.5f deg clockwise from east; %s rotated into autonomy_park",
                    origin_lat_deg, origin_lon_deg, origin_rotation_deg, map_frame_id_.c_str());
    }

private:
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        if (msg->header.frame_id != map_frame_id_) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                                  "odometry/global is in %s, expected %s: not converted",
                                  msg->header.frame_id.c_str(), map_frame_id_.c_str());
            return;
        }
        const auto &p = msg->pose.pose.position;
        const auto &o = msg->pose.pose.orientation;
        const auto &v = msg->twist.twist.linear;
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(o.x) || !std::isfinite(o.y) ||
            !std::isfinite(o.z) || !std::isfinite(o.w) || !std::isfinite(v.x) || !std::isfinite(v.y) ||
            !std::isfinite(msg->twist.twist.angular.z)) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "odometry/global has a non-finite value: not converted");
            return;
        }

        double roll, pitch, enu_yaw;
        tf2::Matrix3x3(tf2::Quaternion(o.x, o.y, o.z, o.w)).getRPY(roll, pitch, enu_yaw);
        const double park_yaw = park_frame_->enu_yaw_to_park(enu_yaw);

        geometry_msgs::msg::PoseStamped pose;
        pose.header.stamp = msg->header.stamp;
        pose.header.frame_id = "autonomy_park";
        park_frame_->enu_to_park(p.x, p.y, pose.pose.position.x, pose.pose.position.y);
        pose.pose.position.z = 0.0;
        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, park_yaw);
        pose.pose.orientation.x = q.x();
        pose.pose.orientation.y = q.y();
        pose.pose.orientation.z = q.z();
        pose.pose.orientation.w = q.w();

        geometry_msgs::msg::TwistStamped twist;
        twist.header.stamp = msg->header.stamp;
        twist.header.frame_id = "autonomy_park";
        ParkFrame::body_to_park(park_yaw, v.x, v.y, twist.twist.linear.x, twist.twist.linear.y);
        twist.twist.linear.z = 0.0;
        twist.twist.angular.z = msg->twist.twist.angular.z;

        pose_publisher_->publish(pose);
        twist_publisher_->publish(twist);
    }

    std::unique_ptr<const ParkFrame> park_frame_;
    std::string map_frame_id_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_publisher_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
};

}  // namespace ground_cmd_interface

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ground_cmd_interface::GroundCmdInterface>());
    rclcpp::shutdown();
    return 0;
}
