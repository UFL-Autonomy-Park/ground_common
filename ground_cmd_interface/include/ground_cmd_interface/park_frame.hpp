// SPDX-License-Identifier: MPL-2.0
#ifndef GROUND_CMD_INTERFACE_PARK_FRAME_HPP
#define GROUND_CMD_INTERFACE_PARK_FRAME_HPP

namespace ground_cmd_interface {

//Between robot_localization's map frame (true east, north from the park
//origin: navsat_transform with the park origin as its datum, yaw 0) and the
//Autonomy Park frame, +x rotation_deg clockwise from east: the same as
//aero_common's ParkFrame::enu_to_park. No ROS here, so it is unit tested on
//its own (test/test_park_frame.cpp)
class ParkFrame {
public:
    explicit ParkFrame(double rotation_deg);

    //A horizontal vector (a position from the origin, or a velocity)
    void enu_to_park(double east, double north, double &x, double &y) const;
    void park_to_enu(double x, double y, double &east, double &north) const;

    //A heading, counterclockwise from east, to counterclockwise from park
    //+x, wrapped to [-pi, pi)
    double enu_yaw_to_park(double enu_yaw_rad) const;

    //A velocity in the robot's body frame (x forward, y left) to the park frame
    static void body_to_park(double park_yaw_rad, double forward, double left, double &x, double &y);

    double rotation_rad() const { return rotation_rad_; }

private:
    double rotation_rad_;
};

//An angle wrapped to [-pi, pi)
double wrap_angle_rad(double angle_rad);

}  // namespace ground_cmd_interface

#endif
