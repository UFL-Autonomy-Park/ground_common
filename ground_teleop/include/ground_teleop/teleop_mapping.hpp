// SPDX-License-Identifier: MPL-2.0
#ifndef GROUND_TELEOP_TELEOP_MAPPING_HPP
#define GROUND_TELEOP_TELEOP_MAPPING_HPP

#include <string>
#include <vector>

namespace ground_teleop {

struct TeleopConfig {
    int x_axis;              //Right stick up/down: park x
    int y_axis;              //Right stick left/right: park y
    double x_axis_sign;      //1: stick up (joy positive) is +x; -1: up is -x
    double y_axis_sign;      //1: stick left (joy positive) is +y; -1: left is -y
    int deadman_button;      //L1: the robot moves only while it is held
    double velocity_max_mps; //Full stick deflection; the command's norm is capped here
};

struct TeleopCommand {
    bool deadman_held;  //False: x and y are 0
    double x_mps;
    double y_mps;
    std::string error;  //Non-empty: an axis or button index outside the message (deadman_held false)
};

//One joy message to a park-frame velocity. No ROS here, so it is unit
//tested on its own (test/test_teleop_mapping.cpp)
TeleopCommand map_joy(const std::vector<float> &axes, const std::vector<int> &buttons, const TeleopConfig &config);

}  // namespace ground_teleop

#endif
