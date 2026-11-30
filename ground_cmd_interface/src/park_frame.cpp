// SPDX-License-Identifier: MPL-2.0
#include "ground_cmd_interface/park_frame.hpp"

#include <cmath>

namespace ground_cmd_interface {

ParkFrame::ParkFrame(double rotation_deg) : rotation_rad_(rotation_deg * M_PI / 180.0) {}

void ParkFrame::enu_to_park(double east, double north, double &x, double &y) const {
    x = cos(rotation_rad_)*east - sin(rotation_rad_)*north;
    y = sin(rotation_rad_)*east + cos(rotation_rad_)*north;
}

void ParkFrame::park_to_enu(double x, double y, double &east, double &north) const {
    east = cos(rotation_rad_)*x + sin(rotation_rad_)*y;
    north = -sin(rotation_rad_)*x + cos(rotation_rad_)*y;
}

double ParkFrame::enu_yaw_to_park(double enu_yaw_rad) const {
    return wrap_angle_rad(enu_yaw_rad + rotation_rad_);
}

void ParkFrame::body_to_park(double park_yaw_rad, double forward, double left, double &x, double &y) {
    x = cos(park_yaw_rad)*forward - sin(park_yaw_rad)*left;
    y = sin(park_yaw_rad)*forward + cos(park_yaw_rad)*left;
}

double wrap_angle_rad(double angle_rad) {
    double wrapped = fmod(angle_rad + M_PI, 2.0 * M_PI);
    if (wrapped < 0.0) {
        wrapped += 2.0 * M_PI;
    }
    return wrapped - M_PI;
}

}  // namespace ground_cmd_interface
