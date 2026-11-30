// SPDX-License-Identifier: MPL-2.0
#include <cmath>

#include <gtest/gtest.h>

#include "ground_cmd_interface/park_frame.hpp"

using ground_cmd_interface::ParkFrame;
using ground_cmd_interface::wrap_angle_rad;

//ground_bringup/param/park_frame.yaml
static const double ROTATION_DEG = 33.83072;
static const ParkFrame PARK(ROTATION_DEG);
static const double TH = ROTATION_DEG * M_PI / 180.0;

//Park +x is 33.83 deg clockwise from east, so east is 33.83 deg
//counterclockwise from park +x
TEST(ParkFrame, EastIsCounterclockwiseOfParkX) {
    double x, y;
    PARK.enu_to_park(1.0, 0.0, x, y);
    EXPECT_NEAR(x, cos(TH), 1e-12);
    EXPECT_NEAR(y, sin(TH), 1e-12);
}

TEST(ParkFrame, ParkXPointsClockwiseOfEast) {
    double east, north;
    PARK.park_to_enu(1.0, 0.0, east, north);
    EXPECT_NEAR(east, cos(TH), 1e-12);
    EXPECT_NEAR(north, -sin(TH), 1e-12);
}

//The marked spot, park (-26, 0), and back
TEST(ParkFrame, RoundTrip) {
    double east, north, x, y;
    PARK.park_to_enu(-26.0, 0.0, east, north);
    EXPECT_NEAR(std::hypot(east, north), 26.0, 1e-12);
    PARK.enu_to_park(east, north, x, y);
    EXPECT_NEAR(x, -26.0, 1e-12);
    EXPECT_NEAR(y, 0.0, 1e-12);
}

//Facing park +x (33.83 deg clockwise from east, ENU yaw -33.83 deg) is park yaw 0
TEST(ParkFrame, YawZeroIsParkX) {
    EXPECT_NEAR(PARK.enu_yaw_to_park(-TH), 0.0, 1e-12);
    EXPECT_NEAR(PARK.enu_yaw_to_park(0.0), TH, 1e-12);
}

//A heading and the direction of a vector agree
TEST(ParkFrame, YawMatchesVectorDirection) {
    for (double enu_yaw = -3.0; enu_yaw < 3.0; enu_yaw += 0.25) {
        double x, y;
        PARK.enu_to_park(cos(enu_yaw), sin(enu_yaw), x, y);
        EXPECT_NEAR(wrap_angle_rad(atan2(y, x) - PARK.enu_yaw_to_park(enu_yaw)), 0.0, 1e-12);
    }
}

TEST(ParkFrame, BodyToPark) {
    double x, y;
    ParkFrame::body_to_park(M_PI / 2.0, 1.0, 0.0, x, y);
    EXPECT_NEAR(x, 0.0, 1e-12);
    EXPECT_NEAR(y, 1.0, 1e-12);
    ParkFrame::body_to_park(M_PI / 2.0, 0.0, 1.0, x, y);
    EXPECT_NEAR(x, -1.0, 1e-12);
    EXPECT_NEAR(y, 0.0, 1e-12);
}

TEST(WrapAngle, Range) {
    EXPECT_NEAR(wrap_angle_rad(3.0 * M_PI / 2.0), -M_PI / 2.0, 1e-12);
    EXPECT_NEAR(wrap_angle_rad(-3.0 * M_PI / 2.0), M_PI / 2.0, 1e-12);
    EXPECT_NEAR(wrap_angle_rad(M_PI), -M_PI, 1e-12);
    EXPECT_NEAR(wrap_angle_rad(0.1), 0.1, 1e-12);
}
