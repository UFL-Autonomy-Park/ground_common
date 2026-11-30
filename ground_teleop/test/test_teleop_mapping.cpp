// SPDX-License-Identifier: MPL-2.0
#include <cmath>

#include <gtest/gtest.h>

#include "ground_teleop/teleop_mapping.hpp"

using ground_teleop::map_joy;
using ground_teleop::TeleopConfig;

//ground_bringup/param/dualsense.yaml: right stick axes 4 (up +) and 3 (left +),
//up is -x and left is -y, L1 button 4
static const TeleopConfig CONFIG{4, 3, -1.0, -1.0, 4, 0.5};
static const TeleopConfig UNFLIPPED{4, 3, 1.0, 1.0, 4, 0.5};

static std::vector<float> sticks(float right_up, float right_left) {
    std::vector<float> axes(6, 0.0f);
    axes[4] = right_up;
    axes[3] = right_left;
    return axes;
}

static std::vector<int> buttons(bool l1) {
    std::vector<int> b(13, 0);
    b[4] = l1 ? 1 : 0;
    return b;
}

TEST(MapJoy, NothingWithoutL1) {
    const auto c = map_joy(sticks(1.0f, 0.0f), buttons(false), CONFIG);
    EXPECT_FALSE(c.deadman_held);
    EXPECT_EQ(c.x_mps, 0.0);
    EXPECT_EQ(c.y_mps, 0.0);
    EXPECT_TRUE(c.error.empty());
}

TEST(MapJoy, UpIsMinusParkX) {
    const auto c = map_joy(sticks(1.0f, 0.0f), buttons(true), CONFIG);
    EXPECT_TRUE(c.deadman_held);
    EXPECT_DOUBLE_EQ(c.x_mps, -0.5);
    EXPECT_DOUBLE_EQ(c.y_mps, 0.0);
}

TEST(MapJoy, LeftIsMinusParkY) {
    const auto c = map_joy(sticks(0.0f, 1.0f), buttons(true), CONFIG);
    EXPECT_DOUBLE_EQ(c.x_mps, 0.0);
    EXPECT_DOUBLE_EQ(c.y_mps, -0.5);
}

TEST(MapJoy, DownRightIsPositive) {
    const auto c = map_joy(sticks(-0.5f, -0.5f), buttons(true), CONFIG);
    EXPECT_DOUBLE_EQ(c.x_mps, 0.25);
    EXPECT_DOUBLE_EQ(c.y_mps, 0.25);
}

TEST(MapJoy, SignsOfOne) {
    const auto c = map_joy(sticks(1.0f, 1.0f), buttons(true), UNFLIPPED);
    EXPECT_GT(c.x_mps, 0.0);
    EXPECT_GT(c.y_mps, 0.0);
}

TEST(MapJoy, DiagonalCappedAtTheMaximum) {
    const auto c = map_joy(sticks(1.0f, 1.0f), buttons(true), CONFIG);
    EXPECT_NEAR(std::hypot(c.x_mps, c.y_mps), 0.5, 1e-12);
    EXPECT_NEAR(c.x_mps, c.y_mps, 1e-12);
}

TEST(MapJoy, CentredWithL1IsZero) {
    const auto c = map_joy(sticks(0.0f, 0.0f), buttons(true), CONFIG);
    EXPECT_TRUE(c.deadman_held);
    EXPECT_EQ(c.x_mps, 0.0);
    EXPECT_EQ(c.y_mps, 0.0);
}

TEST(MapJoy, OutOfRangeIsAnErrorAndNoMotion) {
    const auto c1 = map_joy(std::vector<float>(2, 1.0f), buttons(true), CONFIG);
    EXPECT_FALSE(c1.deadman_held);
    EXPECT_FALSE(c1.error.empty());
    const auto c2 = map_joy(sticks(1.0f, 0.0f), std::vector<int>(2, 1), CONFIG);
    EXPECT_FALSE(c2.deadman_held);
    EXPECT_FALSE(c2.error.empty());
}

TEST(MapJoy, NonFiniteIsAnErrorAndNoMotion) {
    const auto c = map_joy(sticks(NAN, 0.0f), buttons(true), CONFIG);
    EXPECT_FALSE(c.deadman_held);
    EXPECT_FALSE(c.error.empty());
}
