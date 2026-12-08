#include <gtest/gtest.h>
#include "motion_shaper.hpp"

TEST(MotionShaper, SmallSpeedIsPreservedWithoutMinimumFloor) {
  MotionShaper shaper; MotionShaper::Output output{};
  for(int i=0;i<1000;++i) output=shaper.step(.01,0,0,0,.01);
  EXPECT_NEAR(output.speed,.01,1e-8);
  EXPECT_NEAR(output.yaw_rate,0,1e-8);
}
TEST(MotionShaper, AbruptDirectionChangesRespectRateAndAccelerationBounds) {
  MotionShaper shaper; MotionShaper::Output previous{};
  for(int i=0;i<2000;++i) {
    const double angle=i<500 ? 0 : (i<1000 ? 2.0 : -2.0);
    const auto output=shaper.step(.1*std::cos(angle),.1*std::sin(angle),0,0,.005);
    EXPECT_LE(std::abs(output.yaw_rate),.6+1e-10);
    EXPECT_LE(std::abs(output.yaw_rate-previous.yaw_rate),.8*.005+1e-10);
    EXPECT_LE(std::abs(output.speed-previous.speed),.08*.005+1e-10);
    previous=output;
  }
}
TEST(MotionShaper, TinyCommandsDoNotCauseTurnsAndResetStopsImmediately) {
  MotionShaper shaper;
  for(int i=0;i<100;++i) EXPECT_NEAR(shaper.step(1e-5,i%2 ? 1e-5 : -1e-5,0,0,.01).yaw_rate,0,1e-10);
  for(int i=0;i<100;++i) shaper.step(.1,.1,0,0,.01);
  shaper.reset();
  const auto output=shaper.step(0,0,1.2,0,.01);
  EXPECT_DOUBLE_EQ(output.speed,0);
  EXPECT_DOUBLE_EQ(output.yaw_rate,0);
}
TEST(MotionShaper, HeadingWrapDoesNotCauseFullCircleTurn) {
  MotionShaper shaper;
  const auto output=shaper.step(-.1,-.001,3.13,0,.02);
  EXPECT_LT(std::abs(output.yaw_rate),.03);
}
