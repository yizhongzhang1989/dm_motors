#include "dm_motor_lead_follow/follow.hpp"
#include <gtest/gtest.h>
#include <limits>

using namespace dm_motor_lead_follow;

TEST(Follow, PreservesOffsetAndSupportsReverse)
{
  EXPECT_DOUBLE_EQ(desired_position(1.2, 1.2, -0.7, 1), -0.7);
  EXPECT_NEAR(desired_position(1.5, 1.2, -0.7, 1), -0.4, 1e-12);
  EXPECT_NEAR(desired_position(1.5, 1.2, -0.7, -1), -1.0, 1e-12);
  EXPECT_NEAR(desired_position(13.0, 12.4, 0.2, 1), 0.8, 1e-12);
}

TEST(Follow, FiniteMotionHasNoApplicationTripOrRateLimit)
{
  Settings settings;
  settings.kp = 10000;
  settings.kd = 5;
  EXPECT_NO_THROW(settings.validate());
  EXPECT_NO_THROW(check_feedback(1500, 50, 10, 90));
  EXPECT_DOUBLE_EQ(desired_position(1000, 0, -125, 1), 875);
  EXPECT_THROW(check_feedback(NAN, 0, 0, 25), std::runtime_error);
  EXPECT_THROW(check_feedback(0, INFINITY, 0, 25), std::runtime_error);
}

TEST(Follow, ValidatesCoordinatesAndPhysicalDamping)
{
  Settings settings;
  EXPECT_NO_THROW(settings.validate());
  settings.direction = 0;
  EXPECT_THROW(settings.validate(), std::invalid_argument);
  settings.direction = -1;
  settings.kp = std::numeric_limits<double>::infinity();
  EXPECT_THROW(settings.validate(), std::invalid_argument);
  settings.kp = 8;
  settings.kd = -0.01;
  EXPECT_THROW(settings.validate(), std::invalid_argument);
  settings.kd = 5.01;
  EXPECT_THROW(settings.validate(), std::invalid_argument);
  EXPECT_THROW(desired_position(NAN, 0, 0, 1), std::runtime_error);
}
