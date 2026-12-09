#include "dm_motor_control/thermal_policy.hpp"
#include <gtest/gtest.h>
#include <limits>

TEST(ThermalPolicy, EachSensorStopsAtItsOwnThreshold)
{
  const dm_motor::ThermalLimits limits{50, 65};
  limits.validate();
  EXPECT_TRUE(limits.violation(49, 64).empty());
  EXPECT_NE(limits.violation(50, 64).find("MOS"), std::string::npos);
  EXPECT_NE(limits.violation(49, 65).find("rotor"), std::string::npos);
}

TEST(ThermalPolicy, NeitherSensorCanBeSilentlyDisabled)
{
  for (const double value : {0.0, -1.0, 256.0,
      std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()})
  {
    EXPECT_THROW((dm_motor::ThermalLimits{value, 55}.validate()), std::invalid_argument);
    EXPECT_THROW((dm_motor::ThermalLimits{55, value}.validate()), std::invalid_argument);
  }
  EXPECT_NO_THROW((dm_motor::ThermalLimits{0.1, 255}.validate()));
}

TEST(ThermalPolicy, NewThresholdAppliesToAnAlreadyWarmMotor)
{
  dm_motor::ThermalLimits limits{55, 55};
  EXPECT_TRUE(limits.violation(30, 28).empty());
  limits = {29, 55};
  limits.validate();
  EXPECT_FALSE(limits.violation(30, 28).empty());
}
