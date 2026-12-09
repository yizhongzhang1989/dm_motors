#include "momentum_brake.hpp"
#include <gtest/gtest.h>
#include <limits>
using surface_research::MomentumBrake;
TEST(MomentumBrake, IdealPowerIsDissipativeWithoutStrainAcceleration) {
  for(double va:{-.5,-.1,0.,.1,.5}) for(double vc:{-.5,-.1,0.,.1,.5}) {
    const auto t=MomentumBrake::torques(va,vc);const double v=MomentumBrake::velocity(va,vc);
    EXPECT_NEAR(t[0]*va+t[1]*vc,-20*(MomentumBrake::ja+MomentumBrake::jc)*v*v,1e-15);
    EXPECT_LE(t[0]*va+t[1]*vc,1e-15);
    EXPECT_NEAR(t[0]/MomentumBrake::ja+t[1]/MomentumBrake::jc,0.,1e-14);
  }
}
TEST(MomentumBrake, InternalModeAndZeroMotionHaveNoIdealRequest) {
  const auto t=MomentumBrake::torques(MomentumBrake::jc,MomentumBrake::ja);
  EXPECT_DOUBLE_EQ(t[0],0.); EXPECT_DOUBLE_EQ(t[1],0.);
  const auto z=MomentumBrake::torques(0,0);
  EXPECT_DOUBLE_EQ(z[0],0.); EXPECT_DOUBLE_EQ(z[1],0.);
}
TEST(MomentumBrake, NonfiniteInputIsRejected) {
  EXPECT_THROW(MomentumBrake::torques(std::numeric_limits<double>::quiet_NaN(),0),std::invalid_argument);
  EXPECT_THROW(MomentumBrake::torques(0,std::numeric_limits<double>::infinity()),std::invalid_argument);
}
