#include "finite_pulse_cutoff.hpp"
#include <gtest/gtest.h>
using surface_research::FinitePulseCutoff;

TEST(FinitePulseCutoff, RepeatedHighCannotMoveDeadline) {
  FinitePulseCutoff p(192);
  EXPECT_FALSE(p.low_due(20));
  ASSERT_TRUE(p.admit_high(100));
  for (int i=101; i<292; ++i) EXPECT_TRUE(p.admit_high(i));
  EXPECT_EQ(p.deadline(),292);
  EXPECT_FALSE(p.admit_high(292));
  EXPECT_TRUE(p.low_due(292));
}
TEST(FinitePulseCutoff, MissedServiceDoesNotAdmitLateHighOrClaimLowWasSent) {
  FinitePulseCutoff p(192); ASSERT_TRUE(p.admit_high(100));
  EXPECT_FALSE(p.admit_high(480)); EXPECT_TRUE(p.low_due(480));
  EXPECT_FALSE(p.closed());
  p.low_sent(481); EXPECT_FALSE(p.low_due(482)); EXPECT_FALSE(p.admit_high(483));
}
TEST(FinitePulseCutoff, EarlyLowPreventsDelayedHighAndCancelsFallback) {
  FinitePulseCutoff p(192); ASSERT_TRUE(p.admit_high(100));
  p.low_sent(164); EXPECT_FALSE(p.admit_high(228)); EXPECT_FALSE(p.low_due(292));
  FinitePulseCutoff q(192); q.low_sent(100);
  EXPECT_FALSE(q.admit_high(120)); EXPECT_EQ(q.start(),-1);
}
TEST(FinitePulseCutoff, StopPreventsAnyLaterPulseOrFallback) {
  FinitePulseCutoff p(192); ASSERT_TRUE(p.admit_high(100)); p.stop(120);
  EXPECT_FALSE(p.admit_high(164)); EXPECT_FALSE(p.low_due(292));
}
TEST(FinitePulseCutoff, ClockAndOverflowAreExplicitFailures) {
  EXPECT_THROW(FinitePulseCutoff(0),std::invalid_argument);
  FinitePulseCutoff p(192); EXPECT_THROW(p.admit_high(-1),std::invalid_argument);
  EXPECT_TRUE(p.admit_high(100)); EXPECT_THROW(p.low_due(99),std::invalid_argument);
  FinitePulseCutoff q(192);
  EXPECT_THROW(q.admit_high(INT64_MAX-191),std::overflow_error);
}
