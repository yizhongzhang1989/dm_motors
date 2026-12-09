#include "dm_motor_bilateral_control/common_velocity_response.hpp"
#include <gtest/gtest.h>
#include <complex>
#include <cstring>
#include <limits>

using namespace dm_motor_bilateral_control;

TEST(CommonVelocityResponse, ZeroStartupResetAndHeldFeedbackUseControlClock)
{
  constexpr double r = .8 / 1.3, tau = .08, dt = .002;
  CommonVelocityResponse filter(r, tau);
  EXPECT_EQ(filter.update(0, 0), 0);
  EXPECT_EQ(filter.update(0, dt), 0);
  filter.reset();
  EXPECT_EQ(filter.time(), -1);
  EXPECT_EQ(filter.update(1, 2), r);
  const double a = dt / (2 * tau);
  const double first = filter.update(1, 2 + dt);
  EXPECT_NEAR(first, r + (1 - r) * 2 * a / (1 + a), 1e-14);
  const double state = filter.filtered();
  EXPECT_EQ(filter.update(-4, 2 + dt), first);
  EXPECT_EQ(filter.filtered(), state);
  EXPECT_EQ(filter.input(), 1);
  // Identical held feedback still advances on a new control evaluation.
  EXPECT_GT(filter.update(1, 2 + 2 * dt), first);
  filter.reset();
  EXPECT_EQ(filter.filtered(), 0);
  EXPECT_EQ(filter.input(), 0);
  EXPECT_EQ(filter.output(), 0);
  EXPECT_EQ(filter.update(-.3, 5), -.3 * r);
}

TEST(CommonVelocityResponse, UnityDcAndDeclaredDiscreteFrequencyResponse)
{
  constexpr double dt = .002, r = .8 / 1.3, tau = .08;
  CommonVelocityResponse dc(r, tau);
  for (int i = 0; i < 5000; ++i) {dc.update(.3, i * dt);}
  EXPECT_NEAR(dc.output(), .3, 1e-12);
  for (double hz : {.1, 1., 5., 20., 34., 80.}) {
    CommonVelocityResponse filter(r, tau);
    const double omega = 2 * std::acos(-1.) * hz;
    std::complex<double> input{}, output{};
    const int begin = 5000, steps = hz == .1 ? 50000 : 5000;
    for (int i = 0; i < begin + steps; ++i) {
      const double t = i * dt, x = std::cos(omega * t), y = filter.update(x, t);
      if (i >= begin) {
        const auto basis = std::exp(std::complex<double>(0, -omega * t));
        input += x * basis; output += y * basis;
      }
    }
    const double warped = 2 / dt * std::tan(omega * dt / 2);
    const auto expected = r + (1 - r) / std::complex<double>(1, tau * warped);
    EXPECT_NEAR(std::abs(output / input - expected), 0, 1e-10);
  }
}

TEST(CommonVelocityResponse, ReleaseMemoryIsExplicitAndDecays)
{
  constexpr double r = .8 / 1.3;
  CommonVelocityResponse filter(r, .08);
  for (int i = 0; i < 5000; ++i) {filter.update(.3, i * .002);}
  const double release = filter.update(0, 10);
  // Native damping stays unchanged. After a sudden velocity stop the stored
  // common reference produces nearly 0.15 Nm/axis, then decays with tau=.08 s.
  EXPECT_GT(1.3 * release, .14);
  EXPECT_LT(1.3 * release, .15);
  for (int i = 1; i <= 500; ++i) {filter.update(0, 10 + i * .002);}
  EXPECT_LT(std::abs(1.3 * filter.output()), 1e-6);
}

TEST(CommonVelocityResponse, RejectsInvalidConfigurationAndClockWithoutAdvancing)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (double r : {0., -1., 1.001, nan, inf}) {
    EXPECT_THROW(CommonVelocityResponse(r, .08), std::invalid_argument);
  }
  for (double tau : {0., -1., nan, inf}) {
    EXPECT_THROW(CommonVelocityResponse(.8 / 1.3, tau), std::invalid_argument);
  }
  CommonVelocityResponse filter(.8 / 1.3, .08);
  filter.update(.3, 1);
  for (double time : {.99, 1.02001, nan, inf}) {
    EXPECT_THROW(filter.update(.3, time), std::invalid_argument);
    EXPECT_EQ(filter.time(), 1);
  }
  EXPECT_THROW(filter.update(nan, 1.002), std::invalid_argument);
  EXPECT_THROW(filter.update(.3, 1.002, 0), std::invalid_argument);
  EXPECT_EQ(filter.time(), 1);
  EXPECT_NO_THROW(filter.update(.3, 1.02));
  filter.reset();
  EXPECT_EQ(filter.update(.2, 20), .2 * (.8 / 1.3));
}

TEST(CommonVelocityResponse, PhysicalCommonOnlyPreservesSpringAndNativeGainsBothDirections)
{
  for (int direction : {-1, 1}) {
    Settings settings;
    settings.control_mode = ControlMode::DifferentialTorque;
    settings.coupling_mode = CouplingMode::Bilateral;
    settings.direction = direction; settings.stiffness = 1000;
    settings.coupling_damping = .65; settings.local_damping = .005;
    const std::array<double, 2> origins{{23., -287.}};
    std::array<Sample, 2> samples{{{1, 23.1, .3, 0, 1}, {1, -286.9, direction * .3, 0, 1}}};
    auto desired = shared_reference_targets(samples, origins, settings);
    desired[0].t = .2; desired[1].t = -.1;
    CommonVelocityResponse filter(.8 / 1.3, .08);
    for (int i = 0; i < 5000; ++i) {
      auto reference = desired;
      // Arbitrary angle/position-reference changes never enter the velocity state.
      reference[0].p += std::sin(i); reference[1].p -= std::cos(i);
      const auto result = filter.reference(reference, samples, settings, i * .002);
      for (size_t axis = 0; axis < 2; ++axis) {
        EXPECT_EQ(result[axis].p, reference[axis].p);
        EXPECT_EQ(result[axis].kp, 0);
        EXPECT_EQ(result[axis].kd, reference[axis].kd);
        EXPECT_EQ(result[axis].t, reference[axis].t);
      }
      EXPECT_EQ(result[1].v, direction * result[0].v);
      if (i == 4999) {EXPECT_NEAR(result[0].v, desired[0].v, 1e-12);}
    }
    filter.reset();
    for (int i = 0; i < 1000; ++i) {
      samples[0].velocity = std::sin(i * .13);
      samples[1].velocity = -direction * samples[0].velocity;
      const auto result = filter.reference(desired, samples, settings, i * .002);
      EXPECT_EQ(result[0].v, 0);
      EXPECT_EQ(result[1].v, 0);
    }
    settings.coupling_mode = CouplingMode::ALeadsB;
    EXPECT_THROW(filter.reference(desired, samples, settings, 3), std::invalid_argument);
    settings.coupling_mode = CouplingMode::Bilateral;
    settings.control_mode = ControlMode::SharedReference;
    EXPECT_THROW(filter.reference(desired, samples, settings, 3), std::invalid_argument);
  }
}

TEST(CommonVelocityResponse, RatioOneBypassesEveryCommandBit)
{
  CommonVelocityResponse filter(1, .08);
  Settings settings;
  const std::array<dm_motor::Command, 2> desired{{{23., -.0, 0, 1.305, .2}, {-287., .3, 0, 1.305, -.1}}};
  const auto result = filter.reference(desired, {}, settings, -1);
  for (size_t i = 0; i < 2; ++i) {
    for (const auto member : {&dm_motor::Command::p, &dm_motor::Command::v,
      &dm_motor::Command::kp, &dm_motor::Command::kd, &dm_motor::Command::t})
    {EXPECT_EQ(std::memcmp(&(desired[i].*member), &(result[i].*member), sizeof(double)), 0);}
  }
  EXPECT_EQ(filter.time(), -1);
  const double negative_zero = -0., output = filter.update(negative_zero, 1);
  EXPECT_EQ(std::memcmp(&negative_zero, &output, sizeof(double)), 0);
}
