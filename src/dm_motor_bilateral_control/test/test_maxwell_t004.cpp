#include "../include/dm_motor_bilateral_control/spring_response.hpp"
#include <gtest/gtest.h>
#include <limits>

using namespace dm_motor_bilateral_control;

namespace {
Settings selected_settings(int direction = 1)
{
  Settings settings;
  settings.direction = direction;
  settings.control_mode = ControlMode::DifferentialTorque;
  settings.coupling_mode = CouplingMode::Bilateral;
  settings.stiffness = 500.;
  settings.coupling_damping = .65;
  settings.local_damping = .2;
  settings.nearest_feedforward = true;
  return settings;
}
}  // namespace

TEST(MaxwellT004, OnlyTheSelectedResearchTimeExtendsTheConstructorDomain)
{
  EXPECT_NO_THROW(SpringResponse(.025, .5, 0., .02));
  EXPECT_NO_THROW(SpringResponse(.025, .5, 60., .02));
  SpringResponse actual(.025, .5, 60., .04);
  EXPECT_TRUE(actual.parallel_enabled());
  EXPECT_EQ(actual.parallel_stiffness(), 60.);
  EXPECT_EQ(actual.parallel_transition_time(), .04);
  EXPECT_NO_THROW(actual.validate_configuration(selected_settings()));

  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (double stiffness : {0., -1., 59., 61., nan, inf}) {
    EXPECT_THROW(SpringResponse(.025, .5, stiffness, .04), std::invalid_argument);
  }
  for (double time : {0., -.04, .001, .03, .08, nan, inf}) {
    EXPECT_THROW(SpringResponse(.025, .5, 60., time), std::invalid_argument);
  }
  EXPECT_THROW(SpringResponse(.03, .5, 60., .04), std::invalid_argument);
  EXPECT_THROW(SpringResponse(.025, .4, 60., .04), std::invalid_argument);
  EXPECT_THROW(SpringResponse(nan, .5, 60., .04), std::invalid_argument);
  EXPECT_THROW(SpringResponse(.025, nan, 60., .04), std::invalid_argument);

  auto settings = selected_settings();
  for (double stiffness : {0., 200., 1000., nan, inf}) {
    settings.stiffness = stiffness;
    EXPECT_THROW(actual.validate_configuration(settings), std::invalid_argument);
    EXPECT_THROW(actual.update(.02, 0., .02, stiffness), std::invalid_argument);
    EXPECT_FALSE(actual.time());
    EXPECT_FALSE(actual.pending());
  }
  settings = selected_settings();
  EXPECT_THROW(actual.validate_configuration(settings, true), std::invalid_argument);
  settings.control_mode = ControlMode::SharedReference;
  EXPECT_THROW(actual.validate_configuration(settings), std::invalid_argument);
  settings = selected_settings();
  settings.coupling_mode = CouplingMode::ALeadsB;
  EXPECT_THROW(actual.validate_configuration(settings), std::invalid_argument);
  EXPECT_THROW(actual.update(.02, 0., .02), std::logic_error);
}

TEST(MaxwellT004, FirstPointAndConstantErrorHaveNoMaxwellBranchForce)
{
  SpringResponse actual(.025, .5, 60., .04);
  EXPECT_FALSE(actual.time());
  EXPECT_FALSE(actual.pending());
  EXPECT_EQ(actual.last_scale(), 0.);
  constexpr double error = .02;
  for (double time : {0., .002, .004}) {
    EXPECT_NEAR(actual.update(error, time, .02, 500.), error, 1e-14);
    EXPECT_NEAR(actual.filtered(), error, 1e-14);
    EXPECT_NEAR(actual.parallel_state(), error, 1e-14);
    EXPECT_NEAR(actual.shelf_force(), -10., 1e-12);
    EXPECT_NEAR(actual.parallel_force(), 0., 1e-12);
    EXPECT_TRUE(actual.pending());
    actual.commit_scale(1.);
    EXPECT_NEAR(actual.nominal_force(), -10., 1e-12);
    EXPECT_FALSE(actual.pending());
  }
}

TEST(MaxwellT004, TwoMillisecondReleaseMatchesClosedFormFirstStepAndPole)
{
  SpringResponse actual(.025, .5, 60., .04);
  constexpr double error = .02;
  actual.update(error, 0., .02, 500.);
  actual.commit_scale(1.);

  // dt/(2*T)=1/40: x1=(40/41)e0; subsequent zero-input pole is 39/41.
  // The unchanged shelf has z1=(500/501)e0 and pole 499/501.
  constexpr double x1 = error*40./41.;
  constexpr double z1 = error*500./501.;
  constexpr double y1 = .975*z1-.12*x1;
  EXPECT_NEAR(actual.update(0., .002, .02, 500.), y1, 1e-14);
  EXPECT_NEAR(actual.parallel_state(), x1, 1e-14);
  EXPECT_NEAR(actual.filtered(), z1, 1e-14);
  EXPECT_NEAR(actual.shelf_force(), -500.*.975*z1, 1e-12);
  EXPECT_NEAR(actual.parallel_force(), 60.*x1, 1e-12);
  actual.commit_scale(1.);
  EXPECT_NEAR(actual.nominal_force(), -500.*y1, 1e-12);

  constexpr double x2 = error*40.*39./(41.*41.);
  constexpr double z2 = error*500.*499./(501.*501.);
  constexpr double y2 = .975*z2-.12*x2;
  EXPECT_NEAR(actual.update(0., .004, .02, 500.), y2, 1e-14);
  EXPECT_NEAR(actual.parallel_state(), x2, 1e-14);
  EXPECT_NEAR(actual.parallel_state()/x1, 39./41., 1e-14);
  EXPECT_NEAR(actual.filtered(), z2, 1e-14);
  actual.commit_scale(1.);
  EXPECT_NEAR(actual.nominal_force(), -500.*y2, 1e-12);
}

TEST(MaxwellT004, DuplicateClockHoldsEvidenceAndResetClearsPendingAndDiagnostics)
{
  SpringResponse actual(.025, .5, 60., .04);
  actual.update(.02, 1., .02, 500.);
  EXPECT_THROW(actual.update(0., 1.002, .02, 500.), std::logic_error);
  actual.commit_scale(.4);
  const double z = actual.filtered(), x = actual.parallel_state(), y = actual.output();
  EXPECT_EQ(actual.update(.9, 1., .02, 500.), y);
  EXPECT_EQ(actual.filtered(), z);
  EXPECT_EQ(actual.parallel_state(), x);
  EXPECT_EQ(actual.input(), .02);
  ASSERT_TRUE(actual.time());
  EXPECT_EQ(*actual.time(), 1.);
  EXPECT_TRUE(actual.pending());
  actual.commit_scale(1.);
  EXPECT_THROW(actual.commit_scale(1.), std::logic_error);

  actual.update(0., 1.002, .02, 500.);
  actual.reset();
  EXPECT_FALSE(actual.time());
  EXPECT_FALSE(actual.pending());
  EXPECT_EQ(actual.input(), 0.);
  EXPECT_EQ(actual.filtered(), 0.);
  EXPECT_EQ(actual.parallel_state(), 0.);
  EXPECT_EQ(actual.output(), 0.);
  EXPECT_EQ(actual.shelf_force(), 0.);
  EXPECT_EQ(actual.parallel_force(), 0.);
  EXPECT_EQ(actual.scaled_shelf_force(), 0.);
  EXPECT_EQ(actual.scaled_parallel_force(), 0.);
  EXPECT_EQ(actual.nominal_force(), 0.);
  EXPECT_EQ(actual.last_scale(), 0.);
  EXPECT_EQ(actual.update(-.01, 2., .02, 500.), -.01);
  EXPECT_EQ(actual.parallel_force(), 0.);
  actual.commit_scale(1.);
}

TEST(MaxwellT004, InvalidObservationOrScaleDoesNotAdvanceTheState)
{
  SpringResponse actual(.025, .5, 60., .04);
  actual.update(.02, 1., .02, 500.);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (double scale : {-.01, 1.001, nan}) {
    EXPECT_THROW(actual.commit_scale(scale), std::invalid_argument);
    EXPECT_TRUE(actual.pending());
    EXPECT_EQ(actual.last_scale(), 0.);
  }
  actual.commit_scale(1.);
  EXPECT_THROW(actual.update(0., .999, .02, 500.), std::invalid_argument);
  EXPECT_THROW(actual.update(0., 1.021, .02, 500.), std::invalid_argument);
  EXPECT_THROW(actual.update(nan, 1.002, .02, 500.), std::invalid_argument);
  EXPECT_THROW(actual.update(0., nan, .02, 500.), std::invalid_argument);
  EXPECT_THROW(actual.update(0., 1.002, 0., 500.), std::invalid_argument);
  EXPECT_EQ(actual.filtered(), .02);
  EXPECT_EQ(actual.parallel_state(), .02);
  EXPECT_EQ(actual.input(), .02);
  ASSERT_TRUE(actual.time());
  EXPECT_EQ(*actual.time(), 1.);
  EXPECT_FALSE(actual.pending());
}

TEST(MaxwellT004, WholePairNominalScaleDoesNotBackCalculateEitherFilter)
{
  SpringResponse scaled(.025, .5, 60., .04), full(.025, .5, 60., .04);
  scaled.update(.02, 0., .02, 500.);
  full.update(.02, 0., .02, 500.);
  scaled.commit_scale(.25);
  full.commit_scale(1.);
  EXPECT_EQ(scaled.parallel_state(), full.parallel_state());
  EXPECT_EQ(scaled.filtered(), full.filtered());
  EXPECT_EQ(scaled.output(), full.output());
  EXPECT_NEAR(scaled.nominal_force(), .25*full.nominal_force(), 1e-12);

  scaled.update(0., .002, .02, 500.);
  full.update(0., .002, .02, 500.);
  scaled.commit_scale(0.);
  full.commit_scale(1.);
  EXPECT_EQ(scaled.scaled_shelf_force(), 0.);
  EXPECT_EQ(scaled.scaled_parallel_force(), 0.);
  EXPECT_EQ(scaled.nominal_force(), 0.);
  EXPECT_EQ(scaled.parallel_state(), full.parallel_state());
  EXPECT_EQ(scaled.filtered(), full.filtered());

  EXPECT_EQ(scaled.update(0., .004, .02, 500.), full.update(0., .004, .02, 500.));
  scaled.commit_scale(.4);
  full.commit_scale(1.);
  EXPECT_EQ(scaled.parallel_state(), full.parallel_state());
  EXPECT_EQ(scaled.filtered(), full.filtered());
  EXPECT_NEAR(scaled.scaled_shelf_force(), .4*full.shelf_force(), 1e-12);
  EXPECT_NEAR(scaled.scaled_parallel_force(), .4*full.parallel_force(), 1e-12);
  EXPECT_NEAR(scaled.nominal_force(), scaled.scaled_shelf_force()+scaled.scaled_parallel_force(), 1e-12);
}

TEST(MaxwellT004, ReferencePreservesCommonCenterAndObservationForBothDirections)
{
  for (int direction : {-1, 1}) {
    const auto settings = selected_settings(direction);
    SpringResponse actual(.025, .5, 60., .04);
    const std::array<dm_motor::Command, 2> targets{{
      {130., .2, 0., 1.5, .03}, {-128., -.3, 0., 1.5, -.04}}};
    CommonTimePositions point;
    point.time = 0.;
    point.position = {130., -128.};
    point.bracket_gap = {.002, .002};
    point.latest_age = {.001, .001};
    actual.reference(targets, point, settings);
    actual.commit_scale(1.);
    point.time = .002;
    point.position[0] += .02;
    const auto evidence = point;
    const auto shaped = actual.reference(targets, point, settings);
    const double raw = point.position[0]-targets[0].p;
    // Zero-to-error step, independently evaluated from the fixed T=.04 coefficients.
    const double expected = .025*raw+.975*raw/501.+.12*raw*40./41.;
    EXPECT_NEAR(actual.parallel_state(), raw/41., 1e-14);
    EXPECT_NEAR(actual.output(), expected, 1e-14);
    EXPECT_NEAR((point.position[0]-shaped[0].p)-direction*(point.position[1]-shaped[1].p), expected, 1e-12);
    EXPECT_NEAR(shaped[0].p+direction*shaped[1].p, targets[0].p+direction*targets[1].p, 1e-12);
    EXPECT_EQ(point.time, evidence.time);
    EXPECT_EQ(point.position, evidence.position);
    EXPECT_EQ(point.bracket_gap, evidence.bracket_gap);
    EXPECT_EQ(point.latest_age, evidence.latest_age);
    for (size_t axis = 0; axis < 2; ++axis) {
      EXPECT_EQ(shaped[axis].v, targets[axis].v);
      EXPECT_EQ(shaped[axis].kp, targets[axis].kp);
      EXPECT_EQ(shaped[axis].kd, targets[axis].kd);
      EXPECT_EQ(shaped[axis].t, targets[axis].t);
    }
    actual.commit_scale(1.);
  }
}
