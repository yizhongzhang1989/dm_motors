#include "dm_motor_bilateral_control/spring_response.hpp"
#include <gtest/gtest.h>
#include <complex>
#include <cstring>
#include <limits>
#define SpringResponse LegacySpringResponse
#include "reference/legacy_spring_response.hpp"
#undef SpringResponse
#include "reference/contact_spring_response_v6.hpp"

using namespace dm_motor_bilateral_control;

TEST(SpringResponse, UnitDcAndDeclaredFrequencyResponse)
{
  constexpr double dt=.002, ratio=.375, tau=.04;
  for(double frequency : {0.,1.,5.,20.,40.,70.}) {
    SpringResponse filter(ratio,tau);
    std::complex<double> input{},output{};
    for(int i=0;i<10000;++i) {
      const double t=i*dt;
      const double u=frequency==0?.02:std::sin(2*std::acos(-1.)*frequency*t);
      const double y=filter.update(u,t,.02);
      EXPECT_EQ(filter.update(u,t,.02),y);
      if(frequency==0) {EXPECT_NEAR(y,.02,1e-14);}
      if(i>=5000) {
        const auto basis=std::exp(std::complex<double>(0,-2*std::acos(-1.)*frequency*t));
        input+=u*basis;output+=y*basis;
      }
    }
    if(frequency>0) {
      const double omega=2/dt*std::tan(std::acos(-1.)*frequency*dt);
      const auto expected=ratio+(1-ratio)/std::complex<double>(1,omega*tau);
      EXPECT_NEAR(std::abs(output/input-expected),0,1e-10);
    }
  }
}

TEST(SpringResponse, PreservesEvidenceAndSteadyK200WithBothDirections)
{
  for(int direction : {-1,1}) {
    Settings settings;settings.control_mode=ControlMode::DifferentialTorque;
    settings.stiffness=200;settings.coupling_damping=.65;settings.direction=direction;
    std::array<dm_motor::Command,2> targets{{{130,0,0,1.305,0},{-128,0,0,1.305,0}}};
    CommonTimePositions positions;positions.time=1;positions.position={130,-128};
    positions.bracket_gap={.002,.002};positions.latest_age={.001,.001};
    SpringResponse filter(.375,.04);
    filter.reference(targets,positions,settings);
    positions.position[0]+=.01;
    auto initial=positions;
    std::array<dm_motor::Command,2> shaped;
    double first_error=0,last_error=0;
    for(int i=1;i<=500;++i) {
      positions.time=1+i*.002;
      shaped=filter.reference(targets,positions,settings);
      last_error=positions.position[0]-shaped[0].p-direction*(positions.position[1]-shaped[1].p);
      if(i==1)first_error=last_error;
      EXPECT_EQ(positions.position,initial.position);
      EXPECT_EQ(positions.bracket_gap,initial.bracket_gap);
      for(size_t axis=0;axis<2;++axis) {
        EXPECT_EQ(shaped[axis].v,targets[axis].v);EXPECT_EQ(shaped[axis].kd,targets[axis].kd);
        EXPECT_EQ(shaped[axis].t,targets[axis].t);
      }
    }
    EXPECT_GT(200*first_error,.75);EXPECT_LT(200*first_error,.8);
    EXPECT_NEAR(200*last_error,2.,1e-9); // DC coefficient200, not75 under another label.
    filter.reset();
    EXPECT_NEAR(filter.update(-.01,2,.02),-.01,1e-14);
  }
}

TEST(SpringResponse, RejectsInvalidConfigurationAndStaleOrReversedClock)
{
  const double nan=std::numeric_limits<double>::quiet_NaN();
  for(double ratio : {0.,-1.,1.001,nan}) {EXPECT_THROW(SpringResponse(ratio,.04),std::invalid_argument);}
  for(double tau : {0.,-1.,.501,nan}) {EXPECT_THROW(SpringResponse(.375,tau),std::invalid_argument);}
  SpringResponse filter(.375,.04);filter.update(0,1,.02);
  EXPECT_THROW(filter.update(0,.99,.02),std::invalid_argument);
  EXPECT_THROW(filter.update(0,1.021,.02),std::invalid_argument);
  EXPECT_THROW(filter.update(nan,1.002,.02),std::invalid_argument);
  filter.reset();EXPECT_EQ(filter.update(.01,2,.02),.01);
  Settings unsupported;CommonTimePositions positions;positions.time=2;
  EXPECT_THROW(filter.reference({},positions,unsupported),std::invalid_argument);
}

TEST(SpringResponse, DisabledFeaturePreservesCommandsExactly)
{
  SpringResponse filter(1,.04);Settings settings;
  std::array<dm_motor::Command,2> targets{{{130,.7,0,1.305,.2},{-128,-.4,0,1.305,-.3}}};
  const auto result=filter.reference(targets,{},settings);
  for(size_t i=0;i<2;++i){EXPECT_EQ(result[i].p,targets[i].p);EXPECT_EQ(result[i].v,targets[i].v);
    EXPECT_EQ(result[i].kp,targets[i].kp);EXPECT_EQ(result[i].kd,targets[i].kd);EXPECT_EQ(result[i].t,targets[i].t);}
}

namespace {
void same_double(double actual, double expected)
{
  EXPECT_EQ(std::memcmp(&actual, &expected, sizeof(double)), 0);
}
Settings parallel_settings(int direction = 1)
{
  Settings settings;
  settings.stiffness = 500.; settings.direction = direction;
  settings.coupling_damping = .65; settings.local_damping = .005;
  settings.control_mode = ControlMode::DifferentialTorque;
  settings.coupling_mode = CouplingMode::Bilateral;
  return settings;
}
}

TEST(SpringResponse, DisabledPathMatchesExactUpstreamIncludingBypass)
{
  const double values[] = {0., .02, -.01, .001, 0., -.003, .002};
  for (double ratio : {.025, .375, 1.}) {
    SpringResponse actual(ratio, .5);
    LegacySpringResponse expected(ratio, .5);
    for (int i = 0; i < 7; ++i) {
      same_double(actual.update(values[i], i*.002, .02), expected.update(values[i], i*.002, .02));
      same_double(actual.filtered(), expected.filtered());
      same_double(actual.update(.9, i*.002, .02), expected.update(.9, i*.002, .02));
    }
    actual.reset(); expected.reset();
    same_double(actual.update(-.01, 1., .02), expected.update(-.01, 1., .02));
    actual.reset(); expected.reset();
    // The disabled overload must not add stiffness-dependent arithmetic.
    same_double(actual.update(.01, 2., .02, std::numeric_limits<double>::quiet_NaN()),
      expected.update(.01, 2., .02));
    for (int direction : {-1, 1}) {
      actual.reset(); expected.reset();
      auto settings = parallel_settings(direction);
      std::array<dm_motor::Command, 2> targets{{{.1, .2, 0., 1.305, .03}, {-.2, -.1, 0., 1.305, -.04}}};
      CommonTimePositions point;
      point.time = 0.; point.position = {.11, -.2};
      for (int i = 0; i < 7; ++i) {
        point.time = i*.002; point.position[0] = .11+values[i];
        const auto a = actual.reference(targets, point, settings);
        const auto b = expected.reference(targets, point, settings);
        for (int axis = 0; axis < 2; ++axis) {
          same_double(a[axis].p, b[axis].p); same_double(a[axis].v, b[axis].v);
          same_double(a[axis].kp, b[axis].kp); same_double(a[axis].kd, b[axis].kd);
          same_double(a[axis].t, b[axis].t);
        }
      }
    }
  }
}

TEST(SpringResponse, ParallelFixedDomainIsValidatedBeforeStateOrStart)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (double K1 : {-1., 1., 59., 61., nan}) {
    EXPECT_THROW(SpringResponse(.025, .5, K1, .02), std::invalid_argument);
  }
  for (double T : {0., .001, .03, nan}) {
    EXPECT_THROW(SpringResponse(.025, .5, 60., T), std::invalid_argument);
  }
  EXPECT_THROW(SpringResponse(.03, .5, 60., .02), std::invalid_argument);
  EXPECT_THROW(SpringResponse(.025, .4, 60., .02), std::invalid_argument);
  SpringResponse actual(.025, .5, 60., .02);
  auto settings = parallel_settings();
  EXPECT_NO_THROW(actual.validate_configuration(settings));
  for (double K : {0., -1., 200., 1000., nan}) {
    settings.stiffness = K;
    EXPECT_THROW(actual.validate_configuration(settings), std::invalid_argument);
    EXPECT_THROW(actual.update(.01, 0., .02, K), std::invalid_argument);
    EXPECT_FALSE(actual.time()); EXPECT_FALSE(actual.pending());
  }
  settings = parallel_settings();
  EXPECT_THROW(actual.validate_configuration(settings, true), std::invalid_argument);
  settings.control_mode = ControlMode::SharedReference;
  EXPECT_THROW(actual.validate_configuration(settings), std::invalid_argument);
  settings = parallel_settings(); settings.coupling_mode = CouplingMode::ALeadsB;
  EXPECT_THROW(actual.validate_configuration(settings), std::invalid_argument);
  EXPECT_THROW(actual.update(.01, 0., .02), std::logic_error);
  EXPECT_FALSE(actual.time());
}

TEST(SpringResponse, ParallelMatchesFrozenV6StateForceAndScaledPair)
{
  SpringResponse actual(.025, .5, 60., .02);
  ContactSpringResponse reference(ContactSpringVariant::ShelfMaxwell);
  const double values[] = {.02, .0201, .0199, 0., -.01, -.02, 0.};
  const double scales[] = {1., .5, .25, 0., 1., .75, 1.};
  for (int i = 0; i < 7; ++i) {
    same_double(actual.update(values[i], i*.002, .02, 500.), reference.update(values[i], i*.002, .02));
    same_double(actual.input(), reference.input());
    same_double(actual.filtered(), reference.filtered());
    same_double(actual.parallel_state(), reference.maxwell_state());
    same_double(actual.shelf_force(), reference.shelf_force());
    same_double(actual.parallel_force(), reference.maxwell_branch_force());
    actual.commit_scale(scales[i]); reference.commit_scale(scales[i]);
    same_double(actual.scaled_shelf_force(), reference.shelf_scaled_force());
    same_double(actual.scaled_parallel_force(), reference.maxwell_scaled_branch_force());
    same_double(actual.nominal_force(), reference.applied_nominal_spring_force());
    EXPECT_FALSE(actual.pending());
  }
  actual.reset(); reference.reset();
  same_double(actual.update(.02, 1., .1, 500.), reference.update(.02, 1., .1));
  actual.commit_scale(1.); reference.commit_scale(1.);
  same_double(actual.update(0., 1.02, .1, 500.), reference.update(0., 1.02, .1));
  EXPECT_NEAR(actual.filtered(), .02*50./51., 1e-14);
  EXPECT_NEAR(actual.parallel_state(), .02*2./3., 1e-14);
  EXPECT_LT(actual.shelf_force(), 0.); EXPECT_GT(actual.parallel_force(), 0.);
  EXPECT_LT(actual.shelf_force()+actual.parallel_force(), 0.);
  actual.commit_scale(1.); reference.commit_scale(1.);
}

TEST(SpringResponse, ParallelClockPendingAndResetContract)
{
  SpringResponse actual(.025, .5, 60., .02);
  EXPECT_EQ(actual.last_scale(), 0.);
  actual.update(.02, 0., .1, 500.);
  EXPECT_THROW(actual.update(.01, .002, .1, 500.), std::logic_error);
  EXPECT_THROW(actual.commit_scale(-.1), std::invalid_argument);
  EXPECT_TRUE(actual.pending());
  actual.commit_scale(.4);
  EXPECT_THROW(actual.commit_scale(1.), std::logic_error);
  const double z = actual.filtered(), x = actual.parallel_state(), y = actual.output();
  same_double(actual.update(.9, 0., .1, 500.), y);
  same_double(actual.filtered(), z); same_double(actual.parallel_state(), x);
  actual.commit_scale(1.);
  EXPECT_THROW(actual.update(0., -.001, .1, 500.), std::invalid_argument);
  EXPECT_THROW(actual.update(0., .2, .1, 500.), std::invalid_argument);
  same_double(actual.filtered(), z); same_double(actual.parallel_state(), x);
  // Same reset is used by START/STOP/settings/NEUTRAL and zero recovery scale.
  actual.reset();
  EXPECT_FALSE(actual.time()); EXPECT_FALSE(actual.pending());
  EXPECT_EQ(actual.filtered(), 0.); EXPECT_EQ(actual.parallel_state(), 0.);
  EXPECT_EQ(actual.shelf_force(), 0.); EXPECT_EQ(actual.parallel_force(), 0.);
  EXPECT_EQ(actual.scaled_shelf_force(), 0.); EXPECT_EQ(actual.scaled_parallel_force(), 0.);
  EXPECT_EQ(actual.nominal_force(), 0.); EXPECT_EQ(actual.last_scale(), 0.);
  same_double(actual.update(-.01, 2., .02, 500.), -.01);
  EXPECT_EQ(actual.parallel_force(), 0.); actual.commit_scale(1.);
  actual.reset();
  EXPECT_THROW(actual.update(std::numeric_limits<double>::max(), 0., .02, 500.), std::runtime_error);
  EXPECT_FALSE(actual.time()); EXPECT_FALSE(actual.pending());
}

TEST(SpringResponse, ParallelReferenceAndCompleteCorePairMatchFrozenV6)
{
  for (int direction : {-1, 1}) {
    auto settings = parallel_settings(direction);
    SpringResponse actual(.025, .5, 60., .02);
    ContactSpringResponse reference(ContactSpringVariant::ShelfMaxwell);
    std::array<AxisLimits, 2> limits;
    for (auto & axis : limits) {axis.mapping = {12.5, 50., 10.};}
    std::array<dm_motor::Command, 2> targets{{{.1, .2, 0., 1.305, .03}, {-.2, -.1, 0., 1.305, -.04}}};
    CommonTimePositions point;
    point.time = 0.; point.position = {.11, -.2};
    for (int i = 0; i < 3; ++i) {
      point.time = i*.002; point.position[0] += i == 2 ? 1. : .001;
      const auto a = actual.reference(targets, point, settings);
      const auto b = reference.reference(targets, point, settings);
      for (int axis = 0; axis < 2; ++axis) {
        same_double(a[axis].p, b[axis].p); same_double(a[axis].v, b[axis].v);
        same_double(a[axis].kp, b[axis].kp); same_double(a[axis].kd, b[axis].kd);
        same_double(a[axis].t, b[axis].t);
      }
      const std::array<Sample, 2> latest{{
        {point.time+.001, point.position[0], 0., 0., static_cast<uint64_t>(i+1)},
        {point.time+.001, point.position[1], 0., 0., static_cast<uint64_t>(i+1)}}};
      const auto core_a = symmetric_targets(a, latest, limits, settings, .5, {.1, 0.}, point);
      const auto core_b = symmetric_targets(b, latest, limits, settings, .5, {.1, 0.}, point);
      same_double(core_a.coupling_scale, core_b.coupling_scale);
      for (int axis = 0; axis < 2; ++axis) {
        const auto & ca = core_a.targets[axis]; const auto & cb = core_b.targets[axis];
        same_double(ca.p, cb.p); same_double(ca.v, cb.v); same_double(ca.kp, cb.kp);
        same_double(ca.kd, cb.kd); same_double(ca.t, cb.t);
        EXPECT_EQ(dm_motor::mit_frame(axis+1, ca, limits[axis].mapping).data,
          dm_motor::mit_frame(axis+1, cb, limits[axis].mapping).data);
      }
      actual.commit_scale(core_a.coupling_scale); reference.commit_scale(core_b.coupling_scale);
      same_double(actual.last_scale(), core_a.coupling_scale);
      if (i == 2) {EXPECT_LT(actual.last_scale(), core_a.gain_scale);}
      same_double(actual.scaled_shelf_force(), reference.shelf_scaled_force());
      same_double(actual.scaled_parallel_force(), reference.maxwell_scaled_branch_force());
    }
    point.time += .002;
    const auto rejected = actual.reference(targets, point, settings);
    const std::array<Sample, 2> latest{{
      {point.time+.001, point.position[0], 0., 0., 4},
      {point.time+.001, point.position[1], 0., 0., 4}}};
    limits[1].mapping.t = 0.;
    EXPECT_THROW(symmetric_targets(rejected, latest, limits, settings, 1., {}, point), std::invalid_argument);
    EXPECT_TRUE(actual.pending());
    actual.reset();
    EXPECT_FALSE(actual.pending()); EXPECT_FALSE(actual.time());
  }
}
