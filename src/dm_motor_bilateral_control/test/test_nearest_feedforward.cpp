#include "dm_motor_bilateral_control/bilateral.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <cstring>
#include <limits>

// Test-only original f298 core, with its exact original Settings declaration.
// The production header above is already guarded when the old .cpp includes it.
// Production/node code does not depend on this namespace-renamed reference.
#define dm_motor_bilateral_control nearest_legacy_reference
#include "reference/legacy_bilateral.hpp"
#include "reference/legacy_bilateral.cpp"
#undef dm_motor_bilateral_control

using namespace dm_motor_bilateral_control;

namespace
{
Settings selected()
{
  Settings s;
  s.control_mode = ControlMode::DifferentialTorque;
  s.stiffness = 500; s.coupling_damping = .65; s.local_damping = .2;
  s.nearest_feedforward = true;
  return s;
}

dm_motor::Frame wire(const dm_motor::Command & c, const AxisLimits & a)
{
  const dm_motor::Command n{a.direction * (c.p - a.offset), a.direction * c.v,
    c.kp, c.kd, a.direction * c.t};
  dm_motor::validate_command(n, a.mapping, a.command);
  return dm_motor::mit_frame(1, n, a.mapping);
}

void same_bits(double a, double b)
{
  EXPECT_EQ(std::memcmp(&a, &b, sizeof(a)), 0);
}

template<class OldOutput>
void same_output(const Output & a, const OldOutput & b, const std::array<AxisLimits, 2> & limits)
{
  same_bits(a.gain_scale, b.gain_scale); same_bits(a.coupling_scale, b.coupling_scale);
  same_bits(a.decoded_kp, b.decoded_kp); same_bits(a.decoded_kd, b.decoded_kd);
  for (size_t i = 0; i < 2; ++i) {
    same_bits(a.targets[i].p, b.targets[i].p); same_bits(a.targets[i].v, b.targets[i].v);
    same_bits(a.targets[i].kp, b.targets[i].kp); same_bits(a.targets[i].kd, b.targets[i].kd);
    same_bits(a.targets[i].t, b.targets[i].t);
    EXPECT_EQ(wire(a.targets[i], limits[i]).data, wire(b.targets[i], limits[i]).data);
    same_bits(a.estimated_torque[i], b.estimated_torque[i]);
    same_bits(a.raw_torque[i], b.raw_torque[i]);
    same_bits(a.friction_torque[i], b.friction_torque[i]);
    same_bits(a.quantization_torque[i], b.quantization_torque[i]);
    same_bits(a.disturbance_torque[i], b.disturbance_torque[i]);
    same_bits(a.coupling_torque[i], b.coupling_torque[i]);
    EXPECT_EQ(a.protocol_saturated[i], b.protocol_saturated[i]);
  }
}
}  // namespace

TEST(NearestFeedforward, DisabledMatchesActualLegacyCoreBitsAndWire)
{
  EXPECT_FALSE(Settings{}.nearest_feedforward);
  for (const int mode : {0, 1, 2}) {
    for (const int direction : {-1, 1}) {
      for (const double recovery : {0., .25, 1.}) {
        for (const double separation : {0., .01, .08}) {
          Settings s;
          nearest_legacy_reference::Settings old;
          s.control_mode = static_cast<ControlMode>(mode);
          old.control_mode = static_cast<nearest_legacy_reference::ControlMode>(mode);
          s.stiffness = old.stiffness = mode == 2 ? 500 : 100;
          s.coupling_damping = old.coupling_damping = .65;
          s.local_damping = old.local_damping = .2;
          s.direction = old.direction = direction;
          std::array<AxisLimits, 2> limits;
          std::array<nearest_legacy_reference::AxisLimits, 2> old_limits;
          std::array<Sample, 2> latest;
          std::array<nearest_legacy_reference::Sample, 2> old_latest;
          for (size_t i = 0; i < 2; ++i) {
            limits[i].mapping = old_limits[i].mapping = {12.5, 50, 10};
            limits[i].direction = old_limits[i].direction = i ? -1 : 1;
            limits[i].offset = old_limits[i].offset = i ? -.2 : .1;
            latest[i] = {1., i ? -separation : separation, i ? -.13 : .21, 0., 1};
            old_latest[i] = {latest[i].time, latest[i].position, latest[i].velocity, 0., 1};
          }
          const std::array<dm_motor::Command, 2> desired{{
            {0., .03, 0., 0., .03}, {0., -.02, 0., 0., -.04}}};
          const auto actual = symmetric_targets(desired, latest, limits, s, recovery, {.1, -.1});
          const auto expected = nearest_legacy_reference::symmetric_targets(
            desired, old_latest, old_limits, old, recovery, {.1, -.1});
          same_output(actual, expected, limits);
        }
      }
    }
  }
}

TEST(NearestFeedforward, EnabledDomainIsExplicitAndRejectsNonfiniteOrChangedGains)
{
  EXPECT_NO_THROW(selected().validate());
  for (const auto mode : {ControlMode::Native, ControlMode::SharedReference}) {
    auto s = selected(); s.control_mode = mode;
    EXPECT_THROW(s.validate(), std::invalid_argument);
  }
  auto s = selected(); s.coupling_mode = CouplingMode::ALeadsB;
  EXPECT_THROW(s.validate(), std::invalid_argument);
  for (const double k : {499., 501., std::numeric_limits<double>::quiet_NaN()}) {
    s = selected(); s.stiffness = k;
    EXPECT_THROW(s.validate(), std::invalid_argument);
  }
  s = selected(); s.coupling_damping = .64;
  EXPECT_THROW(s.validate(), std::invalid_argument);
  s = selected(); s.local_damping = .005;
  EXPECT_THROW(s.validate(), std::invalid_argument);
  s = selected(); s.max_torque = .8;
  EXPECT_THROW(s.validate(), std::invalid_argument);
}

TEST(NearestFeedforward, KnownInteriorCodesRoundNativeFFInBothMotorDirections)
{
  const auto s = selected();
  for (const double direction : {-1., 1.}) {
    for (const unsigned code : {2047u, 2048u, 2800u}) {
      for (const double fraction : {.25, .75}) {
        std::array<AxisLimits, 2> limits;
        std::array<Sample, 2> latest;
        std::array<dm_motor::Command, 2> desired;
        for (size_t i = 0; i < 2; ++i) {
          limits[i].mapping = {12.5, 50, 10}; limits[i].direction = direction;
          // Exact velocity endpoint eliminates velocity-field quantization correction.
          latest[i] = {1., 0., -50 * direction, 0., 1};
          const double native_t = -10 + (code + fraction) * (20. / 4095.);
          desired[i] = {0., -50 * direction, 0., 0., direction * native_t};
        }
        const auto output = symmetric_targets(desired, latest, limits, s, 1.);
        const unsigned expected_code = code + (fraction > .5 ? 1 : 0);
        const std::array<uint8_t, 8> expected{{0x7f, 0xff, 0, 0, 0, 0x4c,
          static_cast<uint8_t>(0xc0 | (expected_code >> 8)), static_cast<uint8_t>(expected_code)}};
        for (size_t i = 0; i < 2; ++i) {
          const auto frame = wire(output.targets[i], limits[i]);
          EXPECT_EQ(frame.data, expected);
          const auto decoded = dm_motor::decode_mit(frame, limits[i].mapping);
          EXPECT_NEAR(output.estimated_torque[i], direction * decoded.t, 1e-12);
          EXPECT_LE(std::abs(direction * decoded.t - desired[i].t), 10. / 4095. + 1e-12);
        }
      }
    }
  }
}

TEST(NearestFeedforward, PairScalingAndFullBinReserveSurviveFinalShift)
{
  for (const double direction : {-1., 1.}) {
    for (const double cap : {1., 10.}) {
      for (const double error : {-.1, .1}) {
        auto on = selected(); auto off = on; off.nearest_feedforward = false;
        std::array<AxisLimits, 2> limits;
        for (size_t i = 0; i < 2; ++i) {
          limits[i].mapping = {12.5, 50, 10}; limits[i].direction = i ? -direction : direction;
          limits[i].command.t = cap;
        }
        const std::array<Sample, 2> latest{{{1., error, .21, 0., 1}, {1., 0., -.13, 0., 1}}};
        const std::array<dm_motor::Command, 2> desired{{
          {0., .03, 0., 0., .03}, {0., -.02, 0., 0., -.04}}};
        const auto a = symmetric_targets(desired, latest, limits, on, 1., {.3, -.3});
        const auto b = symmetric_targets(desired, latest, limits, off, 1., {.3, -.3});
        same_bits(a.coupling_scale, b.coupling_scale); same_bits(a.gain_scale, b.gain_scale);
        EXPECT_LT(a.coupling_scale, 1.);
        for (size_t i = 0; i < 2; ++i) {
          const auto decoded = dm_motor::decode_mit(wire(a.targets[i], limits[i]), limits[i].mapping);
          const double half_bin = limits[i].mapping.t / 4095.;
          EXPECT_LE(std::abs(a.targets[i].t), cap - half_bin + 1e-12);
          EXPECT_NEAR(a.estimated_torque[i], limits[i].direction *
            (decoded.kd * (decoded.v - limits[i].direction * latest[i].velocity) + decoded.t), 1e-12);
          same_bits(a.raw_torque[i], b.raw_torque[i]);
          same_bits(a.quantization_torque[i], b.quantization_torque[i]);
          same_bits(a.disturbance_torque[i], b.disturbance_torque[i]);
          same_bits(a.friction_torque[i], b.friction_torque[i]);
          same_bits(a.coupling_torque[i], b.coupling_torque[i]);
          same_bits(a.targets[i].p, b.targets[i].p); same_bits(a.targets[i].v, b.targets[i].v);
          same_bits(a.targets[i].kp, b.targets[i].kp); same_bits(a.targets[i].kd, b.targets[i].kd);
        }
      }
    }
  }
}

TEST(NearestFeedforward, RecoveryZeroStillUsesEncodingShiftNotAnInventedZeroTorqueCode)
{
  const auto s = selected();
  std::array<AxisLimits, 2> limits;
  limits[0].mapping = limits[1].mapping = {12.5, 50, 10};
  limits[1].direction = -1;
  const std::array<Sample, 2> latest{{{1., .01, 0., 0., 1}, {1., -.01, 0., 0., 1}}};
  const std::array<dm_motor::Command, 2> desired{};
  const auto a = symmetric_targets(desired, latest, limits, s, 0.);
  for (size_t i = 0; i < 2; ++i) {
    EXPECT_DOUBLE_EQ(a.targets[i].kd, 0.);
    EXPECT_DOUBLE_EQ(a.coupling_torque[i], 0.);
    EXPECT_DOUBLE_EQ(a.targets[i].t, limits[i].direction * (20. / 4095. / 2));
    const auto decoded = dm_motor::decode_mit(wire(a.targets[i], limits[i]), limits[i].mapping);
    EXPECT_NE(decoded.t, 0.);  // An even number of symmetric levels has no exact zero.
    EXPECT_NEAR(std::abs(decoded.t), 10. / 4095., 1e-12);
    EXPECT_DOUBLE_EQ(a.estimated_torque[i], limits[i].direction * decoded.t);
  }
}
