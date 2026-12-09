#include "dm_motor_control/core.hpp"

#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <stdexcept>
#include <gtest/gtest.h>

using namespace dm_motor;

namespace
{
std::array<uint8_t, 16> rx_packet(const Frame & f, uint8_t command = 0x11)
{
  std::array<uint8_t, 16> result{0xaa, command, 8};
  result[3] = f.id & 255;
  result[4] = f.id >> 8;
  std::copy(f.data.begin(), f.data.end(), result.begin() + 7);
  result[15] = 0x55;
  return result;
}

}

TEST(Protocol, GoldenMitBytesAndRoundTrip)
{
  auto f = mit_frame(7, {}, {});
  const std::array<uint8_t, 8> expected{0x7f, 0xff, 0x7f, 0xf0, 0, 0, 0x07, 0xff};
  EXPECT_EQ(f.id, 7);
  EXPECT_EQ(f.data, expected);
  const Command input{0.4, -0.7, 12.0, 1.0, 0.3};
  auto output = decode_mit(mit_frame(7, input, {}), {});
  EXPECT_NEAR(input.p, output.p, 25.0 / 65535);
  EXPECT_NEAR(input.v, output.v, 60.0 / 4095);
  EXPECT_NEAR(input.kp, output.kp, 500.0 / 4095);
  EXPECT_NEAR(input.kd, output.kd, 5.0 / 4095);
  EXPECT_NEAR(input.t, output.t, 20.0 / 4095);
}
TEST(Protocol, SmallPositiveMitKpQuantizesToZero)
{
  const Command input{0, 0, 0.01, 0.2, 0};
  const Mapping mapping{12.5, 50, 10};
  const std::array<uint8_t, 8> observed{0x7f, 0xff, 0x7f, 0xf0, 0x00, 0x0a, 0x37, 0xff};
  for (uint8_t id : {1, 2}) {
    const auto frame = mit_frame(id, input, mapping);
    EXPECT_EQ(frame.data, observed);
    const auto decoded = decode_mit(frame, mapping);
    EXPECT_DOUBLE_EQ(decoded.kp, 0);
    EXPECT_DOUBLE_EQ(decoded.kd, 163.0 * 5 / 4095);
  }
  for (double gain : {0.0, 0.01, 0.1, 0.1221}) {
    Command command;
    command.kp = gain;
    EXPECT_DOUBLE_EQ(decode_mit(mit_frame(1, command, mapping), mapping).kp, 0);
  }
  Command command;
  command.kp = 0.13;
  command.kd = 0.0001;
  const auto decoded = decode_mit(mit_frame(1, command, mapping), mapping);
  EXPECT_DOUBLE_EQ(decoded.kp, 500.0 / 4095);
  EXPECT_DOUBLE_EQ(decoded.kd, 0);
}
TEST(Protocol, FeedbackRoutingAndFaultCode)
{
  auto f = feedback_frame(7, 42, {0xb, 0.2, -0.5, 0.1, 60, 70}, {});
  auto fb = decode_feedback(f, 7, 42, {});
  ASSERT_TRUE(fb);
  EXPECT_EQ(fb->status, 0xb);
  EXPECT_EQ(fb->rotor, 70);
  EXPECT_NEAR(fb->p, 0.2, 25.0 / 65535);
  EXPECT_FALSE(decode_feedback(f, 8, 42, {}));
  EXPECT_FALSE(decode_feedback(f, 7, 43, {}));
}
TEST(Protocol, RejectsInvalidValuesButAllowsZeroDamping)
{
  Command c;
  c.p = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(validate_command(c, {}, {}), std::invalid_argument);
  c = {}; c.t = std::numeric_limits<double>::infinity();
  EXPECT_THROW(validate_command(c, {}, {}), std::invalid_argument);
  c = {}; c.v = 30.01;
  EXPECT_THROW(validate_command(c, {}, {}), std::invalid_argument);
  c = {}; c.kp = 1;
  EXPECT_NO_THROW(validate_command(c, {}, {}));
  c.kd = 0.0001;
  EXPECT_NO_THROW(validate_command(c, {}, {}));
  c.kd = 1;
  EXPECT_NO_THROW(validate_command(c, {}, {}));
}
TEST(Protocol, DefaultRangesFollowActualMappingAndAllowFullEndpoints)
{
  const Mapping mapping{12.5, 50, 10};
  const auto limits = resolve_limits(mapping, {});
  EXPECT_EQ(limits.p, 12.5);
  EXPECT_EQ(limits.v, 50);
  EXPECT_EQ(limits.t, 10);
  EXPECT_EQ(limits.kp, 500);
  EXPECT_EQ(limits.kd, 5);
  const Command commands[] = {{12.5, 50, 500, 1, -10}, {-12.5, -50, 0, 0, 10},
    {12.5, 50, 500, 0, 10}, {2, 4, 30, 0, 2}, {0, 0, 500, 1, 0}};
  for (const auto & command : commands) {
    ASSERT_NO_THROW(validate_command(command, mapping, {}));
    const auto decoded = decode_mit(mit_frame(7, command, mapping), mapping);
    EXPECT_NEAR(decoded.p, command.p, 25.0 / 65535);
    EXPECT_NEAR(decoded.v, command.v, 100.0 / 4095);
    EXPECT_NEAR(decoded.kp, command.kp, 500.0 / 4095);
    EXPECT_NEAR(decoded.kd, command.kd, 5.0 / 4095);
    EXPECT_NEAR(decoded.t, command.t, 20.0 / 4095);
  }
}
TEST(Protocol, ExplicitLowerLimitsRemainAvailable)
{
  const Limits limits{1, 1, 0.5, 20, 0.5};
  EXPECT_NO_THROW(validate_command({1, 1, 20, 0.5, 0.5}, {}, limits));
  EXPECT_THROW(validate_command({1.01, 0, 0, 0, 0}, {}, limits), std::invalid_argument);
  EXPECT_THROW(validate_command({0, 1.01, 0, 0, 0}, {}, limits), std::invalid_argument);
  EXPECT_THROW(validate_command({0, 0, 0, 0, 0.51}, {}, limits), std::invalid_argument);
  EXPECT_THROW(validate_command({0, 0, 20.01, 0, 0}, {}, limits), std::invalid_argument);
  EXPECT_THROW(validate_command({0, 0, 0, 0.51, 0}, {}, limits), std::invalid_argument);
  EXPECT_THROW(resolve_limits({}, {-1, 0, 0, 500, 1}), std::invalid_argument);
  EXPECT_THROW(resolve_limits({}, {0, 31, 0, 500, 1}), std::invalid_argument);
  EXPECT_THROW(resolve_limits({}, {0, 0, 0, 501, 1}), std::invalid_argument);
}
TEST(Protocol, FullDampingRangePreservesWireScale)
{
  const Command command{0, 0, 0, 1, 0};
  const auto frame = mit_frame(7, command, {});
  EXPECT_EQ((frame.data[5] << 4) | (frame.data[6] >> 4), 819);
  EXPECT_DOUBLE_EQ(decode_mit(frame, {}).kd, 1);
  EXPECT_DOUBLE_EQ(decode_mit(mit_frame(7, {0, 0, 0, 5, 0}, {}), {}).kd, 5);
  auto invalid = command;
  invalid.kd = std::nextafter(5.0, 6.0);
  EXPECT_THROW(mit_frame(7, invalid, {}), std::invalid_argument);
  EXPECT_THROW(validate_command(invalid, {}, {}), std::invalid_argument);
  EXPECT_THROW(resolve_limits({}, {0, 0, 0, 500, invalid.kd}), std::invalid_argument);
  Frame legacy;
  legacy.data.fill(0xff);
  EXPECT_DOUBLE_EQ(decode_mit(legacy, {}).kd, 5);
}
TEST(Protocol, UnsafeDampingAndSpecialCommandPrefixesAreRejected)
{
  const Mapping mapping{12.5, 50, 10};
  for (unsigned code = 4091; code <= 4095; ++code) {
    const double torque = code == 4095 ? mapping.t :
      std::nextafter(-mapping.t + code * (2 * mapping.t) / 4095,
        std::numeric_limits<double>::infinity());
    const Command command{mapping.p, mapping.v, 500, 5, torque};
    EXPECT_THROW(mit_frame(7, command, mapping), std::invalid_argument);
    EXPECT_THROW(validate_command(command, mapping, {}), std::invalid_argument);
  }
}
TEST(Serial, GoldenPacket)
{
  auto packet = serial_packet(special_frame(7, 0xfc));
  EXPECT_EQ(packet[0], 0x55);
  EXPECT_EQ(packet[1], 0xaa);
  EXPECT_EQ(packet[2], 30);
  EXPECT_EQ(packet[3], 3);
  EXPECT_EQ(packet[4], 1);
  EXPECT_EQ(packet[8], 10);
  EXPECT_EQ(packet[13], 7);
  EXPECT_EQ(packet[18], 8);
  EXPECT_EQ(packet[28], 0xfc);
  EXPECT_EQ(packet[29], 0);
}
TEST(Serial, FragmentationNoiseConcatenationAndFiltering)
{
  SerialParser parser;
  auto packet = rx_packet(feedback_frame(7, 0, {}, {}));
  const uint8_t noise[] = {1, 2, 3, 4};
  EXPECT_TRUE(parser.feed(noise, 4).empty());
  EXPECT_TRUE(parser.feed(packet.data(), 5).empty());
  auto frames = parser.feed(packet.data() + 5, 11);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].data[0] & 15, 7);
  std::vector<uint8_t> pair(packet.begin(), packet.end());
  pair.insert(pair.end(), packet.begin(), packet.end());
  EXPECT_EQ(parser.feed(pair.data(), pair.size()).size(), 2u);
  packet[2] = 0x48;
  EXPECT_TRUE(parser.feed(packet.data(), packet.size()).empty());
  packet[2] = 0x88;
  EXPECT_TRUE(parser.feed(packet.data(), packet.size()).empty());
  packet[2] = 7;
  EXPECT_TRUE(parser.feed(packet.data(), packet.size()).empty());
  packet = rx_packet({}, 0x12);
  EXPECT_TRUE(parser.feed(packet.data(), packet.size()).empty());
  packet = rx_packet({}, 0x02);
  EXPECT_THROW(parser.feed(packet.data(), packet.size()), std::runtime_error);
}
