#include "dm_motor_control/runtime.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <limits>
#include <set>
#include <gtest/gtest.h>

using namespace dm_motor;
namespace
{
uint32_t float_bits(float value)
{
  uint32_t raw;
  std::memcpy(&raw, &value, sizeof(raw));
  return raw;
}
bool is_disable(const Frame & frame)
{
  return frame.length == 8 && frame.data == special_frame(frame.id, 0xfd).data;
}
void expect_no_disable(const std::vector<Frame> & frames)
{
  EXPECT_FALSE(std::any_of(frames.begin(), frames.end(), is_disable));
}
void expect_mit_neutral(const std::vector<Frame> & frames, uint8_t id)
{
  const auto found = std::find_if(frames.rbegin(), frames.rend(), [id](const Frame & frame) {
    return frame.id == id && frame.length == 8 && !is_disable(frame);
  });
  ASSERT_NE(found, frames.rend());
  const auto command = decode_mit(*found, {});
  EXPECT_EQ(command.kp, 0); EXPECT_EQ(command.kd, 0);
  EXPECT_NEAR(command.t, 0, 20.0 / 4095);
}
std::vector<MotorConfig> configuration()
{
  MotorConfig a; a.name = "a";
  MotorConfig b; b.name = "b"; b.id = 2;
  return {a, b};
}
class RecordingTransport : public Transport
{
public:
  explicit RecordingTransport(const std::vector<MotorConfig> & c) : sim(c) {}
  bool maintenance_available() const override {return available;}
  bool activity_available() const override {return motion_available;}
  bool maintenance_blocked() const override {return !available;}
  void set_neutral_frame(const std::optional<Frame> & frame) override
  {neutral_bindings.push_back(frame);}
  bool prepare_maintenance() override {return reserved;}
  void send(const Frame & f) override
  {
    if (broken) {throw std::runtime_error("injected transport disconnect");}
    sent.push_back(f);
    if (f.id == 0x7ff && f.data[3] == 32) {
      if (f.data[2] == 0x55) {
        ++bandwidth_writes;
        if (ignore_bandwidth_write) {
          Frame echo = f; echo.id = 0; injected.push_back(echo); return;
        }
      } else if (f.data[2] == 0x33) {
        ++bandwidth_reads;
        if (drop_bandwidth_readback && bandwidth_writes) {return;}
        if (bandwidth_read_override) {
          Frame reply = f; reply.id = 0;
          for (unsigned j = 0; j < 4; ++j) {
            reply.data[4 + j] = (*bandwidth_read_override >> (8 * j)) & 255;
          }
          injected.push_back(reply); return;
        }
      }
    }
    if (f.id == 0x7ff && f.data[2] == 0x33 && f.data[3] == 80) {
      if (drop_position_read) {return;}
      if (position_raw_override) {
        Frame reply = f;
        reply.id = 0;
        for (unsigned j = 0; j < 4; ++j) {
          reply.data[4 + j] = (*position_raw_override >> (8 * j)) & 255;
        }
        injected.push_back(reply);
        return;
      }
    }
    if (ignore_write && f.id == 0x7ff && f.data[2] == 0x55) {
      Frame echo = f; echo.id = 0; injected.push_back(echo); return;
    }
    sim.send(f);
  }
  std::vector<Frame> receive() override
  {
    ++receives;
    if (broken || receive_broken) {throw std::runtime_error("injected transport disconnect");}
    auto result = sim.receive();
    result.insert(result.end(), injected.begin(), injected.end()); injected.clear();
    return result;
  }
  void initial_bandwidth(uint8_t id, float value, bool persisted = false)
  {
    Frame frame{0x7ff, {id, 0, 0x55, 32, 0, 0, 0, 0}};
    const auto raw = float_bits(value);
    for (unsigned j = 0; j < 4; ++j) {frame.data[4 + j] = (raw >> (8 * j)) & 255;}
    sim.send(frame);
    if (persisted) {sim.send({0x7ff, {id, 0, 0xaa, 1, 0, 0, 0, 0}});}
    sim.receive();  // Fixture preparation, before the production Bus owns transport.
  }
  SimBusTransport sim;
  bool ignore_write{false}, broken{false}, receive_broken{false};
  bool available{true}, reserved{true};
  bool motion_available{true};
  bool drop_position_read{false};
  std::optional<uint32_t> position_raw_override;
  bool ignore_bandwidth_write{false}, drop_bandwidth_readback{false};
  unsigned bandwidth_reads{0}, bandwidth_writes{0}, receives{0};
  std::optional<uint32_t> bandwidth_read_override;
  std::vector<Frame> sent, injected;
  std::vector<std::optional<Frame>> neutral_bindings;
};
class RuntimeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    auto t = std::make_unique<RecordingTransport>(configuration()); transport = t.get();
    bus = std::make_unique<Bus>(std::move(t), configuration(), true);
  }
  void step(unsigned count = 1)
  {
    for (unsigned i = 0; i < count; ++i) {now += 0.005; bus->tick(now);}
  }
  void ready()
  {
    for (unsigned i = 0; i < 200 && !bus->ready(); ++i) {step();}
    ASSERT_TRUE(bus->ready()) << bus->initialization_error();
    step(3);
  }
  RegisterOperation await(uint64_t id)
  {
    for (unsigned n = 0; n < 150 && bus->operation(id).state == OperationState::Pending; ++n) {step();}
    return bus->operation(id);
  }
  void enable(const std::string & name)
  {
    bus->enable(name, now); step();
    ASSERT_EQ(bus->snapshot(name, now).phase, Phase::Enabled);
  }
  std::unique_ptr<Bus> bus;
  RecordingTransport * transport{};
  double now{0};
};
}

TEST(RuntimeProtocol, CatalogExactlyMatchesPublishedItems)
{
  const auto & c = register_catalog();
  ASSERT_EQ(c.size(), 49u);
  std::vector<unsigned> ids;
  for (const auto & r : c) {ids.push_back(r.rid);}
  EXPECT_EQ(std::set<unsigned>(ids.begin(), ids.end()).size(), 49u);
  for (const auto & r : c) {
    const bool integer = (r.rid >= 7 && r.rid <= 10) ||
      (r.rid >= 13 && r.rid <= 16) || (r.rid >= 35 && r.rid <= 37);
    EXPECT_EQ(r.integer, integer) << unsigned(r.rid);
    EXPECT_EQ(r.writable, r.rid <= 10 || (r.rid >= 21 && r.rid <= 35));
  }
  EXPECT_EQ(c[37].name, "Boot_ver");
  EXPECT_FALSE(c[29].minimum);
  EXPECT_FALSE(c[29].maximum);
  EXPECT_FALSE(c[3].minimum_inclusive);
  EXPECT_FALSE(c[3].maximum_inclusive);
  const std::set<uint8_t> allowed_writes{24, 25, 26, 27, 28, 31, 32, 33, 34};
  for (const auto & r : c) {
    EXPECT_EQ(raw_register_write_allowed(r.rid), allowed_writes.count(r.rid) != 0) << unsigned(r.rid);
  }
}
TEST(RuntimeProtocol, FourModesUseGoldenBytesAndLengths)
{
  Target t; t.mode = Mode::PositionVelocity; t.position = 1.0; t.velocity_limit = 2.0;
  auto f = target_frame(2, t, {});
  EXPECT_EQ(f.id, 0x102); EXPECT_EQ(f.length, 8);
  EXPECT_EQ(f.data, (std::array<uint8_t, 8>{0, 0, 0x80, 0x3f, 0, 0, 0, 0x40}));
  t = {}; t.mode = Mode::Velocity; t.velocity = -1;
  f = target_frame(2, t, {});
  EXPECT_EQ(f.id, 0x202); EXPECT_EQ(f.length, 4);
  EXPECT_EQ(f.data, (std::array<uint8_t, 8>{0, 0, 0x80, 0xbf, 0, 0, 0, 0}));
  EXPECT_THROW(serial_packet(f), std::invalid_argument);
  t = {}; t.mode = Mode::PositionForce; t.position = 1;
  t.velocity_limit = 0.5; t.current_ratio = 0.1;
  f = target_frame(2, t, {});
  EXPECT_EQ(f.id, 0x302); EXPECT_EQ(f.length, 8);
  EXPECT_EQ(f.data, (std::array<uint8_t, 8>{0, 0, 0x80, 0x3f, 50, 0, 0xe8, 3}));
  EXPECT_EQ(target_frame(2, {}, {}).data, mit_frame(2, {}, {}).data);
  EXPECT_EQ(special_frame(control_id(2, Mode::PositionForce), 0xfd).id, 0x302);
}
TEST(RuntimeProtocol, RejectsInvalidModeSpecificTargets)
{
  Target t; t.mode = Mode::Velocity; t.velocity = 31;
  EXPECT_THROW(target_frame(1, t, {}), std::invalid_argument);
  t.velocity = 0; t.position = 1;
  EXPECT_THROW(target_frame(1, t, {}), std::invalid_argument);
  t = {}; t.mode = Mode::PositionVelocity; t.velocity_limit = -1;
  EXPECT_THROW(target_frame(1, t, {}), std::invalid_argument);
  t.velocity_limit = 1; t.kp = 1;
  EXPECT_THROW(target_frame(1, t, {}), std::invalid_argument);
  t = {}; t.mode = Mode::PositionForce; t.current_ratio = 1.001;
  EXPECT_THROW(target_frame(1, t, {}), std::invalid_argument);
  t.current_ratio = 0; t.velocity_limit = 101;
  EXPECT_THROW(target_frame(1, t, {12.5, 200, 10}), std::invalid_argument);
  t = {}; t.mode = Mode(5);
  EXPECT_THROW(target_frame(1, t, {}), std::invalid_argument);
  t = {}; t.current_ratio = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(target_frame(1, t, {}), std::invalid_argument);
  t = {}; t.kd = 1;
  EXPECT_NO_THROW(target_frame(1, t, {}));
  t.kd = std::nextafter(5.0, 6.0);
  EXPECT_THROW(target_frame(1, t, {}), std::invalid_argument);
}
TEST(RuntimeProtocol, FloatPositionModesSupportMultiTurnTargetsAndKeepExplicitLimits)
{
  for (Mode mode : {Mode::PositionVelocity, Mode::PositionForce}) {
    Target target;
    target.mode = mode;
    target.velocity_limit = 0.2;
    target.current_ratio = mode == Mode::PositionForce ? 0.1 : 0;
    for (double position : {-1885.0, 1885.0}) {
      target.position = position;
      const auto frame = target_frame(1, target, {});
      uint32_t raw = 0;
      for (unsigned j = 0; j < 4; ++j) {raw |= uint32_t(frame.data[j]) << (8 * j);}
      EXPECT_EQ(raw, float_bits(static_cast<float>(position)));
      EXPECT_THROW(target_frame(1, target, {}, {1, 0, 0, 500, 1}), std::invalid_argument);
    }
    target.position = std::nextafter(
      double(std::numeric_limits<float>::max()), std::numeric_limits<double>::infinity());
    EXPECT_THROW(target_frame(1, target, {}), std::invalid_argument);
  }
  Target mit;
  mit.position = 25;
  EXPECT_THROW(target_frame(1, mit, {}), std::invalid_argument);
}
TEST(RuntimeProtocol, LegacySerialCompatibilityPreservesAllFourModes)
{
  for (Mode mode : {Mode::Mit, Mode::PositionVelocity, Mode::Velocity, Mode::PositionForce}) {
    Target target; target.mode = mode;
    if (mode == Mode::Velocity) {target.velocity = -1;}
    else if (mode != Mode::Mit) {target.position = 1; target.velocity_limit = 0.5;}
    const auto native = target_frame(2, target, {});
    auto dirty = native;
    if (mode == Mode::Velocity) {
      std::fill(dirty.data.begin() + 4, dirty.data.end(), 0xab);
    }
    const auto padded = legacy_serial_frame(dirty);
    EXPECT_EQ(padded.id, native.id); EXPECT_EQ(padded.length, 8);
    const auto packet = serial_packet(padded);
    EXPECT_EQ(packet[13], native.id & 255); EXPECT_EQ(packet[14], native.id >> 8);
    EXPECT_EQ(packet[18], 8);
    EXPECT_TRUE(std::equal(native.data.begin(), native.data.begin() + native.length,
      packet.begin() + 21));
    if (mode == Mode::Velocity) {
      EXPECT_EQ(native.length, 4);  // Native CAN backends keep the true payload length.
      EXPECT_EQ(padded.data, (std::array<uint8_t, 8>{0, 0, 0x80, 0xbf, 0, 0, 0, 0}));
      EXPECT_TRUE(std::all_of(packet.begin() + 25, packet.begin() + 29,
        [](uint8_t b) {return b == 0;}));
    }
  }
  Frame short_read{0x7ff, {2, 0, 0x33, 60, 1, 2, 3, 4}};
  short_read.length = 4;
  EXPECT_EQ(legacy_serial_frame(short_read).data,
    (std::array<uint8_t, 8>{2, 0, 0x33, 60, 0, 0, 0, 0}));
  short_read.fd = true;
  EXPECT_THROW(legacy_serial_frame(short_read), std::invalid_argument);
  short_read.fd = false; short_read.length = 5;
  EXPECT_THROW(legacy_serial_frame(short_read), std::invalid_argument);
}
TEST_F(RuntimeTest, AsynchronousStartupConfirmsMappingsWatchdogAndDisabled)
{
  EXPECT_FALSE(bus->ready());
  EXPECT_THROW(bus->enable("a", now), std::runtime_error);
  ready();
  for (const auto & c : bus->configs()) {
    auto s = bus->snapshot(c.name, now);
    EXPECT_EQ(s.phase, Phase::Disabled); EXPECT_EQ(s.feedback.status, 0);
    EXPECT_GT(s.feedback_count, 0u);
    EXPECT_EQ(s.mapping.p, c.mapping.p);
    EXPECT_EQ(transport->sim.register_value(c.id, 9), 4000u);
  }
  EXPECT_TRUE(std::none_of(transport->sent.begin(), transport->sent.end(),
    [](const Frame & f) {return f.id != 0x7ff && f.data[7] == 0xfc;}));
}
TEST_F(RuntimeTest, FeedbackObserverPreservesEveryFrameInOneReceiveBatch)
{
  ready();
  const auto before = bus->snapshot("a", now).feedback_count;
  std::vector<uint64_t> counts;
  bus->set_feedback_callback([&](const std::string & name, const MotorSnapshot & sample, double received) {
    if (name == "a") {
      counts.push_back(sample.feedback_count);
      EXPECT_LE(received, now);
    }
  });
  for (unsigned i = 0; i < 10; ++i) {transport->sim.send(query_frame(1));}
  step();
  ASSERT_GE(counts.size(), 10u);
  EXPECT_EQ(counts.size(), bus->snapshot("a", now).feedback_count - before);
  for (size_t i = 0; i < counts.size(); ++i) {EXPECT_EQ(counts[i], before + i + 1);}
}
TEST_F(RuntimeTest, PollFeedbackPublishesEveryFreshSampleWithoutSendingTargetsOrQueries)
{
  ready(); enable("a");
  transport->receive(); transport->sent.clear();
  const auto before = bus->snapshot("a", now).feedback_count;
  std::vector<uint64_t> counts;
  std::vector<double> times;
  bus->set_feedback_callback([&](const std::string & name, const MotorSnapshot & sample, double received) {
    ASSERT_EQ(name, "a");
    counts.push_back(sample.feedback_count); times.push_back(received);
  });
  for (unsigned i = 1; i <= 3; ++i) {
    auto frame = feedback_frame(1, 0, {1, i * 0.001, 0, 0, 28, 29}, {});
    frame.received_steady = static_cast<uint64_t>(std::llround((now + i * 0.0001) * 1e9));
    transport->injected.push_back(frame);
  }
  now += 0.001;
  bus->poll_feedback(now);
  ASSERT_EQ(counts.size(), 3u);
  for (size_t i = 0; i < counts.size(); ++i) {
    EXPECT_EQ(counts[i], before + i + 1);
    EXPECT_NEAR(times[i], now - 0.001 + (i + 1) * 0.0001, 1e-9);
  }
  EXPECT_EQ(bus->snapshot("a", now).feedback_count, before + 3);
  EXPECT_NEAR(bus->snapshot("a", now).feedback_age, 0.0007, 1e-9);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Enabled);
  EXPECT_TRUE(transport->sent.empty());
  bus->poll_feedback(now);  // An empty drain never replays callbacks.
  EXPECT_EQ(counts.size(), 3u);
  EXPECT_TRUE(transport->sent.empty());
}
TEST_F(RuntimeTest, PollFeedbackDoesNotDrainOrInitializeDuringStartup)
{
  transport->injected.push_back(feedback_frame(1, 0, {0, 0, 0, 0, 28, 29}, {}));
  const auto receives = transport->receives;
  now = 0.01; bus->poll_feedback(now);
  EXPECT_EQ(transport->receives, receives);
  EXPECT_EQ(bus->snapshot("a", now).feedback_count, 0u);
  EXPECT_FALSE(bus->ready());
  EXPECT_TRUE(transport->sent.empty());
  step();
  EXPECT_GT(transport->receives, receives);
  EXPECT_GT(bus->snapshot("a", now).feedback_count, 0u);
}
TEST_F(RuntimeTest, PollFeedbackLeavesPendingReadAndRepliesEntirelyOnTick)
{
  ready();
  const auto id = bus->read_register("a", 60, now);
  const auto receives = transport->receives;
  const auto count = bus->snapshot("a", now).feedback_count;
  transport->sent.clear();
  now += 0.001; bus->poll_feedback(now);
  EXPECT_EQ(transport->receives, receives);
  EXPECT_EQ(bus->snapshot("a", now).feedback_count, count);
  EXPECT_EQ(bus->operation(id).state, OperationState::Pending);
  EXPECT_TRUE(transport->sent.empty());
  step();  // Only tick dispatches the read; its reply is now queued in transport.
  ASSERT_EQ(bus->operation(id).state, OperationState::Pending);
  const auto dispatched_receives = transport->receives;
  transport->sent.clear();
  now += 0.001; bus->poll_feedback(now);
  EXPECT_EQ(transport->receives, dispatched_receives);
  EXPECT_EQ(bus->operation(id).state, OperationState::Pending);
  EXPECT_TRUE(transport->sent.empty());
  step();
  EXPECT_EQ(bus->operation(id).state, OperationState::Confirmed);
}
TEST_F(RuntimeTest, PollFeedbackCannotAdvanceModeWriteReadbackOrAutoEnable)
{
  ready();
  const auto id = bus->set_mode("a", Mode::Velocity, now);
  step();  // Dispatch write, but do not consume its echo or issue readback.
  ASSERT_EQ(bus->operation(id).state, OperationState::Pending);
  const auto receives = transport->receives;
  transport->sent.clear();
  now += 0.02; bus->poll_feedback(now);
  EXPECT_EQ(transport->receives, receives);
  EXPECT_TRUE(transport->sent.empty());
  EXPECT_EQ(bus->operation(id).state, OperationState::Pending);
  EXPECT_EQ(bus->snapshot("a", now).mode, Mode::Mit);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Disabled);
  EXPECT_EQ(await(id).state, OperationState::Confirmed);
  EXPECT_EQ(bus->snapshot("a", now).mode, Mode::Velocity);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Disabled);
  EXPECT_FALSE(std::any_of(transport->sent.begin(), transport->sent.end(), [](const Frame & f) {
    return f.data[7] == 0xfc && std::all_of(f.data.begin(), f.data.begin() + 7,
      [](uint8_t b) {return b == 0xff;});
  }));
}
TEST_F(RuntimeTest, PollFeedbackCannotRefreshPublisherDeadlineOrRunPeriodicSafety)
{
  ready(); enable("a");
  Target target; target.torque = 0.1;
  bus->command("a", target, now);
  transport->receive(); transport->sent.clear();
  for (unsigned i = 0; i < 26; ++i) {
    transport->injected.push_back(feedback_frame(1, 0, {1, 0, 0, 0, 28, 29}, {}));
    now += 0.01; bus->poll_feedback(now);
  }
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Enabled);
  EXPECT_TRUE(transport->sent.empty());
  step();
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Enabled);
  EXPECT_TRUE(bus->snapshot("a", now).output_inhibited);
  EXPECT_EQ(bus->snapshot("a", now).error, "command publisher timeout");
  expect_no_disable(transport->sent);
  expect_mit_neutral(transport->sent, 1);
}
TEST_F(RuntimeTest, PollFeedbackReportsDeviceFaultWithoutHostDisable)
{
  ready(); enable("a");
  transport->receive(); transport->sent.clear();
  transport->sim.inject_fault(1, 0xb);
  now += 0.001; bus->poll_feedback(now);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Fault);
  EXPECT_TRUE(bus->snapshot("a", now).device_fault);
  EXPECT_FALSE(bus->snapshot("a", now).host_fault);
  EXPECT_TRUE(transport->sent.empty());
  now += 0.06; bus->poll_feedback(now);
  step(); expect_no_disable(transport->sent);
  EXPECT_THROW(bus->command("a", {}, now), std::runtime_error);
}

TEST_F(RuntimeTest, PollFeedbackUnexpectedEnableIsObservedAndNeutralized)
{
  ready(); transport->receive(); transport->sent.clear();
  transport->injected.push_back(feedback_frame(1, 0, {1, 0, 0, 0, 28, 29}, {}));
  now += 0.001; bus->poll_feedback(now);
  EXPECT_FALSE(bus->snapshot("a", now).host_fault);
  EXPECT_TRUE(bus->snapshot("a", now).output_inhibited);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Enabled);
  EXPECT_EQ(bus->snapshot("a", now).error, "unexpected external enable; neutral output");
  step(); expect_no_disable(transport->sent); expect_mit_neutral(transport->sent, 1);
  EXPECT_FALSE(std::any_of(transport->sent.begin(), transport->sent.end(), [](const Frame & frame) {
    return frame.length == 8 && frame.data == special_frame(frame.id, 0xfc).data;
  }));
}

TEST_F(RuntimeTest, PollFeedbackOutOfOrderAcquisitionInvalidatesPositionAndNeutralizes)
{
  ready(); enable("a");
  transport->receive(); transport->sent.clear();
  auto frame = feedback_frame(1, 0, {1, 0, 0, 0, 28, 29}, {});
  frame.received_steady = static_cast<uint64_t>(std::llround((now - 0.001) * 1e9));
  transport->injected.push_back(frame);
  now += 0.001; bus->poll_feedback(now);
  EXPECT_FALSE(bus->snapshot("a", now).host_fault);
  EXPECT_TRUE(bus->snapshot("a", now).output_inhibited);
  EXPECT_FALSE(bus->snapshot("a", now).absolute_position_valid);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Enabled);
  step(); expect_no_disable(transport->sent); expect_mit_neutral(transport->sent, 1);
  EXPECT_THROW(bus->command("a", {}, now), std::runtime_error);
}

TEST_F(RuntimeTest, PollFeedbackLatchesIoFailureWithoutInventingDisable)
{
  ready(); enable("a");
  transport->sent.clear(); transport->broken = true;
  now += 0.001; bus->poll_feedback(now);
  EXPECT_FALSE(bus->ready());
  EXPECT_TRUE(bus->snapshot("a", now).output_inhibited);
  EXPECT_TRUE(bus->snapshot("b", now).output_inhibited);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Enabled);
  EXPECT_EQ(bus->snapshot("b", now).phase, Phase::Disabled);
  transport->broken = false;
  transport->receive(); transport->sent.clear();
  const auto before = bus->snapshot("a", now).feedback_count;
  unsigned callbacks = 0;
  bus->set_feedback_callback([&](const std::string &, const MotorSnapshot &, double) {++callbacks;});
  transport->injected.push_back(feedback_frame(1, 0, {0, 0, 0, 0, 28, 29}, {}));
  now += 0.001; bus->poll_feedback(now);
  EXPECT_EQ(callbacks, 1u);
  EXPECT_EQ(bus->snapshot("a", now).feedback_count, before + 1);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Disabled);
  EXPECT_FALSE(bus->ready());
  expect_no_disable(transport->sent);
  EXPECT_THROW(bus->enable("a", now), std::runtime_error);
  EXPECT_THROW(bus->command("a", {}, now), std::runtime_error);
}

TEST_F(RuntimeTest, PollFeedbackReceiveFailureSendsOnlyConfirmedModeNeutral)
{
  ready(); enable("a"); transport->receive(); transport->sent.clear();
  transport->receive_broken = true;
  now += 0.001; bus->poll_feedback(now);
  EXPECT_FALSE(bus->ready());
  ASSERT_EQ(transport->sent.size(), 2u);
  expect_no_disable(transport->sent);
  expect_mit_neutral(transport->sent, 1); expect_mit_neutral(transport->sent, 2);
  for (const auto & frame : transport->sent) {EXPECT_LT(frame.id, 0x100);}
}

TEST(RuntimePollClock, PollAndTickShareMonotonicClockEvenWhenPollIsGated)
{
  for (unsigned scenario = 0; scenario < 3; ++scenario) {
    Bus local(make_sim_transport(configuration()), configuration(), true);
    if (scenario == 0) {local.tick(1.0); local.poll_feedback(0.999);}
    else if (scenario == 1) {local.poll_feedback(1.0); local.tick(0.999);}
    else {local.poll_feedback(1.0); local.poll_feedback(0.999);}
    EXPECT_FALSE(local.ready());
    EXPECT_EQ(local.snapshot("a", 1).phase, Phase::Disabled);
    EXPECT_TRUE(local.snapshot("a", 1).output_inhibited);
    EXPECT_EQ(local.snapshot("a", 1).error, "invalid or non-monotonic bus clock");
  }
  for (double invalid : {-0.001, std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()})
  {
    Bus local(make_sim_transport(configuration()), configuration(), true);
    local.poll_feedback(invalid);
    EXPECT_EQ(local.snapshot("a", 1).error, "invalid or non-monotonic bus clock");
  }
}
TEST_F(RuntimeTest, FeedbackQueueDelayDoesNotRefreshAcquisitionTimeOrWatchdog)
{
  ready(); enable("a");
  transport->receive();
  transport->sim.drop_replies(true);
  const auto state = bus->snapshot("a", now);
  auto frame = feedback_frame(1, 0, state.feedback, state.mapping);
  frame.received_steady = static_cast<uint64_t>(std::llround((now + 0.005) * 1e9));
  transport->injected.push_back(frame);
  now += 0.095;
  bus->tick(now);
  EXPECT_NEAR(bus->snapshot("a", now).feedback_age, 0.09, 1e-8);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Enabled);
  now += 0.02;
  bus->tick(now);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Enabled);
  EXPECT_TRUE(bus->snapshot("a", now).output_inhibited);
  EXPECT_EQ(bus->snapshot("a", now).error, "feedback timeout");
  expect_no_disable(transport->sent);
  expect_mit_neutral(transport->sent, 1);
}
TEST_F(RuntimeTest, FeedbackAcquiredDuringCurrentCycleIsNotFalselyStale)
{
  ready(); enable("a");
  transport->receive();
  transport->sim.drop_replies(true);
  const auto state = bus->snapshot("a", now);
  auto frame = feedback_frame(1, 0, state.feedback, state.mapping);
  frame.received_steady = static_cast<uint64_t>(std::llround((now + 0.006) * 1e9));
  transport->injected.push_back(frame);
  step();
  EXPECT_DOUBLE_EQ(bus->snapshot("a", now).feedback_age, 0);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Enabled);
}
TEST_F(RuntimeTest, MultiMotorLatestTargetsAndIndependentStop)
{
  ready(); enable("a"); enable("b");
  Target a; a.torque = 0.5; Target b; b.torque = -0.4;
  bus->command("a", a, now); bus->command("b", b, now);
  a.torque = 0.2; bus->command("a", a, now);
  transport->sent.clear(); step(2);
  ASSERT_GE(transport->sent.size(), 4u);
  EXPECT_EQ(transport->sent[0].id, 1); EXPECT_EQ(transport->sent[1].id, 2);
  EXPECT_NEAR(decode_mit(transport->sent[0], {}).t, 0.2, 0.006);
  bus->disable("a", now); step();
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Disabled);
  EXPECT_EQ(bus->snapshot("b", now).phase, Phase::Enabled);
}
TEST_F(RuntimeTest, ExplicitStartupModeConfigurationEnablesMultiTurnTargetsWithoutAutoEnable)
{
  auto desired = configuration();
  for (auto & config : desired) {
    config.mode = Mode::PositionVelocity;
    config.configure_mode_on_startup = true;
  }
  auto remote = std::make_unique<RecordingTransport>(configuration());
  transport = remote.get();
  bus = std::make_unique<Bus>(std::move(remote), desired, true);
  for (unsigned i = 0; i < 500 && !bus->ready(); ++i) {step();}
  ASSERT_TRUE(bus->ready()) << bus->initialization_error();
  for (const auto & config : desired) {
    EXPECT_EQ(transport->sim.register_value(config.id, 10), 2u);
    EXPECT_EQ(bus->snapshot(config.name, now).phase, Phase::Disabled);
    EXPECT_EQ(bus->snapshot(config.name, now).feedback.status, 0);
  }
  EXPECT_TRUE(std::none_of(transport->sent.begin(), transport->sent.end(), [](const Frame & frame) {
    return (frame.id != 0x7ff && frame.data[7] == 0xfc) ||
      (frame.id == 0x7ff && frame.data[2] == 0xaa);
  }));
  enable("a");
  for (const double position : {8 * std::acos(-1.0), -8 * std::acos(-1.0)}) {
    Target target; target.mode = Mode::PositionVelocity;
    target.position = position; target.velocity_limit = 10;
    for (unsigned i = 0; i < 1200; ++i) {
      bus->command("a", target, now); step();
    }
    EXPECT_NEAR(bus->snapshot("a", now).absolute_position, position, 0.02);
    EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Enabled);
  }
}

TEST_F(RuntimeTest, StartupModeWriteRequiresIndependentReadback)
{
  auto desired = configuration();
  desired[0].mode = Mode::PositionVelocity;
  desired[0].configure_mode_on_startup = true;
  auto remote = std::make_unique<RecordingTransport>(configuration());
  transport = remote.get(); transport->ignore_write = true;
  bus = std::make_unique<Bus>(std::move(remote), desired, true);
  step(500);
  EXPECT_FALSE(bus->ready());
  EXPECT_FALSE(bus->initialization_error().empty());
  EXPECT_EQ(transport->sim.register_value(1, 10), 1u);
  EXPECT_TRUE(std::none_of(transport->sent.begin(), transport->sent.end(), [](const Frame & frame) {
    return frame.id != 0x7ff && frame.data[7] == 0xfc;
  }));
}

TEST_F(RuntimeTest, StartupModeConfigurationNeverWritesWhileMotorIsEnabled)
{
  auto desired = configuration();
  desired[0].mode = Mode::PositionVelocity;
  desired[0].configure_mode_on_startup = true;
  auto remote = std::make_unique<RecordingTransport>(configuration());
  transport = remote.get();
  transport->sim.send(special_frame(1, 0xfc));
  bus = std::make_unique<Bus>(std::move(remote), desired, true);
  step(500);
  EXPECT_FALSE(bus->ready());
  EXPECT_TRUE(std::none_of(transport->sent.begin(), transport->sent.end(), [](const Frame & frame) {
    return frame.id == 0x7ff && frame.data[2] == 0x55 && frame.data[3] == 10;
  }));
}

TEST_F(RuntimeTest, DefaultStartupLeavesVelocityBandwidthCompletelyUntouched)
{
  transport->initial_bandwidth(1, 40);
  transport->initial_bandwidth(2, 80);
  ready();
  EXPECT_EQ(transport->bandwidth_reads, 0u);
  EXPECT_EQ(transport->bandwidth_writes, 0u);
  EXPECT_EQ(transport->sim.register_value(1, 32), float_bits(40));
  EXPECT_EQ(transport->sim.register_value(2, 32), float_bits(80));
}

TEST_F(RuntimeTest, StartupBandwidthAlreadyMatchedReadsWithoutWriting)
{
  auto desired = configuration();
  for (auto & c : desired) {c.startup_velocity_bandwidth = 100;}
  auto remote = std::make_unique<RecordingTransport>(configuration()); transport = remote.get();
  bus = std::make_unique<Bus>(std::move(remote), desired, true);
  ready();
  EXPECT_EQ(transport->bandwidth_reads, 2u);
  EXPECT_EQ(transport->bandwidth_writes, 0u);
}

TEST_F(RuntimeTest, StartupBandwidthReadsWritesAndIndependentlyConfirmsRamWithoutEnableOrSave)
{
  auto desired = configuration();
  for (auto & c : desired) {c.startup_velocity_bandwidth = 100;}
  auto remote = std::make_unique<RecordingTransport>(configuration()); transport = remote.get();
  transport->initial_bandwidth(1, 40, true);
  transport->initial_bandwidth(2, 80, true);
  transport->sim.set_position(1, 7.5); transport->sim.set_position(2, -8.5);
  bus = std::make_unique<Bus>(std::move(remote), desired, true);
  ready();
  EXPECT_EQ(transport->bandwidth_reads, 4u);
  EXPECT_EQ(transport->bandwidth_writes, 2u);
  for (const auto & c : desired) {
    std::vector<uint8_t> sequence;
    for (const auto & frame : transport->sent) {
      if (frame.id == 0x7ff && frame.data[0] == c.id && frame.data[3] == 32) {
        sequence.push_back(frame.data[2]);
      }
    }
    EXPECT_EQ(sequence, (std::vector<uint8_t>{0x33, 0x55, 0x33}));
    EXPECT_EQ(transport->sim.register_value(c.id, 32), float_bits(100));
    EXPECT_EQ(bus->snapshot(c.name, now).feedback.status, 0);
  }
  EXPECT_NEAR(bus->snapshot("a", now).absolute_position, 7.5, 0.001);
  EXPECT_NEAR(bus->snapshot("b", now).absolute_position, -8.5, 0.001);
  EXPECT_TRUE(std::none_of(transport->sent.begin(), transport->sent.end(), [](const Frame & frame) {
    return (frame.id == 0x7ff && frame.data[2] == 0xaa) ||
      (frame.id != 0x7ff && (frame.data[7] == 0xfc || frame.data[7] == 0xfe || frame.data[7] == 0xfb));
  }));
  bus->disable("a", now); bus->disable("b", now); step(10);
  EXPECT_EQ(transport->bandwidth_writes, 2u);  // STOP does not restore this profile's RAM setting.
  EXPECT_EQ(transport->sim.register_value(1, 32), float_bits(100));
  transport->sim.power_cycle(1); transport->sim.power_cycle(2);
  EXPECT_EQ(transport->sim.register_value(1, 32), float_bits(40));
  EXPECT_EQ(transport->sim.register_value(2, 32), float_bits(80));
}

TEST_F(RuntimeTest, StartupBandwidthWriteEchoOrDifferentReadbackCannotMakeReadyOrRetry)
{
  auto desired = configuration(); desired[0].startup_velocity_bandwidth = 100;
  auto remote = std::make_unique<RecordingTransport>(configuration()); transport = remote.get();
  transport->initial_bandwidth(1, 40); transport->ignore_bandwidth_write = true;
  bus = std::make_unique<Bus>(std::move(remote), desired, true);
  step(300);
  EXPECT_FALSE(bus->ready());
  EXPECT_NE(bus->initialization_error().find("readback differs"), std::string::npos);
  EXPECT_EQ(transport->bandwidth_writes, 1u);
  EXPECT_EQ(transport->bandwidth_reads, 2u);
  EXPECT_EQ(transport->sim.register_value(1, 32), float_bits(40));
  EXPECT_THROW(bus->enable("a", now), std::runtime_error);
  EXPECT_TRUE(std::all_of(desired.begin(), desired.end(), [&](const MotorConfig & c) {
    return bus->snapshot(c.name, now).output_inhibited && bus->snapshot(c.name, now).feedback.status == 0;
  }));
}

TEST_F(RuntimeTest, StartupBandwidthLostReadbackIsUnknownWithoutAutomaticRewrite)
{
  auto desired = configuration(); desired[0].startup_velocity_bandwidth = 100;
  auto remote = std::make_unique<RecordingTransport>(configuration()); transport = remote.get();
  transport->initial_bandwidth(1, 40); transport->drop_bandwidth_readback = true;
  bus = std::make_unique<Bus>(std::move(remote), desired, true);
  step(300);
  EXPECT_FALSE(bus->ready());
  EXPECT_NE(bus->initialization_error().find("outcome unknown"), std::string::npos);
  EXPECT_NE(bus->initialization_error().find("register=32"), std::string::npos);
  EXPECT_EQ(transport->bandwidth_writes, 1u);
  EXPECT_EQ(transport->sim.register_value(1, 32), float_bits(100));
  EXPECT_THROW(bus->enable("a", now), std::runtime_error);
}

TEST_F(RuntimeTest, StartupBandwidthRechecksDisabledStateAtActualWriteDispatch)
{
  auto desired = configuration(); desired[0].startup_velocity_bandwidth = 100;
  auto remote = std::make_unique<RecordingTransport>(configuration()); transport = remote.get();
  transport->initial_bandwidth(1, 40);
  bus = std::make_unique<Bus>(std::move(remote), desired, true);
  for (unsigned i = 0; i < 200 && transport->bandwidth_reads == 0; ++i) {step();}
  ASSERT_EQ(transport->bandwidth_reads, 1u);
  // An external source changes device state after the first read was sent.
  transport->sim.send(special_frame(1, 0xfc));
  transport->sim.send(query_frame(1));
  step(150);
  EXPECT_FALSE(bus->ready());
  EXPECT_EQ(transport->bandwidth_writes, 0u);
  EXPECT_EQ(transport->sim.register_value(1, 32), float_bits(40));
  EXPECT_NE(bus->initialization_error().find("disabled maintenance precondition changed"), std::string::npos);
}

TEST_F(RuntimeTest, StartupBandwidthWaitsForReservationAndRejectsStaleWritePrecondition)
{
  auto desired = configuration(); desired[0].startup_velocity_bandwidth = 100;
  auto remote = std::make_unique<RecordingTransport>(configuration()); transport = remote.get();
  transport->initial_bandwidth(1, 40);
  bus = std::make_unique<Bus>(std::move(remote), desired, true);
  for (unsigned i = 0; i < 200 && transport->bandwidth_reads == 0; ++i) {step();}
  ASSERT_EQ(transport->bandwidth_reads, 1u);
  transport->reserved = false; transport->sim.drop_replies(true);
  step(30);
  EXPECT_EQ(transport->bandwidth_writes, 0u);
  EXPECT_FALSE(bus->ready());
  transport->reserved = true;
  step(150);
  EXPECT_EQ(transport->bandwidth_writes, 0u);
  EXPECT_FALSE(bus->ready());
  EXPECT_NE(bus->initialization_error().find("disabled maintenance precondition changed"), std::string::npos);
}

TEST_F(RuntimeTest, StartupBandwidthRejectsInvalidDeviceValueBeforeWriting)
{
  for (const auto value : {0.0f, 500.0f, std::numeric_limits<float>::quiet_NaN()}) {
    auto desired = configuration(); desired[0].startup_velocity_bandwidth = 100;
    auto remote = std::make_unique<RecordingTransport>(configuration()); transport = remote.get();
    transport->bandwidth_read_override = float_bits(value);
    bus = std::make_unique<Bus>(std::move(remote), desired, true); now = 0;
    step(200);
    EXPECT_FALSE(bus->ready());
    EXPECT_EQ(transport->bandwidth_writes, 0u);
    EXPECT_NE(bus->initialization_error().find("startup V_BW readback"), std::string::npos);
  }
}

TEST(RuntimeInitialization, RejectsInvalidStartupBandwidthBeforeAnyIo)
{
  for (const auto value : {-1.0, 500.0, 501.0, std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(), std::numeric_limits<double>::denorm_min(),
      std::nextafter(500.0, 0.0)})
  {
    auto c = configuration(); c[0].startup_velocity_bandwidth = value;
    EXPECT_THROW(Bus(make_sim_transport(configuration()), c, true), std::invalid_argument) << value;
  }
}
TEST_F(RuntimeTest, StartupAnchorsEachMotorOnceAtMultiTurnPosition)
{
  transport->sim.set_position(1, 1884.98);
  transport->sim.set_position(2, -50.0);
  ready();
  for (const auto & config : bus->configs()) {
    const auto state = bus->snapshot(config.name, now);
    EXPECT_TRUE(state.absolute_position_valid);
    EXPECT_NEAR(state.absolute_position, config.id == 1 ? 1884.98 : -50.0, 0.001);
    EXPECT_EQ(state.position_wraps, 0);
    EXPECT_LE(std::abs(state.feedback.p), state.mapping.p);
  }
  step(50);
  for (uint8_t id : {1, 2}) {
    EXPECT_EQ(std::count_if(transport->sent.begin(), transport->sent.end(),
      [id](const Frame & f) {
        return f.id == 0x7ff && f.data[0] == id && f.data[2] == 0x33 && f.data[3] == 80;
      }), 1);
  }
}
TEST_F(RuntimeTest, StartupPositionAnchorWaitsForBusMaintenanceToFinish)
{
  transport->motion_available = false;
  step(150);
  EXPECT_FALSE(bus->ready());
  EXPECT_TRUE(bus->initialization_error().empty());
  EXPECT_FALSE(bus->snapshot("a", now).absolute_position_valid);
  const auto position_reads = [&]() {
      return std::count_if(transport->sent.begin(), transport->sent.end(), [](const Frame & f) {
        return f.id == 0x7ff && f.data[2] == 0x33 && f.data[3] == 80;
      });
    };
  EXPECT_EQ(position_reads(), 0);
  transport->motion_available = true;
  step(10);
  EXPECT_EQ(position_reads(), 0);
  transport->motion_available = false;
  step(10);
  transport->motion_available = true;
  step(10);
  EXPECT_EQ(position_reads(), 0);
  ready();
  EXPECT_TRUE(bus->snapshot("a", now).absolute_position_valid);
  EXPECT_TRUE(bus->snapshot("b", now).absolute_position_valid);
  EXPECT_EQ(position_reads(), 2);
}
TEST_F(RuntimeTest, SoftwarePositionTracksThreeHundredTurnsAndReverseWithoutApiCorrection)
{
  transport->sim.set_position(1, 0.02);
  ready();
  const double start = bus->snapshot("a", now).absolute_position;
  for (unsigned direction : {0, 1}) {
    for (unsigned j = 1; j <= 3000; ++j) {
      const double turns = direction == 0 ? j / 10.0 : 300 - j / 10.0;
      transport->sim.set_position(1, 0.02 + turns * 2 * std::acos(-1.0));
      step(2);
      const auto state = bus->snapshot("a", now);
      ASSERT_TRUE(state.absolute_position_valid) << state.error;
      ASSERT_NEAR(state.absolute_position, 0.02 + turns * 2 * std::acos(-1.0), 0.001);
    }
    EXPECT_EQ(bus->snapshot("a", now).position_wraps, direction == 0 ? 75 : 0);
  }
  EXPECT_NEAR(bus->snapshot("a", now).absolute_position, start, 0.001);
  EXPECT_EQ(std::count_if(transport->sent.begin(), transport->sent.end(), [](const Frame & f) {
    return f.id == 0x7ff && f.data[0] == 1 && f.data[2] == 0x33 && f.data[3] == 80;
  }), 1);
}
TEST_F(RuntimeTest, MissingOrNonfinitePositionAnchorPreventsReadiness)
{
  transport->drop_position_read = true;
  step(300);
  EXPECT_FALSE(bus->ready());
  EXPECT_FALSE(bus->snapshot("a", now).absolute_position_valid);
  EXPECT_NE(bus->initialization_error().find("register=80"), std::string::npos);
}
TEST_F(RuntimeTest, NonfinitePositionAnchorIsExplicitStartupFailure)
{
  transport->position_raw_override = float_bits(std::numeric_limits<float>::quiet_NaN());
  step(200);
  EXPECT_FALSE(bus->ready());
  EXPECT_NE(bus->initialization_error().find("p_m position is not finite"), std::string::npos);
}
TEST_F(RuntimeTest, InconsistentPositionAnchorIsExplicitStartupFailure)
{
  transport->position_raw_override = float_bits(5);
  step(200);
  EXPECT_FALSE(bus->ready());
  EXPECT_NE(bus->initialization_error().find("differs from compact"), std::string::npos);
}
TEST_F(RuntimeTest, LongFeedbackGapInvalidatesAbsolutePositionAndCannotResetIt)
{
  ready();
  transport->sim.receive();
  transport->sim.drop_replies(true);
  step(100);
  EXPECT_FALSE(bus->snapshot("a", now).absolute_position_valid);
  transport->sim.drop_replies(false);
  step(3);
  const auto state = bus->snapshot("a", now);
  EXPECT_EQ(state.phase, Phase::Disabled);
  EXPECT_TRUE(state.output_inhibited);
  EXPECT_FALSE(state.absolute_position_valid);
  EXPECT_NE(state.error.find("absolute position ambiguous"), std::string::npos);
  EXPECT_THROW(bus->reset("a", now), std::runtime_error);
  EXPECT_THROW(bus->enable("a", now), std::runtime_error);
}
TEST_F(RuntimeTest, ConfirmedDeviceZeroReanchorsSoftwareWithoutReadingRegisterAgain)
{
  transport->sim.set_position(1, 50);
  ready();
  EXPECT_NEAR(bus->snapshot("a", now).absolute_position, 50, 0.001);
  EXPECT_EQ(await(bus->set_device_zero("a", now)).state, OperationState::Confirmed);
  step(3);
  const auto state = bus->snapshot("a", now);
  EXPECT_TRUE(state.absolute_position_valid);
  EXPECT_NEAR(state.absolute_position, 0, 0.001);
  EXPECT_EQ(state.position_wraps, 0);
}
TEST_F(RuntimeTest, PositionModeEnableUsesFullContinuousNeutralPosition)
{
  auto config = configuration();
  config[0].mode = Mode::PositionVelocity;
  auto sim = std::make_unique<RecordingTransport>(config);
  auto * raw = sim.get();
  raw->sim.set_position(1, 50);
  Bus local(std::move(sim), config, true);
  double time = 0;
  for (unsigned j = 0; j < 200; ++j) {local.tick(time += 0.005);}
  ASSERT_TRUE(local.ready()) << local.initialization_error();
  raw->sent.clear();
  EXPECT_NO_THROW(local.enable("a", time));
  ASSERT_EQ(raw->sent.size(), 2u);
  EXPECT_EQ(raw->sent[0].id, 0x101);
  EXPECT_TRUE(std::equal(raw->sent[0].data.begin(), raw->sent[0].data.begin() + 4,
    (std::array<uint8_t, 4>{0, 0, 0x48, 0x42}).begin()));
  local.tick(time += 0.005);
  EXPECT_EQ(local.snapshot("a", time).phase, Phase::Enabled);
  Target target;
  target.mode = Mode::PositionVelocity; target.position = -1885; target.velocity_limit = 0.2;
  EXPECT_NO_THROW(local.command("a", target, time));
  local.tick(time += 0.005);
  EXPECT_EQ(local.snapshot("a", time).phase, Phase::Enabled);
  EXPECT_NEAR(local.snapshot("a", time).absolute_position, 50, 0.001);
}
TEST_F(RuntimeTest, IndependentReadbackNotWriteEchoConfirms)
{
  ready();
  const auto id = bus->write_register("a", 25, float_bits(3), now);
  EXPECT_EQ(bus->operation(id).state, OperationState::Pending);
  step(2);
  EXPECT_EQ(bus->operation(id).state, OperationState::Pending);
  auto result = await(id);
  EXPECT_EQ(result.state, OperationState::Confirmed);
  EXPECT_EQ(result.raw_value, float_bits(3));
  const auto write = std::find_if(transport->sent.begin(), transport->sent.end(),
    [](const Frame & f) {return f.data[2] == 0x55 && f.data[3] == 25;});
  ASSERT_NE(write, transport->sent.end());
  EXPECT_TRUE(std::any_of(write + 1, transport->sent.end(),
    [](const Frame & f) {return f.data[2] == 0x33 && f.data[3] == 25;}));
  auto read = await(bus->read_register("a", 25, now));
  EXPECT_EQ(read.state, OperationState::Confirmed); EXPECT_EQ(read.raw_value, float_bits(3));
}
TEST_F(RuntimeTest, EchoWithoutAppliedWriteIsRejected)
{
  ready(); transport->ignore_write = true;
  const auto id = bus->write_register("a", 25, float_bits(3), now);
  EXPECT_EQ(await(id).state, OperationState::Rejected);
  EXPECT_TRUE(bus->ready());
}
TEST_F(RuntimeTest, ParameterResponsesNeverBecomeMotorMeasurements)
{
  ready();
  auto before = bus->snapshot("a", now).feedback_count;
  transport->sim.inject_frame({0, {1, 0, 0x33, 25, 0xff, 0xff, 0xff, 0xff}});
  transport->sim.inject_frame({0, {1, 0, 0x55, 25, 0xff, 0xff, 0xff, 0xff}});
  transport->sim.inject_frame({0, {1, 0, 0xaa, 1, 0, 0, 0, 0}});
  // Drop ordinary query responses, leaving only synthetic parameter packets.
  transport->sim.receive();
  transport->sim.drop_replies(true);
  transport->sim.inject_frame({0, {1, 0, 0x33, 25, 0xff, 0xff, 0xff, 0xff}});
  step();
  EXPECT_EQ(bus->snapshot("a", now).feedback_count, before);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Disabled);
}
TEST_F(RuntimeTest, OnlineMaintenanceRejectedBusWide)
{
  ready(); enable("a");
  EXPECT_EQ(bus->operation(bus->read_register("b", 60, now)).state, OperationState::Rejected);
  EXPECT_EQ(bus->operation(bus->write_register("b", 25, float_bits(1), now)).state, OperationState::Rejected);
  EXPECT_EQ(bus->operation(bus->save_parameters("b", now)).state, OperationState::Rejected);
}
TEST_F(RuntimeTest, ProtectsReservedReadOnlyRiskAndOutOfRangeWrites)
{
  ready();
  for (uint8_t rid : {7, 8, 9, 10, 21, 22, 23, 35, 37, 0, 29, 30, 200}) {
    EXPECT_EQ(bus->operation(bus->write_register("a", rid, 1, now)).state,
      OperationState::Rejected) << unsigned(rid);
  }
  EXPECT_EQ(bus->operation(bus->write_register("a", 24, float_bits(99), now)).state, OperationState::Rejected);
  EXPECT_EQ(bus->operation(bus->write_register("a", 32, float_bits(500), now)).state, OperationState::Rejected);
  EXPECT_EQ(bus->operation(bus->write_register("a", 25, float_bits(-1), now)).state, OperationState::Rejected);
  EXPECT_EQ(bus->operation(bus->write_register("a", 25, 0x7fc00000, now)).state, OperationState::Rejected);
}
TEST_F(RuntimeTest, SaveWaitsForAcknowledgementAndFlashBudget)
{
  ready();
  auto id = bus->save_parameters("a", now);
  step(3);
  EXPECT_EQ(bus->operation(id).state, OperationState::Pending);
  EXPECT_EQ(await(id).state, OperationState::Confirmed);
  const auto found = std::find_if(transport->sent.begin(), transport->sent.end(),
    [](const Frame & f) {return f.id == 0x7ff && f.data[2] == 0xaa;});
  ASSERT_NE(found, transport->sent.end()); EXPECT_EQ(found->data[3], 1);
}
TEST_F(RuntimeTest, ModeChangesAllFourRequireExplicitEnableAndNewTargets)
{
  ready();
  for (Mode mode : {Mode::PositionVelocity, Mode::Velocity, Mode::PositionForce, Mode::Mit}) {
    const auto id = bus->set_mode("a", mode, now);
    EXPECT_EQ(await(id).state, OperationState::Confirmed);
    auto s = bus->snapshot("a", now);
    EXPECT_EQ(s.mode, mode); EXPECT_EQ(s.phase, Phase::Disabled);
    EXPECT_EQ(bus->configs()[0].mode, mode);
    // CONFIRMED is a terminal maintenance result, not a hidden cooldown.
    enable("a");
    Target t; t.mode = mode;
    if (mode == Mode::Velocity) {t.velocity = 0.1;}
    else if (mode != Mode::Mit) {t.position = 0.01; t.velocity_limit = 0.2; t.current_ratio =
      mode == Mode::PositionForce ? 0.1 : 0;}
    bus->command("a", t, now); step(2);
    EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Enabled);
    EXPECT_EQ(bus->operation(bus->set_mode("a", Mode::Mit, now)).state, OperationState::Rejected);
    bus->disable("a", now); step(4);
  }
}
TEST_F(RuntimeTest, DeviceFaultClearReturnsDisabledWithoutRedundantHostReset)
{
  ready(); transport->sim.inject_fault(1, 0xb); step();
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Fault);
  EXPECT_TRUE(bus->snapshot("a", now).device_fault);
  EXPECT_FALSE(bus->snapshot("a", now).host_fault);
  const auto id = bus->clear_motor_fault("a", now);
  EXPECT_EQ(await(id).state, OperationState::Confirmed);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Disabled);
  EXPECT_EQ(bus->snapshot("a", now).feedback.status, 0);
  EXPECT_FALSE(bus->snapshot("a", now).device_fault);
  EXPECT_FALSE(bus->snapshot("a", now).host_fault);
  EXPECT_TRUE(std::any_of(transport->sent.begin(), transport->sent.end(),
    [](const Frame & f) {return f.id == 1 && f.data[7] == 0xfb;}));
}
TEST_F(RuntimeTest, ClearDeviceFaultDoesNotEraseThermalStopLatch)
{
  ready();
  transport->sim.inject_fault(1, 0xa); step();
  bus->disable("a", now, DisableReason::Overtemperature); step();
  const auto operation = bus->clear_motor_fault("a", now);
  EXPECT_EQ(await(operation).state, OperationState::Confirmed);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Fault);
  EXPECT_TRUE(bus->snapshot("a", now).host_fault);
  EXPECT_FALSE(bus->snapshot("a", now).device_fault);
  EXPECT_NE(bus->snapshot("a", now).error.find("overtemperature"), std::string::npos);
  step(3); bus->reset("a", now);
  EXPECT_FALSE(bus->snapshot("a", now).host_fault);
}

TEST_F(RuntimeTest, FirmwareProtectionDoesNotCauseRepeatedHostDisableTraffic)
{
  ready(); enable("a");
  transport->sent.clear();
  transport->sim.inject_fault(1, 0xb);
  step(20);
  const auto stops = std::count_if(transport->sent.begin(), transport->sent.end(), [](const Frame & frame) {
    return frame.id == 1 && frame.data[7] == 0xfd;
  });
  EXPECT_EQ(stops, 0);
  EXPECT_TRUE(bus->snapshot("a", now).device_fault);
  EXPECT_FALSE(bus->snapshot("a", now).host_fault);
}
TEST_F(RuntimeTest, DeviceZeroRequiresFreshRelevantFeedback)
{
  ready(); const auto id = bus->set_device_zero("a", now);
  step(2);
  EXPECT_EQ(bus->operation(id).state, OperationState::Pending);
  EXPECT_EQ(await(id).state, OperationState::Confirmed);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Disabled);
  EXPECT_TRUE(std::any_of(transport->sent.begin(), transport->sent.end(),
    [](const Frame & f) {return f.id == 1 && f.data[7] == 0xfe;}));
}
TEST_F(RuntimeTest, TimeoutIsUnknownAndCannotBeSatisfiedByOldCache)
{
  ready(); EXPECT_EQ(await(bus->read_register("a", 60, now)).state, OperationState::Confirmed);
  step(4);
  transport->sim.drop_replies(true);
  const auto id = bus->read_register("a", 60, now);
  EXPECT_EQ(await(id).state, OperationState::Unknown);
  EXPECT_FALSE(bus->ready());
  EXPECT_EQ(bus->snapshot("b", now).phase, Phase::Disabled);
  EXPECT_TRUE(bus->snapshot("b", now).output_inhibited);
}
TEST_F(RuntimeTest, FeedbackTimeoutKeepsEnabledWithNeutralOutput)
{
  ready(); enable("a"); enable("b"); transport->sent.clear();
  Target target; target.torque = .4; target.kp = 10; target.kd = .2;
  bus->command("a", target, now);
  transport->sim.drop_replies(true); step(25);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Enabled);
  EXPECT_EQ(bus->snapshot("b", now).phase, Phase::Enabled);
  EXPECT_TRUE(bus->snapshot("a", now).output_inhibited);
  EXPECT_NE(bus->snapshot("a", now).error.find("feedback timeout"), std::string::npos);
  expect_no_disable(transport->sent); expect_mit_neutral(transport->sent, 1);
  transport->sim.drop_replies(false); step(2);
  EXPECT_TRUE(bus->snapshot("a", now).output_inhibited);
  bus->command("a", target, now); step();
  EXPECT_FALSE(bus->snapshot("a", now).output_inhibited);
  expect_no_disable(transport->sent);
}

TEST_F(RuntimeTest, PublisherTimeoutClearsOldTargetAndValidCommandResumes)
{
  ready(); enable("a"); transport->sent.clear();
  Target target; target.torque = .4; target.kp = 10; target.kd = .2;
  bus->command("a", target, now); step(55);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Enabled);
  EXPECT_TRUE(bus->snapshot("a", now).output_inhibited);
  EXPECT_NE(bus->snapshot("a", now).error.find("publisher"), std::string::npos);
  expect_no_disable(transport->sent); expect_mit_neutral(transport->sent, 1);
  bus->command("a", target, now); step();
  EXPECT_FALSE(bus->snapshot("a", now).output_inhibited);
  EXPECT_TRUE(bus->snapshot("a", now).error.empty());
  EXPECT_NEAR(decode_mit(transport->sent[transport->sent.size()-2], {}).t, .4, .006);
  expect_no_disable(transport->sent);
}

TEST_F(RuntimeTest, TransportErrorsInhibitEveryMotorWithoutHostDisable)
{
  ready(); enable("a"); enable("b"); transport->sent.clear();
  transport->broken = true; step();
  EXPECT_FALSE(bus->ready());
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Enabled);
  EXPECT_EQ(bus->snapshot("b", now).phase, Phase::Enabled);
  EXPECT_TRUE(bus->snapshot("a", now).output_inhibited);
  EXPECT_THROW(bus->enable("a", now), std::runtime_error);
  transport->broken = false;
  const auto before = bus->snapshot("a", now).feedback_count;
  step(15);
  EXPECT_GT(bus->snapshot("a", now).feedback_count, before);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Enabled);
  EXPECT_FALSE(bus->ready());
  expect_no_disable(transport->sent); expect_mit_neutral(transport->sent, 1);
}

TEST_F(RuntimeTest, RejectsNonMonotonicAndNonfiniteCommandClock)
{
  ready(); enable("a");
  EXPECT_THROW(bus->command("a", {}, std::numeric_limits<double>::quiet_NaN()), std::runtime_error);
  EXPECT_THROW(bus->command("a", {}, now - 0.1), std::runtime_error);
  EXPECT_THROW(bus->command("a", {}, now + 10), std::runtime_error);
  transport->sent.clear();
  bus->tick(now - 1);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Enabled);
  EXPECT_TRUE(bus->snapshot("a", now).output_inhibited);
  expect_no_disable(transport->sent);
}
TEST_F(RuntimeTest, StopTrafficPrecedesAnotherMotorsControl)
{
  ready(); enable("a"); enable("b"); transport->sent.clear();
  bus->disable("b", now); step();
  ASSERT_GE(transport->sent.size(), 2u);
  EXPECT_EQ(transport->sent[0].id, 2); EXPECT_EQ(transport->sent[0].data[7], 0xfd);
  EXPECT_EQ(transport->sent[1].id, 1);
}
TEST_F(RuntimeTest, SaveActuallyPersistsSimulationRegisters)
{
  ready();
  EXPECT_EQ(await(bus->write_register("a", 25, float_bits(4), now)).state, OperationState::Confirmed);
  EXPECT_EQ(await(bus->save_parameters("a", now)).state, OperationState::Confirmed);
  EXPECT_EQ(await(bus->write_register("a", 25, float_bits(5), now)).state, OperationState::Confirmed);
  transport->sim.power_cycle(1);
  EXPECT_EQ(transport->sim.register_value(1, 25), float_bits(4));
}
TEST_F(RuntimeTest, CommandLimitsDoNotSubstituteForFeedbackProtection)
{
  ready();
  transport->sim.inject_frame(feedback_frame(1, 0, {0, 0, 2, 0, 28, 29}, {}));
  // Remove previously queued normal query feedback so the injected frame is newest.
  auto queued = transport->sim.receive();
  for (const auto & frame : queued) {transport->injected.push_back(frame);}
  step();
  EXPECT_EQ(bus->operation(bus->set_mode("a", Mode::Velocity, now)).state, OperationState::Rejected);
  auto configs = configuration();
  configs[0].limits = {1, 0.2, 0.1, 5, 1};
  auto sim = std::make_unique<SimBusTransport>(configs); auto * raw = sim.get();
  Bus limited(std::move(sim), configs, true);
  double time = 0;
  for (unsigned i = 0; i < 150; ++i) {limited.tick(time += 0.005);}
  ASSERT_TRUE(limited.ready()); limited.enable("a", time); limited.tick(time += 0.005);
  EXPECT_EQ(limited.snapshot("a", time).phase, Phase::Enabled);
  raw->inject_frame(feedback_frame(1, 0, {1, 2, 0.3, 0.15, 28, 29}, {}));
  limited.tick(time += 0.005);
  EXPECT_EQ(limited.snapshot("a", time).phase, Phase::Enabled);
  EXPECT_TRUE(limited.snapshot("a", time).error.empty());
  Target invalid;
  invalid.position = 1.1;
  EXPECT_THROW(limited.command("a", invalid, time), std::invalid_argument);
  invalid = {}; invalid.velocity = 0.3;
  EXPECT_THROW(limited.command("a", invalid, time), std::invalid_argument);
  invalid = {}; invalid.torque = 0.15;
  EXPECT_THROW(limited.command("a", invalid, time), std::invalid_argument);
  Target impedance;
  impedance.position = 0.03; impedance.kp = 5; impedance.kd = 1;
  EXPECT_NO_THROW(limited.command("a", impedance, time));
}
TEST_F(RuntimeTest, PendingAndHistoryBoundedAndUnknownIdsExplicit)
{
  ready();
  std::vector<uint64_t> ids;
  for (unsigned i = 0; i < 400; ++i) {ids.push_back(bus->read_register("a", 60, now));}
  unsigned pending = 0;
  for (const auto id : ids) {pending += bus->operation(id).state == OperationState::Pending;}
  EXPECT_LE(pending, 64u);
  EXPECT_EQ(bus->operation(999999).state, OperationState::Unknown);
  EXPECT_EQ(bus->operation(ids.back()).state, OperationState::Rejected);
}

TEST_F(RuntimeTest, RemoteTransportFailureTerminatesPendingOperationsAsUnknown)
{
  ready();
  const auto operation = bus->read_register("a", 60, now);
  ASSERT_EQ(bus->operation(operation).state, OperationState::Pending);
  bus->transport_failed("remote CAN session lost");
  EXPECT_EQ(bus->operation(operation).state, OperationState::Unknown);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Disabled);
  EXPECT_TRUE(bus->snapshot("a", now).output_inhibited);
  EXPECT_EQ(bus->operation(operation).message, "remote CAN session lost");
  EXPECT_FALSE(bus->ready());
}

TEST_F(RuntimeTest, MaintenanceReservationLossRejectsUnsentModeWithoutLatchingFault)
{
  ready();
  const auto operation = bus->set_mode("a", Mode::Velocity, now);
  ASSERT_EQ(bus->operation(operation).state, OperationState::Pending);
  transport->available = false; transport->reserved = false;
  step();
  EXPECT_EQ(bus->operation(operation).state, OperationState::Rejected);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Disabled);
  EXPECT_EQ(bus->snapshot("a", now).mode, Mode::Mit);
  EXPECT_TRUE(bus->ready());
}

TEST_F(RuntimeTest, StartupDeviceDeadlineBeginsOnlyAfterMaintenanceReservation)
{
  transport->reserved = false;
  step(240);
  EXPECT_FALSE(bus->ready());
  EXPECT_TRUE(bus->initialization_error().empty());
  EXPECT_TRUE(transport->sent.empty());
  transport->reserved = true;
  ready();
}

TEST_F(RuntimeTest, QuietReservationWaitIsBoundedAndDoesNotWriteDevice)
{
  ready();
  transport->sent.clear();
  transport->reserved = false;
  const auto operation = bus->write_register("a", 25, float_bits(2), now);
  step(420);
  EXPECT_EQ(bus->operation(operation).state, OperationState::Rejected);
  EXPECT_NE(bus->operation(operation).message.find("before any device request"), std::string::npos);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Disabled);
  EXPECT_TRUE(bus->ready());
  EXPECT_FALSE(std::any_of(transport->sent.begin(), transport->sent.end(), [](const Frame & frame) {
    return frame.id == 0x7ff && frame.data[2] == 0x55;
  }));
}

TEST_F(RuntimeTest, StopOnFreshDisabledMotorIsIdempotentAndStillTransmitsStop)
{
  ready();
  transport->sent.clear();
  bus->disable("a", now);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Disabled);
  ASSERT_FALSE(transport->sent.empty());
  EXPECT_EQ(transport->sent.back().data[7], 0xfd);
}
TEST(RuntimeInitialization, RejectsUnsafeConfigurationAndModeMismatch)
{
  auto c = configuration(); c[1].id = 1;
  EXPECT_THROW(Bus(make_sim_transport(configuration()), c, true), std::invalid_argument);
  c = configuration(); c[1].name = "a";
  EXPECT_THROW(Bus(make_sim_transport(configuration()), c, true), std::invalid_argument);
  c = configuration(); c[1].master = 0x101;
  EXPECT_THROW(Bus(make_sim_transport(configuration()), c, true), std::invalid_argument);
  c = configuration(); c[1].watchdog = 0;
  EXPECT_THROW(Bus(make_sim_transport(configuration()), c, true), std::invalid_argument);
  c = configuration(); c[0].mode = Mode::Velocity;
  Bus b(make_sim_transport(configuration()), c, false);
  for (unsigned i = 0; i < 150; ++i) {b.tick(i * 0.005);}
  EXPECT_FALSE(b.ready());
  EXPECT_NE(b.initialization_error().find("CTRL_MODE mismatch"), std::string::npos);
}
TEST(RuntimeInitialization, MissingStartupReplyFailsExplicitlyWithoutEnable)
{
  auto t = std::make_unique<RecordingTransport>(configuration()); auto * raw = t.get();
  raw->sim.drop_replies(true);
  Bus b(std::move(t), configuration(), false);
  for (unsigned i = 0; i < 150; ++i) {b.tick(i * 0.005);}
  EXPECT_FALSE(b.ready()); EXPECT_FALSE(b.initialization_error().empty());
  EXPECT_TRUE(std::none_of(raw->sent.begin(), raw->sent.end(),
    [](const Frame & f) {return f.id != 0x7ff && f.data[7] == 0xfc;}));
}
TEST(RuntimeInitialization, InvalidSocketInterfaceRejectedWithoutHardwareAccess)
{
  EXPECT_THROW(make_socketcan_transport(""), std::invalid_argument);
  EXPECT_THROW(make_socketcan_transport(std::string(100, 'x')), std::invalid_argument);
}

TEST_F(RuntimeTest, ExplicitThermalDisableLatchesWhileNeutralizationDoesNot)
{
  ready(); enable("a"); transport->sent.clear();
  bus->neutralize("a", "source expired"); step();
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Enabled);
  EXPECT_TRUE(bus->snapshot("a", now).output_inhibited);
  EXPECT_FALSE(bus->snapshot("a", now).host_fault);
  expect_no_disable(transport->sent); expect_mit_neutral(transport->sent, 1);
  bus->disable("a", now, DisableReason::Overtemperature); step();
  EXPECT_TRUE(std::any_of(transport->sent.begin(), transport->sent.end(), is_disable));
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Fault);
  EXPECT_EQ(bus->snapshot("a", now).feedback.status, 0);
  EXPECT_TRUE(bus->snapshot("a", now).host_fault);
  EXPECT_THROW(bus->enable("a", now), std::runtime_error);
  bus->reset("a", now); enable("a");
  EXPECT_FALSE(bus->snapshot("a", now).host_fault);
}
TEST_F(RuntimeTest, NeutralizationKeepsItsCauseUntilAValidNewTarget)
{
  ready(); enable("a");
  bus->neutralize("a", "invalid source target");
  step(80);  // Subsequent publisher timeouts must not erase the actual cause.
  EXPECT_EQ(bus->snapshot("a", now).error, "invalid source target");
  EXPECT_TRUE(bus->snapshot("a", now).output_inhibited);
  bus->command("a", {}, now); step();
  EXPECT_TRUE(bus->snapshot("a", now).error.empty());
  EXPECT_FALSE(bus->snapshot("a", now).output_inhibited);
}
TEST_F(RuntimeTest, ExplicitStopClearsTransientWithdrawalButPreservesThermalFault)
{
  ready(); enable("a");
  bus->neutralize("a", "Source requested neutral output");
  bus->disable("a", now); step(3);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Disabled);
  EXPECT_TRUE(bus->snapshot("a", now).error.empty());
  EXPECT_FALSE(bus->snapshot("a", now).output_inhibited);
  enable("a");
  bus->disable("a", now, DisableReason::Overtemperature, "MOS temperature 51 C >= 50 C");
  step(3);
  bus->disable("a", now); step(3);
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Fault);
  EXPECT_TRUE(bus->snapshot("a", now).host_fault);
  EXPECT_NE(bus->snapshot("a", now).error.find("MOS temperature 51 C >= 50 C"), std::string::npos);
  EXPECT_THROW(bus->enable("a", now), std::runtime_error);
}
TEST_F(RuntimeTest, RestartWithEnabledMotorWaitsForExplicitStopWithoutMotionDuringMaintenance)
{
  transport->sim.send(special_frame(1, 0xfc));
  transport->motion_available = false;
  step(120);
  EXPECT_FALSE(bus->ready());
  EXPECT_TRUE(bus->initialization_error().empty());
  EXPECT_EQ(bus->snapshot("a", now).feedback.status, 1);
  EXPECT_TRUE(bus->snapshot("a", now).output_inhibited);
  expect_no_disable(transport->sent);
  EXPECT_TRUE(std::all_of(transport->sent.begin(), transport->sent.end(),
    [](const Frame & f) {return f.id == 0x7ff;}));
  bus->disable("a", now); step();
  transport->motion_available = true;
  ready();
  EXPECT_EQ(bus->snapshot("a", now).phase, Phase::Disabled);
  EXPECT_EQ(bus->snapshot("a", now).feedback.status, 0);
}
TEST_F(RuntimeTest, ModeUncertaintyWithdrawsNeutralBindingAndNeverGuessesControlIds)
{
  EXPECT_TRUE(transport->neutral_bindings.empty()); ready();
  ASSERT_EQ(transport->neutral_bindings.size(), 2u);
  ASSERT_TRUE(transport->neutral_bindings.front());
  EXPECT_EQ(transport->neutral_bindings.front()->id, 1);
  EXPECT_EQ(decode_mit(*transport->neutral_bindings.front(), {}).kp, 0);
  transport->ignore_write = true; transport->sent.clear();
  const auto operation = bus->set_mode("a", Mode::Velocity, now);
  EXPECT_EQ(await(operation).state, OperationState::Rejected);
  ASSERT_FALSE(transport->neutral_bindings.empty());
  EXPECT_FALSE(transport->neutral_bindings.back());
  EXPECT_FALSE(bus->ready());
  expect_no_disable(transport->sent);
  EXPECT_TRUE(std::none_of(transport->sent.begin(), transport->sent.end(), [](const Frame & frame) {
    return frame.id == 1 || frame.id == 0x101 || frame.id == 0x201 || frame.id == 0x301;
  }));
}

TEST(RuntimeLifetime, ResourceDestructionNeutralizesWithoutInventingOperatorStop)
{
  std::vector<Frame> final_frames;
  class TraceTransport : public RecordingTransport
  {
  public:
    explicit TraceTransport(std::vector<Frame> & after)
    : RecordingTransport(configuration()), after_(after) {}
    ~TraceTransport() override {after_ = sent;}
  private:
    std::vector<Frame> & after_;
  };
  {
    auto transport = std::make_unique<TraceTransport>(final_frames);
    auto * trace = transport.get();
    Bus bus(std::move(transport), configuration(), true);
    double now = 0;
    for (unsigned i = 0; i < 200 && !bus.ready(); ++i) {bus.tick(now += .005);}
    ASSERT_TRUE(bus.ready());
    bus.tick(now += .005); bus.enable("a", now); bus.tick(now += .005);
    Target command; command.torque = .5; bus.command("a", command, now);
    bus.tick(now += .005); trace->sent.clear();
  }
  expect_no_disable(final_frames);
  expect_mit_neutral(final_frames, 1);
}

#include "dm_motor_control/mit_position_domain.hpp"

TEST_F(RuntimeTest, MitPositionDomainRejectsWrappedAnchorBeforeDispatch)
{
  transport->sim.set_position(2, -334.4278832026184);
  ready(); enable("b");
  const auto state=bus->snapshot("b",now);
  ASSERT_TRUE(state.absolute_position_valid);
  ASSERT_LT(state.absolute_position,-300.);
  Target target;target.position=state.feedback.p;target.kp=10.;target.kd=.6;
  transport->sent.clear();
  EXPECT_THROW(bus->command("b",target,now),std::invalid_argument);
  step();
  for (const auto & frame:transport->sent) {
    if (frame.id==2 && frame.length==8 && frame.data[0]!=0xff) {
      EXPECT_EQ(decode_mit(frame,state.mapping).kp,0.);
    }
  }
  target.kp=0.;target.torque=.1;
  EXPECT_NO_THROW(bus->command("b",target,now));
  step();EXPECT_FALSE(bus->snapshot("b",now).output_inhibited);
}

TEST_F(RuntimeTest, MitPositionDomainWithdrawalBeforeNextOrdinaryFrame)
{
  transport->sim.set_position(1,12.49);
  ready();enable("a");
  Target target;target.position=12.49;target.kp=10.;target.kd=.6;
  ASSERT_NO_THROW(bus->command("a",target,now));
  step();
  // Feed a real encoded crossing packet through the normal receive path.
  // The simulator's explicit set_position operation is disabled-only.
  const double period=25.*65536./65535.;
  transport->injected.push_back(feedback_frame(1,0,{1,12.52-period,0.,0.,25,25},{}));
  transport->sent.clear();step();
  const auto state=bus->snapshot("a",now);
  EXPECT_GT(state.absolute_position,12.5);
  EXPECT_TRUE(state.output_inhibited);
  EXPECT_NE(state.error.find("MIT position gain requires motor position inside mapping"),std::string::npos);
  for (const auto & frame:transport->sent) {
    if (frame.id==1 && frame.length==8 && frame.data[0]!=0xff) {
      EXPECT_EQ(decode_mit(frame,state.mapping).kp,0.);
    }
  }
}

TEST_F(RuntimeTest, MitPositionDomainPreservesRepresentablePositionControl)
{
  transport->sim.set_position(1,5.6);
  ready();enable("a");
  Target target;target.position=5.61;target.kp=10.;target.kd=.6;
  EXPECT_NO_THROW(bus->command("a",target,now));step();
  EXPECT_FALSE(bus->snapshot("a",now).output_inhibited);
  EXPECT_TRUE(mit_position_domain_valid(target,bus->snapshot("a",now)));
}
