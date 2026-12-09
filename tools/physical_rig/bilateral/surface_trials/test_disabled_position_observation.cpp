#include "dm_motor_control/disabled_position_observation.hpp"

TEST(DisabledObservationSession, BoundedNonRenewableLifetimeAndGeneration)
{
  DisabledPositionObservationSession s;
  EXPECT_FALSE(s.configured()); s.arm("reader", 10., 2.1);
  EXPECT_FALSE(s.active(9.999)); EXPECT_TRUE(s.active(10.)); EXPECT_TRUE(s.active(12.099));
  EXPECT_FALSE(s.active(12.1)); EXPECT_DOUBLE_EQ(s.deadline(), 12.1);
  EXPECT_THROW(s.arm("reader", 11., 2.1), std::runtime_error);
  EXPECT_THROW(s.arm("another", 13., .1), std::runtime_error);
  const auto generation=s.generation(); s.clear(); s.arm("next", 13., .05);
  EXPECT_EQ(s.generation(), generation+1); EXPECT_FALSE(s.active(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_FALSE(s.active(13.05));
}
TEST(DisabledObservationSession, RejectsInvalidIntervalsWithoutChangingState)
{
  for(double duration : {-.1,0.,.049,2.10001,std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()}) {
    DisabledPositionObservationSession s;
    EXPECT_THROW(s.arm("reader", 1., duration), std::invalid_argument); EXPECT_FALSE(s.configured());
  }
  for(double now : {-1.,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}) {
    DisabledPositionObservationSession s;
    EXPECT_THROW(s.arm("reader", now, .1), std::invalid_argument); EXPECT_FALSE(s.configured());
  }
  DisabledPositionObservationSession s;
  EXPECT_THROW(s.arm("",1.,.1),std::invalid_argument);
  EXPECT_THROW(s.arm(std::string(129,'x'),1.,.1),std::invalid_argument);
}
namespace {
PositionObservationContext disabled_context(double now, double duration=.2, uint8_t sensor=80) {
  return {3,5,0,"reader",sensor,true,static_cast<uint64_t>((now+duration)*1e9)};
}
}
TEST_F(PositionObservationRuntime, DisabledReadUsesOptionalLaneWithoutAnyMotorCommand)
{
  ASSERT_EQ(bus->snapshot("axis",now).phase,Phase::Disabled);
  const auto before=bus->snapshot("axis",now);
  transport->normal.clear(); transport->order.clear();
  ASSERT_TRUE(bus->request_position_observation("axis",1,now,disabled_context(now),
    []{return true;},[]{return true;}));
  tick(); ASSERT_EQ(transport->reads.size(),1u);
  EXPECT_EQ(transport->reads[0].frame.data[3],80);
  transport->observe(0);transport->reply(0,1.25f);poll();
  ASSERT_EQ(observations.size(),1u); EXPECT_TRUE(observations[0].point.valid);
  EXPECT_TRUE(observations[0].context.disabled_read_only);
  EXPECT_FALSE(observations[0].session_locked); EXPECT_EQ(observations[0].context.source_id,"reader");
  EXPECT_FLOAT_EQ(observations[0].point.radians,1.25f);
  const auto after=bus->snapshot("axis",now);
  EXPECT_EQ(after.phase,before.phase);EXPECT_EQ(after.feedback.status,0); EXPECT_EQ(after.mode,before.mode);
  for(const auto& f:transport->normal) {EXPECT_EQ(f.id,0x7ff);EXPECT_EQ(f.data[2],0xcc);}
}
TEST_F(PositionObservationRuntime, DisabledReadNeverAcceptsAnEnabledAxis)
{
  enable();
  EXPECT_FALSE(bus->request_position_observation("axis",1,now,disabled_context(now),
    []{return true;},[]{return true;}));
  EXPECT_TRUE(native_request()); // Original active observation still works.
}
TEST_F(PositionObservationRuntime, DisabledReadRequiresMotor80BoundedDeadlineAndFreshSource)
{
  EXPECT_FALSE(native_request());
  for(double duration:{0.,.01,.02,2.101}) {
    EXPECT_FALSE(bus->request_position_observation("axis",1,now,disabled_context(now,duration),
      []{return true;},[]{return true;}));
  }
  EXPECT_FALSE(bus->request_position_observation("axis",1,now,disabled_context(now,.1,81),
    []{return true;},[]{return true;}));
  EXPECT_FALSE(bus->request_position_observation("axis",1,now,disabled_context(now),
    []{return false;},[]{return true;}));
  EXPECT_FALSE(bus->request_position_observation("axis",1,now,disabled_context(now),
    []{return true;},[]{return false;}));
  auto active=disabled_context(now);active.disabled_read_only=false;
  EXPECT_THROW(bus->request_position_observation("axis",1,now,active,
    []{return true;},[]{return true;}),std::invalid_argument);
  transport->drop_feedback=true;tick(.101);
  EXPECT_FALSE(bus->request_position_observation("axis",1,now,disabled_context(now),
    []{return true;},[]{return true;}));
}
TEST_F(PositionObservationRuntime, DisabledReadRetiresOnCancellationAndStopWithoutLockingGoodReply)
{
  for(int variant=0;variant<2;++variant) {
    create(true); observations.clear(); task_alive=true;
    ASSERT_TRUE(bus->request_position_observation("axis",1,now,disabled_context(now),
      [this]{return task_alive;},[]{return true;}));tick();
    ASSERT_EQ(transport->reads.size(),1u);const auto expires=transport->reads[0].expires;
    if(variant==0)bus->retire_position_observation("axis","reader EOF/cancel");
    else bus->disable("axis",now);
    task_alive=false;
    EXPECT_TRUE(bus->position_observation_retiring());
    transport->observe(0);transport->reply(0,2.);poll();
    ASSERT_EQ(observations.size(),1u);EXPECT_FALSE(observations[0].point.valid);
    EXPECT_EQ(observations[0].state,PositionObservationState::Cancelled);
    EXPECT_FALSE(observations[0].session_locked);EXPECT_EQ(transport->reads[0].expires,expires);
    EXPECT_EQ(bus->snapshot("axis",now).feedback.status,0);
    if(variant)EXPECT_NE(std::find(transport->order.begin(),transport->order.end(),"STOP"),transport->order.end());
  }
}
TEST_F(PositionObservationRuntime, DisabledObservationTimeoutLocksOnlyObservationAndStopRemainsImmediate)
{
  ASSERT_TRUE(bus->request_position_observation("axis",1,now,disabled_context(now),
    []{return true;},[]{return true;}));tick();poll(.021);
  ASSERT_EQ(observations.size(),1u);EXPECT_EQ(observations[0].state,PositionObservationState::Timeout);
  EXPECT_TRUE(bus->position_observation_locked());EXPECT_FALSE(bus->snapshot("axis",now).host_fault);
  transport->normal.clear();bus->disable("axis",now);
  EXPECT_TRUE(std::any_of(transport->normal.begin(),transport->normal.end(),is_stop));
  EXPECT_FALSE(bus->request_position_observation("axis",2,now,disabled_context(now),
    []{return true;},[]{return true;}));
}
TEST_F(PositionObservationRuntime, DisabledObservationNoSendOnReceivePollOrAfterEligibilityWithdrawn)
{
  task_alive=true;
  ASSERT_TRUE(bus->request_position_observation("axis",1,now,disabled_context(now),
    [this]{return task_alive;},[]{return true;}));poll();EXPECT_TRUE(transport->reads.empty());
  task_alive=false;bus->retire_position_observation("axis","reader cancelled before TX");tick();
  EXPECT_TRUE(transport->reads.empty());ASSERT_EQ(observations.size(),1u);
  EXPECT_FALSE(observations[0].session_locked);EXPECT_FALSE(observations[0].point.valid);
}
TEST_F(PositionObservationRuntime, DisabledObservationRejectsDuplicateReplyAndLocksAmbiguity)
{
  ASSERT_TRUE(bus->request_position_observation("axis",1,now,disabled_context(now),
    []{return true;},[]{return true;}));tick();transport->observe(0);transport->reply(0,1.);transport->reply(0,1.);poll();
  ASSERT_EQ(observations.size(),1u);EXPECT_FALSE(observations[0].point.valid);
  EXPECT_EQ(observations[0].state,PositionObservationState::Ambiguous);EXPECT_TRUE(observations[0].session_locked);
}
