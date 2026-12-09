#include "dm_motor_control/enable_barrier.hpp"
#include <gtest/gtest.h>
#include <limits>
using namespace dm_motor;
namespace {
constexpr uint64_t start = 1000000000;
Frame zero() {Frame f; f.id=3; f.data={0x7f,0xff,0x7f,0xf0,0,0,7,0xff}; return f;}
Frame fc() {auto f=zero(); f.data.fill(255); f.data[7]=0xfc; return f;}
Frame at(Frame f,uint64_t t) {f.received_steady=t; return f;}
using E=EnableBarrier::Event;
}
TEST(EnableBarrier, BothDistinctDispatchesRequiredAndDuplicatesDoNotRepublish) {
 EnableBarrier b(zero(),fc(),start);
 EXPECT_EQ(b.observe(at(fc(),start+1),start+2),E::None);
 EXPECT_EQ(b.observe(at(zero(),start+3),start+4),E::PublishEnable);
 EXPECT_EQ(b.observe(at(zero(),start+5),start+6),E::None);
 EXPECT_EQ(b.observe(at(fc(),start+3),start+7),E::None);
 EXPECT_EQ(b.observe(at(fc(),start+8),start+9),E::Complete);
 EXPECT_EQ(b.observe(at(fc(),start+10),start+11),E::None);
 EXPECT_EQ(b.observe(at(zero(),start+10),start+11),E::None);
}
TEST(EnableBarrier, WrongFrameAndTimestampNeverAuthorizeEnable) {
 for (int kind=0;kind<10;++kind) {
  EnableBarrier b(zero(),fc(),start);auto f=at(zero(),start+1);
  switch(kind) {case 0:f.id=1;break;case 1:f.channel=1;break;case 2:f.length=4;break;
   case 3:f.fd=true;break;case 4:f.brs=true;break;case 5:f.data[7]++;break;
   case 6:f.received_steady=0;break;case 7:f.received_steady=start-1;break;
   case 8:f.received_steady=start+100;break;case 9:f.data[0]++;break;}
  EXPECT_EQ(b.observe(f,start+2),E::None)<<kind;
  EXPECT_EQ(b.observe(at(zero(),start+3),start+4),E::PublishEnable)<<kind;
 }
}
TEST(EnableBarrier, WrongEnableEvidenceCannotReleaseTargets) {
 for (int kind=0;kind<7;++kind) {
  EnableBarrier b(zero(),fc(),start);ASSERT_EQ(b.observe(at(zero(),start+1),start+2),E::PublishEnable);
  auto f=at(fc(),start+3);
  switch(kind) {case 0:f.id=1;break;case 1:f.channel=1;break;case 2:f.data[7]=0xfd;break;
   case 3:f.received_steady=start+1;break;case 4:f.received_steady=start+100;break;
   case 5:f.fd=true;break;case 6:f.length=4;break;}
  EXPECT_EQ(b.observe(f,start+4),E::None)<<kind;
  EXPECT_EQ(b.observe(at(fc(),start+5),start+6),E::Complete)<<kind;
 }
}
TEST(EnableBarrier, NoDeadlineRenewalBetweenWitnesses) {
 EnableBarrier b(zero(),fc(),start);auto deadline=b.deadline();ASSERT_EQ(deadline,start+100000000);
 EXPECT_EQ(b.observe(at(zero(),deadline-2),deadline-1),E::PublishEnable);
 EXPECT_EQ(b.deadline(),deadline);
 EXPECT_EQ(b.observe(at(fc(),deadline-1),deadline),E::None);
 EXPECT_TRUE(b.expired(deadline));EXPECT_EQ(b.observe(at(fc(),deadline+1),deadline+2),E::None);
 EnableBarrier late(zero(),fc(),start);
 EXPECT_EQ(late.observe(at(zero(),deadline-1),deadline),E::None);
 EXPECT_TRUE(late.expired(start-1));
}
TEST(EnableBarrier, CancellationAndNewAttemptRejectOldEvidence) {
 std::optional<EnableBarrier> b; b.emplace(zero(),fc(),start);
 b.reset();EXPECT_FALSE(b);
 b.emplace(zero(),fc(),start+1000);
 EXPECT_EQ(b->observe(at(zero(),start+1),start+1001),E::None);
 EXPECT_EQ(b->observe(at(fc(),start+2),start+1001),E::None);
 EXPECT_EQ(b->observe(at(zero(),start+1002),start+1003),E::PublishEnable);
 b.reset();EXPECT_FALSE(b);
}
TEST(EnableBarrier, InvalidPairAndClockRejectBeforePublication) {
 auto wrong=fc();wrong.id=1;EXPECT_THROW(EnableBarrier(zero(),wrong,start),std::invalid_argument);
 wrong=fc();wrong.data[7]=0xfd;EXPECT_THROW(EnableBarrier(zero(),wrong,start),std::invalid_argument);
 wrong=fc();wrong.data[0]=0;EXPECT_THROW(EnableBarrier(zero(),wrong,start),std::invalid_argument);
 EXPECT_THROW(EnableBarrier(zero(),fc(),0),std::invalid_argument);
 EXPECT_THROW(EnableBarrier(zero(),fc(),std::numeric_limits<uint64_t>::max()-10),std::invalid_argument);
}
