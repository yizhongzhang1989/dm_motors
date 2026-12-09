#include "can_bus/ff_send_boundary.hpp"
#include <gtest/gtest.h>
#include <cmath>
using namespace can_bus;
namespace {
Dispatch request(uint64_t seq,uint64_t time,double ff=.00123456789) {
 Dispatch d;d.epoch=42;d.dispatch_id=seq;d.sequence=seq;d.token="driver-token";d.client_name="driver";d.active=true;
 d.selected_steady=time-1000;d.sent_steady=time-2000;d.expires_steady=time+100000000;
 auto& c=d.context;c.origin={true,false,"same-name","",1,seq,time-100000,time+100000000,int64_t(seq),"publisher-A"};
 c.motor_id=1;c.mapping_p=12.5;c.mapping_v=50;c.mapping_t=10;c.feedforward=ff;
 c.feedback_received_steady=time-50000;c.feedback_count=seq;c.prepared_steady=time-10000;c.absolute_position_valid=true;
 const unsigned t=unsigned((ff+10.)/20.*4095.);d.frame.id=1;d.frame.data[0]=0x7f;d.frame.data[1]=0xff;d.frame.data[2]=0x7f;d.frame.data[3]=0xf0;d.frame.data[6]=t>>8;d.frame.data[7]=t;
 return d;
}
FfSendResult send(FfSendBoundary& b,const Dispatch& d,uint64_t start,uint64_t end,std::vector<Frame>* sent=nullptr) {
 unsigned clocks=0;return b.transmit(d,[&](const Frame& f){if(sent)sent->push_back(f);},[&]{return clocks++?end:start;});
}
Dispatch stop(uint64_t seq,uint64_t time){auto d=request(seq,time);d.priority=1;d.active=false;d.context={};d.frame.data.fill(255);d.frame.data[7]=0xfd;return d;}
TEST(FfSend, DisabledIsExactPassThroughEvenWithoutContext) {
 FfSendBoundary b(42);auto d=request(1,1000000000);d.context={};std::vector<Frame>sent;
 auto r=send(b,d,1000000000,1001000000,&sent);ASSERT_EQ(sent.size(),1u);EXPECT_EQ(sent[0].data,d.frame.data);EXPECT_EQ(r.residual.mode,0);EXPECT_FALSE(b.active());
}
TEST(FfSend, CommitsActualReturnIntervalNotPrepareOrLoopCount) {
 FfSendBoundary b(42,1);auto first=send(b,request(1,1000000000),1000000000,1001000000);
 const double error=first.residual.requested-first.residual.decoded;
 auto second=send(b,request(2,1003000000),1003000000,1006000000);
 EXPECT_NEAR(second.residual.preview_residual,error*.002,1e-16);EXPECT_NEAR(second.residual.residual,error*.005,1e-16);EXPECT_EQ(second.residual.hold_ns,5000000u);EXPECT_EQ(b.completed_count(),2u);
}
TEST(FfSend, PreparationAndSenderCannotAdvanceLedgerBeforeReturn) {
 FfSendBoundary b(42,1);send(b,request(1,1000000000),1000000000,1000000100);auto generation=b.generation();auto residual=b.residual();unsigned clocks=0;
 b.transmit(request(2,1002000000),[&](const auto&){EXPECT_EQ(b.generation(),generation);EXPECT_EQ(b.residual(),residual);EXPECT_EQ(b.completed_count(),1u);},[&]{return clocks++?1002000100ull:1002000000ull;});
 EXPECT_EQ(b.generation(),generation+1);EXPECT_EQ(b.completed_count(),2u);
}
TEST(FfSend, VariableCompletionHoldsMatchIndependentIntegralAndOnlyAdjacentBytes) {
 FfSendBoundary b(42,1);uint64_t time=1000000000,last=0;double integral=0,oldrequest=0,olddecoded=0;
 for(uint64_t n=1;n<=400;++n){time+=1800000+(n%5)*100000;const auto d=request(n,time,std::sin(double(n)*.01)*.02);auto r=send(b,d,time,time+30000+(n%3)*40000);
  if(last)integral+=(oldrequest-olddecoded)*double(r.completion.completed_steady-last)*1e-9;
  EXPECT_NEAR(r.residual.residual,integral,1e-15);EXPECT_EQ(r.residual.fault,0);
  for(unsigned i=0;i<6;++i)EXPECT_EQ(d.frame.data[i],r.completion.dispatch.frame.data[i]);
  EXPECT_EQ(d.frame.data[6]&0xf0,r.completion.dispatch.frame.data[6]&0xf0);
  EXPECT_GE(r.residual.selected_code,r.residual.lower_code);EXPECT_LE(r.residual.selected_code,r.residual.lower_code+1);
  last=r.completion.completed_steady;oldrequest=d.context.feedforward;olddecoded=r.residual.decoded;
 }
}
TEST(FfSend, SameNameDifferentPublisherDiscardsOldDebt) {
 FfSendBoundary b(42,1);auto a=send(b,request(1,1000000000),1000000000,1000000100);
 auto d=request(2,1002000000);d.context.origin.publisher_id="publisher-B";d.context.origin.sequence=1;
 auto r=send(b,d,1002000000,1002000100);EXPECT_TRUE(r.residual.source_reset);EXPECT_EQ(r.residual.residual,0);EXPECT_NEAR(r.residual.discarded,(a.residual.requested-a.residual.decoded)*.002,1e-16);
}
TEST(FfSend, StopAndReentryCannotRepayOldSource) {
 FfSendBoundary b(42,1);auto a=send(b,request(1,1000000000),1000000000,1000000100);
 auto s=stop(2,1002000000);auto done=send(b,s,1002000000,1002000100);EXPECT_EQ(done.completion.dispatch.frame.data,s.frame.data);EXPECT_EQ(done.residual.mode,2);EXPECT_FALSE(b.active());EXPECT_NE(done.residual.discarded,0);
 auto d=request(3,1004000000);d.context.origin.lifecycle=2;auto r=send(b,d,1004000000,1004000100);EXPECT_TRUE(r.residual.source_reset);EXPECT_EQ(r.residual.residual,0);EXPECT_EQ(r.residual.discarded,0);
}
TEST(FfSend, UnrelatedReadDoesNotEndActuationHold) {
 FfSendBoundary b(42,1);auto a=send(b,request(1,1000000000),1000000000,1000000100);auto q=request(2,1001000000);q.frame.id=0x7ff;q.frame.data={};q.frame.data[0]=1;q.frame.data[2]=0x33;q.frame.data[3]=80;q.priority=3;q.active=false;q.context={};
 auto g=b.generation();auto r=send(b,q,1001000000,1001000100);EXPECT_EQ(r.residual.mode,0);EXPECT_EQ(b.generation(),g);
 r=send(b,request(3,1002000000),1002000000,1002000100);EXPECT_NEAR(r.residual.residual,(a.residual.requested-a.residual.decoded)*.002,1e-16);
}
TEST(FfSend, LegacyHeldAndOtherModeOutputsWithdrawWithoutCorrections) {
 for(int kind=0;kind<3;++kind){FfSendBoundary b(42,1);send(b,request(1,1000000000),1000000000,1000000100);auto d=request(2,1002000000);if(kind==0)d.context={};if(kind==1)d.context.origin.held=true;if(kind==2)d.frame.id=0x101;
 auto r=send(b,d,1002000000,1002000100);EXPECT_EQ(r.residual.mode,2);EXPECT_EQ(r.completion.dispatch.frame.data,d.frame.data);EXPECT_FALSE(b.active());}
}
TEST(FfSend, ThrowingSendClearsWithoutSuccessfulCompletionOrRetry) {
 FfSendBoundary b(42,1);send(b,request(1,1000000000),1000000000,1000000100);auto d=request(2,1002000000);
 EXPECT_THROW(b.transmit(d,[](const auto&){throw std::runtime_error("serial send error");},[]{return 1002000000ull;}),std::runtime_error);
 EXPECT_FALSE(b.active());EXPECT_EQ(b.completed_count(),1u);unsigned called=0;
 EXPECT_THROW(b.transmit(d,[&](const auto&){++called;},[]{return 1002000001ull;}),std::invalid_argument);EXPECT_EQ(called,0u);
}
TEST(FfSend, SameSequenceMutationAndRollbackRejectBeforeSend) {
 for(int kind=0;kind<2;++kind){FfSendBoundary b(42,1);auto a=request(1,1000000000);send(b,a,1000000000,1000000100);auto d=request(2,1002000000,kind==0?.002:.00123456789);d.context.origin.sequence=kind==0?1:0;unsigned sent=0;
 EXPECT_THROW(b.transmit(d,[&](const auto&){++sent;},[]{return 1002000000ull;}),std::invalid_argument);EXPECT_EQ(sent,0u);EXPECT_FALSE(b.active());}
}
TEST(FfSend, ExpiredSourceFeedbackAndHoldRejectBeforeSend) {
 for(int kind=0;kind<3;++kind){FfSendBoundary b(42,1);send(b,request(1,1000000000),1000000000,1000000100);const auto time=kind==2?1021000000ull:1002000000ull;auto d=request(2,time);if(kind==0)d.context.origin.valid_until_steady=time-1;if(kind==1)d.context.feedback_received_steady=time-20000001;unsigned sent=0;
 EXPECT_THROW(b.transmit(d,[&](const auto&){++sent;},[&]{return time;}),std::invalid_argument);EXPECT_EQ(sent,0u);EXPECT_FALSE(b.active());}
}
TEST(FfSend, LateSuccessfulSendIsRecordedThenFaultedAndCleared) {
 FfSendBoundary b(42,1);std::vector<Frame>frames;auto r=send(b,request(1,1000000000),1000000000,1021000000,&frames);
 ASSERT_EQ(frames.size(),1u);EXPECT_EQ(r.residual.fault,3);EXPECT_EQ(b.completed_count(),1u);EXPECT_FALSE(b.active());EXPECT_EQ(r.completion.completed_steady,1021000000u);
 auto s=send(b,stop(2,1022000000),1022000000,1022000100);EXPECT_EQ(s.residual.mode,2);EXPECT_EQ(s.residual.fault,0);
}
TEST(FfSend, FullTorqueGuardCannotBeBypassedToRepayResidual) {
 FfSendBoundary b(42,1);uint64_t time=1000000000;
 for(uint64_t n=1;n<=35;++n){auto r=send(b,request(n,time,.8),time,time+100);EXPECT_EQ(r.residual.selected_code,r.residual.lower_code);EXPECT_LE(r.residual.full_native,.8);time+=2000000;}
 // Preview is still below the bound, but the actual successful hold is6ms.
 const auto prior=time-2000000+100;auto r=send(b,request(36,prior+1000000,.8),prior+1000000,prior+6000000);
 EXPECT_EQ(r.residual.fault,4);EXPECT_EQ(b.completed_count(),36u);EXPECT_FALSE(b.active());
}
TEST(FfSend, GeneratedNeutralCannotInheritMetadataOrResidual) {
 FfSendBoundary b(42,1);send(b,request(1,1000000000),1000000000,1000000100);auto d=request(2,1002000000);d.origin=DispatchOrigin::Withdrawal;d.sequence=0;d.context={};d.active=false;
 auto r=send(b,d,1002000000,1002000100);EXPECT_EQ(r.residual.mode,2);EXPECT_EQ(r.completion.dispatch.frame.data,d.frame.data);EXPECT_FALSE(b.active());
}
}
