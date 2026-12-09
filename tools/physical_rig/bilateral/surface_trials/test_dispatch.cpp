#include "can_bus/send_completion.hpp"
#include <gtest/gtest.h>
#include <stdexcept>
using namespace can_bus;
namespace {
Client client(const std::string& name,uint8_t id,bool mode4=false) {
  Client c;c.name=name;c.max_tx_hz=500;
  const uint32_t route=id+(mode4 ? 0x300 : 0);
  c.tx={{route,0x7ff,false,0,{},{}},{0x7ff,0x7ff,false,0,{id,0},{255,255}}};
  Frame stop;stop.id=route;stop.data.fill(255);stop.data[7]=0xfd;c.stops={stop};return c;
}
Frame command(uint32_t id,uint8_t byte=0) {Frame f;f.id=id;f.data[7]=byte;return f;}
Frame query(uint8_t id) {Frame f;f.id=0x7ff;f.data[0]=id;f.data[2]=0x33;f.data[3]=80;return f;}
std::string bind(Router& r,const Client& c,std::optional<Frame> neutral=std::nullopt) {
  auto token=r.add(c,0);r.heartbeat(token,r.epoch,1,true,false,0,0,neutral);return token;
}
TEST(Dispatch, CoalescingCarriesOnlyTheSelectedRequest) {
  Router r(42);auto c=client("A",1);auto token=bind(r,c);
  r.enqueue(token,42,1,.1,0,command(1,1),.01,true,9000000);
  r.enqueue(token,42,2,.1,0,command(1,2),.011,true,10000000);
  auto d=r.drain_dispatch(.012);ASSERT_EQ(d.size(),1u);
  EXPECT_EQ(d[0].token,token);EXPECT_EQ(d[0].client_name,"A");EXPECT_EQ(d[0].epoch,42u);
  EXPECT_EQ(d[0].sequence,2u);EXPECT_EQ(d[0].frame.data[7],2);EXPECT_EQ(d[0].sent_steady,10000000u);
  EXPECT_EQ(d[0].dispatch_id,1u);EXPECT_EQ(d[0].selected_steady,12000000u);
  EXPECT_EQ(d[0].origin,DispatchOrigin::Submitted);EXPECT_TRUE(d[0].active);
  EXPECT_TRUE(r.drain_dispatch(.014).empty());
}
TEST(Dispatch, IdenticalFramesAreStillDistinctCompletedRequests) {
  Router r(42);auto token=bind(r,client("A",1));SendCompletionBoundary boundary(42);
  unsigned sent=0;uint64_t clock=20000000;
  for(uint64_t seq=1;seq<=3;++seq) {
    r.enqueue(token,42,seq,.1,0,command(1),seq*.01,true);
    auto d=r.drain_dispatch(seq*.01);ASSERT_EQ(d.size(),1u);clock=seq*10000000+1;
    auto done=boundary.transmit(d[0],[&](const Frame& f){++sent;EXPECT_EQ(f.id,1u);},[&]{return clock++;});
    EXPECT_EQ(done.dispatch.sequence,seq);EXPECT_EQ(done.dispatch.dispatch_id,seq);
    EXPECT_EQ(done.completed_steady,done.started_steady+1);
  }
  EXPECT_EQ(sent,3u);EXPECT_EQ(boundary.completed_count(),3u);
}
TEST(Dispatch, NotReadyAndExpiredRequestsNeverBecomeDispatches) {
  Router r(42);auto token=bind(r,client("A",1));
  r.enqueue(token,42,1,.002,0,command(1),.01,true);
  EXPECT_TRUE(r.drain_dispatch(.011,false).empty());EXPECT_EQ(r.queue_depth(),1u);
  EXPECT_TRUE(r.drain_dispatch(.013).empty());EXPECT_EQ(r.queue_depth(),0u);
  r.enqueue(token,42,2,.1,0,command(1),.014,true);
  auto d=r.drain_dispatch(.015);ASSERT_EQ(d.size(),1u);EXPECT_EQ(d[0].dispatch_id,1u);EXPECT_EQ(d[0].sequence,2u);
}
TEST(Dispatch, StopCancelsUnsentOrdinaryAndOptionalReads) {
  Router r(42);auto c=client("A",1);auto token=bind(r,c);
  r.enqueue(token,42,1,.1,0,command(1),.01,true);
  r.enqueue(token,42,2,.1,3,query(1),.011,false,11000000);
  auto removed=r.enqueue(token,42,3,.1,1,c.stops[0],.012);
  ASSERT_EQ(removed.size(),1u);EXPECT_EQ(removed[0].sequence,2u);
  auto d=r.drain_dispatch(.013);ASSERT_EQ(d.size(),1u);
  EXPECT_EQ(d[0].priority,1);EXPECT_EQ(d[0].sequence,3u);EXPECT_EQ(d[0].dispatch_id,1u);
  EXPECT_EQ(d[0].origin,DispatchOrigin::Submitted);EXPECT_FALSE(d[0].active);
  EXPECT_TRUE(r.drain_dispatch(.015).empty());
}
TEST(Dispatch, MaintenanceAndOptionalReadKeepTheirExactIdentities) {
  Router r(42);auto token=bind(r,client("A",1));ASSERT_TRUE(r.maintenance(token,42,true,.1,.01));
  r.enqueue(token,42,1,.1,2,query(1),.011,false,11000000);
  auto m=r.drain_dispatch(.012);ASSERT_EQ(m.size(),1u);EXPECT_EQ(m[0].priority,2);EXPECT_EQ(m[0].sequence,1u);
  ASSERT_TRUE(r.maintenance(token,42,false,0,.013));
  r.enqueue(token,42,2,.1,3,query(1),.014,false,14000000);
  auto q=r.drain_dispatch(.015);ASSERT_EQ(q.size(),1u);EXPECT_EQ(q[0].priority,3);EXPECT_EQ(q[0].sequence,2u);
}
TEST(Dispatch, GeneratedNeutralIsNotAFictionalClientRequest) {
  Router r(42);auto c=client("A",1);auto token=bind(r,c,command(1));
  r.enqueue(token,42,1,.1,0,command(1,10),.01,true);r.withdraw();
  auto d=r.drain_dispatch(.02);ASSERT_EQ(d.size(),1u);
  EXPECT_EQ(d[0].token,token);EXPECT_EQ(d[0].origin,DispatchOrigin::Withdrawal);
  EXPECT_EQ(d[0].sequence,0u);EXPECT_EQ(d[0].sent_steady,0u);EXPECT_EQ(d[0].expires_steady,0u);
  EXPECT_EQ(d[0].frame.data[7],0);EXPECT_FALSE(d[0].active);
}
TEST(Dispatch, RevocationKeepsQueuedStopAndSelectedMode4FallbackSeparate) {
  Router r(42);auto c=client("A",1,true);auto other=c.stops[0];other.id=1;
  c.tx.push_back({1,0x7ff,false,0,{},{}});c.stops.push_back(other);
  auto token=bind(r,c,c.stops[0]);r.heartbeat(token,42,2,false,false,.01,10000000,c.stops[0]);
  r.enqueue(token,42,1,.1,1,other,.011);r.withdraw();
  auto d=r.drain_dispatch(.02);ASSERT_EQ(d.size(),2u);
  EXPECT_EQ(d[0].origin,DispatchOrigin::Submitted);EXPECT_EQ(d[0].sequence,1u);
  EXPECT_EQ(d[1].origin,DispatchOrigin::Withdrawal);EXPECT_EQ(d[1].sequence,0u);
  EXPECT_EQ(d[0].token,token);EXPECT_EQ(d[1].token,token);
  EXPECT_EQ(d[0].frame.id,1u);EXPECT_EQ(d[1].frame.id,0x301u);
}
TEST(Dispatch, ShutdownRetainsOldSourceAfterReplacementRegistration) {
  Router r(42);auto c=client("A",1);auto old=bind(r,c,command(1));
  r.enqueue(old,42,1,.1,0,command(1),.01,true);r.withdraw();
  auto current=r.add(c,.02);EXPECT_NE(current,old);
  auto retired=r.drain_dispatch(.03);ASSERT_EQ(retired.size(),1u);EXPECT_EQ(retired[0].token,old);
  r.shutdown();auto shutdown=r.drain_dispatch(.04);ASSERT_EQ(shutdown.size(),1u);
  EXPECT_EQ(shutdown[0].token,current);EXPECT_EQ(shutdown[0].sequence,0u);
  EXPECT_EQ(shutdown[0].origin,DispatchOrigin::Shutdown);
}
TEST(Dispatch, FinalWireOrderAssignsMonotonicIDsAcrossClientsAndPriorities) {
  Router r(42);auto a=client("A",1),b=client("B",2),c=client("C",3);
  auto ta=bind(r,a),tb=bind(r,b),tc=bind(r,c);
  r.enqueue(ta,42,1,.1,3,query(1),.01);
  r.enqueue(tb,42,1,.1,0,command(2),.01,true);
  r.enqueue(tc,42,1,.1,1,c.stops[0],.01);
  auto d=r.drain_dispatch(.02);ASSERT_EQ(d.size(),3u);
  EXPECT_EQ(d[0].token,tc);EXPECT_EQ(d[1].token,tb);EXPECT_EQ(d[2].token,ta);
  for(size_t i=0;i<d.size();++i)EXPECT_EQ(d[i].dispatch_id,i+1);
}
TEST(Dispatch, FailedSendHasNoSuccessAndCannotBeRetried) {
  Router r(42);auto c=client("A",1);auto token=bind(r,c);
  r.enqueue(token,42,1,.1,0,command(1),.01,true);auto d=r.drain_dispatch(.02);
  SendCompletionBoundary boundary(42);unsigned attempted=0;auto clock=[] {return 21000000u;};
  EXPECT_THROW(boundary.transmit(d[0],[&](const Frame&){++attempted;throw std::runtime_error("partialsend");},clock),std::runtime_error);
  EXPECT_EQ(boundary.last_attempt(),1u);EXPECT_EQ(boundary.completed_count(),0u);
  EXPECT_THROW(boundary.transmit(d[0],[&](const Frame&){++attempted;},clock),std::invalid_argument);EXPECT_EQ(attempted,1u);
  r.enqueue(token,42,2,.1,1,c.stops[0],.022);auto fd=r.drain_dispatch(.023);
  auto done=boundary.transmit(fd[0],[&](const Frame&){++attempted;},[]{return 24000000u;});
  EXPECT_EQ(done.dispatch.sequence,2u);EXPECT_EQ(boundary.completed_count(),1u);
}
TEST(Dispatch, WrongEpochAndClockRejectBeforeSendWithoutConsumingTheItem) {
  Router r(42);auto token=bind(r,client("A",1));r.enqueue(token,42,1,.1,0,command(1),.01,true);
  auto d=r.drain_dispatch(.02);SendCompletionBoundary boundary(42);unsigned sent=0;
  auto bad=d[0];bad.epoch=43;
  EXPECT_THROW(boundary.transmit(bad,[&](const Frame&){++sent;},[]{return 21000000u;}),std::invalid_argument);
  EXPECT_THROW(boundary.transmit(d[0],[&](const Frame&){++sent;},[]{return 19000000u;}),std::invalid_argument);
  EXPECT_EQ(sent,0u);EXPECT_EQ(boundary.last_attempt(),0u);
  auto done=boundary.transmit(d[0],[&](const Frame&){++sent;},[]{return 21000000u;});
  EXPECT_EQ(sent,1u);EXPECT_EQ(done.completed_steady,21000000u);
}
TEST(Dispatch, ClockFailureAfterSendNeverCreatesAFalseCompletion) {
  Router r(42);auto token=bind(r,client("A",1));r.enqueue(token,42,1,.1,0,command(1),.01,true);
  auto d=r.drain_dispatch(.02);SendCompletionBoundary boundary(42);unsigned sent=0,reads=0;
  EXPECT_THROW(boundary.transmit(d[0],[&](const Frame&){++sent;},[&]{return ++reads==1 ? 22000000u : 21000000u;}),std::runtime_error);
  EXPECT_EQ(sent,1u);EXPECT_EQ(boundary.completed_count(),0u);EXPECT_EQ(boundary.last_attempt(),1u);
}
} // namespace
