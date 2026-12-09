#include "can_bus/send_completion.hpp"
#include <gtest/gtest.h>
#include <algorithm>
using namespace can_bus;

namespace {
Dispatch cutoff() {
  Dispatch d;
  d.epoch=42; d.token="C-owner"; d.client_name="C";
  d.origin=DispatchOrigin::PulseCutoff; d.dispatch_id=1;
  d.selected_steady=10; d.priority=1; d.frame.id=3;
  d.frame.length=8; std::fill_n(d.frame.data.begin(),7,255);
  d.frame.data[7]=253;
  return d;
}
}

TEST(PulseCutoff, ExactStopGetsACompletionAndCannotBeReplayed) {
  SendCompletionBoundary b(42); auto d=cutoff(); int sent=0;
  auto send=[&](const Frame& f){++sent; EXPECT_EQ(f.id,3u); EXPECT_EQ(f.data[7],253);};
  auto clock=[](){return 11u;};
  auto result=b.transmit(d,send,clock);
  EXPECT_EQ(result.dispatch.origin,DispatchOrigin::PulseCutoff);
  EXPECT_EQ(result.completed_steady,11u); EXPECT_EQ(sent,1);
  EXPECT_THROW(b.transmit(d,send,clock),std::invalid_argument);
  EXPECT_EQ(sent,1);
}

TEST(PulseCutoff, ANewOriginCannotBeUsedForOrdinaryOrForeignControl) {
  for(int fault=0;fault<9;++fault) {
    SendCompletionBoundary b(42); auto d=cutoff(); int sent=0;
    switch(fault) {
      case 0:d.frame.id=1;break;
      case 1:d.frame.data[7]=252;break;
      case 2:d.frame.data[0]=127;break;
      case 3:d.frame.length=7;break;
      case 4:d.sequence=1;break;
      case 5:d.active=true;break;
      case 6:d.priority=0;break;
      case 7:d.epoch=43;break;
      case 8:d.origin=static_cast<DispatchOrigin>(4);break;
    }
    EXPECT_THROW(b.transmit(d,[&](const Frame&){++sent;},[](){return 11u;}),std::invalid_argument);
    EXPECT_EQ(sent,0);
  }
}

TEST(PulseCutoff, RouterDiscardsControlsButKeepsFeedbackAndReadRoute) {
  Router r(42); Client c; c.name="C"; c.max_tx_hz=500;
  c.tx={{3,0x7ff,false,0,{},{}},{0x7ff,0x7ff,false,0,{3,0},{255,255}}};
  c.stops={cutoff().frame}; auto token=r.add(c,0);
  r.heartbeat(token,42,1,true,false,0);
  Frame control; control.id=3; control.data[0]=127;
  Frame query; query.id=0x7ff;query.data[0]=3;query.data[2]=0x33;query.data[3]=81;
  r.enqueue(token,42,1,.1,0,control,.001,true);
  r.enqueue(token,42,2,.1,3,query,.001,false);
  r.pulse_cutoff(token,3);
  EXPECT_FALSE(r.clients.at(token).revoked);
  EXPECT_TRUE(r.clients.at(token).receive_ready);
  auto out=r.drain_dispatch(.002);ASSERT_EQ(out.size(),2u);
  EXPECT_EQ(out[0].origin,DispatchOrigin::PulseCutoff);
  EXPECT_EQ(out[0].frame.data[7],253);
  EXPECT_EQ(out[1].frame.id,0x7ffu);EXPECT_EQ(out[1].sequence,2u);
  EXPECT_EQ(r.rejected,1u);
  EXPECT_THROW(r.pulse_cutoff(token,1),std::invalid_argument);
  EXPECT_THROW(r.pulse_cutoff("unknown",3),std::invalid_argument);
}
