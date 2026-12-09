#include "dm_motor_control/runtime.hpp"
#include "can_bus/router.hpp"
#include "can_bus/send_completion.hpp"
#include "can_bus/mit_tx_context_ros.hpp"
#include <gtest/gtest.h>
#include <limits>
namespace {
using can_bus::MitTxContext;
can_bus::Frame wire(const dm_motor::Frame& f) {
 can_bus::Frame w;w.id=f.id;w.length=f.length;std::copy(f.data.begin(),f.data.end(),w.data.begin());return w;
}
std::pair<can_bus::Frame,MitTxContext> sample(double ff=.123456789) {
 dm_motor::Target t;t.kd=.8;t.torque=ff;
 t.provenance={true,false,"app","",7,13,1000000000,1050000000,1234567};
 t.provenance.publisher_id="publisher-1";
 auto f=dm_motor::target_frame(1,t,{12.5,50,10});auto& c=f.tx_context;
 c.feedback_received_steady=1001000000;c.feedback_count=123;c.prepared_steady=1002000000;
 c.feedback_position=.01;c.feedback_absolute_position=.01;c.feedback_velocity=.02;c.absolute_position_valid=true;
 return {wire(f),c};
}
TEST(MitContext, OriginalFloatAndRosRoundtripRetainEveryField) {
 auto [f,c]=sample();auto encoded=can_bus::encode_context(c);auto d=can_bus::decode_context(encoded);
 EXPECT_DOUBLE_EQ(d.feedforward,.123456789);EXPECT_NE(d.feedforward,can_bus::inspect_mit_context(f,c,1003000000).decoded_feedforward);
 EXPECT_EQ(d.origin.publisher_id,"publisher-1");EXPECT_EQ(d.origin.source_id,"app");EXPECT_EQ(d.origin.lifecycle,7u);EXPECT_EQ(d.origin.sequence,13u);
 EXPECT_EQ(d.origin.accepted_steady,1000000000u);EXPECT_EQ(d.origin.valid_until_steady,1050000000u);
 EXPECT_EQ(d.origin.source_stamp_ns,1234567);EXPECT_EQ(d.feedback_count,123u);
 EXPECT_EQ(d.feedback_received_steady,1001000000u);EXPECT_EQ(d.prepared_steady,1002000000u);
 EXPECT_DOUBLE_EQ(d.feedback_absolute_position,.01);EXPECT_TRUE(can_bus::inspect_mit_context(f,d,1003000000).eligible);
}
TEST(MitContext, TorqueGuardUsesDecodedPDAndFeedforward) {
 auto [f,c]=sample(.1);c.feedback_velocity=-2;
 auto r=can_bus::inspect_mit_context(f,c,1003000000);EXPECT_FALSE(r.eligible);EXPECT_STREQ(r.reason,"full native torque");EXPECT_GT(r.decoded_full_torque,1.6);
 auto [g,a]=sample();auto decoded=dm_motor::decode_mit(dm_motor::target_frame(1,dm_motor::Target{dm_motor::Mode::Mit,0,0,0,.8,.123456789},{12.5,50,10}),{12.5,50,10});
 EXPECT_NEAR(can_bus::inspect_mit_context(g,a,1003000000).decoded_full_torque,decoded.kd*(decoded.v-.02)+decoded.t,1e-14);
}
TEST(MitContext, WrappedCoordinateCannotPermitNativeP) {
 auto [f,c]=sample();c.feedback_absolute_position=-334;EXPECT_TRUE(can_bus::inspect_mit_context(f,c,1003000000).eligible);
 c.kp=1;auto r=can_bus::inspect_mit_context(f,c,1003000000);EXPECT_FALSE(r.eligible);EXPECT_STREQ(r.reason,"feedback coordinate domain");
}
TEST(MitContext, InvalidFreshnessAndSourceAreRejectedWithoutMutation) {
 auto [f,c]=sample();const auto orig=f;
 auto check=[&](MitTxContext x){EXPECT_FALSE(can_bus::inspect_mit_context(f,x,1003000000).eligible);EXPECT_EQ(f.data,orig.data);};
 auto x=c;x.origin.present=false;check(x);x=c;x.origin.held=true;check(x);x=c;x.origin.source_id.clear();check(x);x=c;x.origin.publisher_id.clear();check(x);
 x=c;x.origin.lifecycle=0;check(x);x=c;x.origin.sequence=0;check(x);x=c;x.origin.valid_until_steady=1002999999;check(x);
 x=c;x.feedback_received_steady=0;check(x);x=c;x.feedback_received_steady=1002000001;check(x);x=c;x.prepared_steady=1003000001;check(x);
 EXPECT_FALSE(can_bus::inspect_mit_context(f,c,1021000001).eligible);EXPECT_TRUE(can_bus::inspect_mit_context(f,c,1021000000).eligible);
}
TEST(MitContext, WrongBytesRouteMappingAndNonfiniteCannotQualify) {
 auto [f,c]=sample();auto g=f;g.data[7]^=1;EXPECT_FALSE(can_bus::inspect_mit_context(g,c,1003000000).eligible);
 g=f;g.id=2;EXPECT_FALSE(can_bus::inspect_mit_context(g,c,1003000000).eligible);
 for(int which=0;which<4;++which){auto x=c;if(which==0)x.feedforward=std::numeric_limits<double>::quiet_NaN();if(which==1)x.mapping_t=0;if(which==2)x.feedback_velocity=51;if(which==3)x.kd=6;EXPECT_FALSE(can_bus::inspect_mit_context(f,x,1003000000).eligible);}
}
TEST(MitContext, CoalescingKeepsAtomicSourceAndFloatAndStopDropsThem) {
 auto [f,a]=sample(.123456789);auto [g,b]=sample(.123456790);ASSERT_EQ(f.data,g.data);
 can_bus::Router r(42);can_bus::Client c;c.name="driver";c.tx={{1,0x7ff,false,0,{},{}}};c.max_tx_hz=500;
 auto stop=wire(dm_motor::special_frame(1,0xfd));c.stops={stop};auto token=r.add(c,1);r.heartbeat(token,42,1,true,false,1,1000000000,f);
 b.origin.source_id="next_app";b.origin.lifecycle=8;b.origin.sequence=1;
 r.enqueue(token,42,1,.1,0,f,1.001,true,1001000000,a);r.enqueue(token,42,2,.1,0,g,1.002,true,1002000000,b);
 auto d=r.drain_dispatch(1.003);ASSERT_EQ(d.size(),1u);EXPECT_EQ(d[0].context.origin.source_id,"next_app");EXPECT_DOUBLE_EQ(d[0].context.feedforward,b.feedforward);
 uint64_t now=1003000001;can_bus::SendCompletionBoundary boundary(42);auto done=boundary.transmit(d[0],[](const auto&){},[&]{return now++;});EXPECT_EQ(done.dispatch.context.origin.lifecycle,8u);
 r.enqueue(token,42,3,.1,0,f,1.004,true,1004000000,a);r.enqueue(token,42,4,.1,1,stop,1.004,false);d=r.drain_dispatch(1.005);
 ASSERT_EQ(d.size(),1u);EXPECT_EQ(d[0].priority,1);EXPECT_FALSE(d[0].context.origin.present);
 r.heartbeat(token,42,2,false,true,1.006,1006000000,f);d=r.drain_dispatch(1.007);ASSERT_EQ(d.size(),1u);EXPECT_FALSE(d[0].context.origin.present);
}
TEST(MitContext, StaleSelectedContextRemainsObservableButIsIneligible) {
 auto [f,c]=sample();const auto before=f.data;auto r=can_bus::inspect_mit_context(f,c,1060000000);
 EXPECT_FALSE(r.eligible);EXPECT_EQ(f.data,before);EXPECT_TRUE(c.origin.present);
}
}
