#include "dm_motor_control/exclusive_control.hpp"
#include <gtest/gtest.h>
#include <limits>
using dm_motor::ExclusiveControl;
namespace {
const std::string root(64,'a'), old_writer(64,'b'), brake_writer(64,'c'), next_root(64,'d');
TEST(ExclusiveControl, LegacyAndRequiredStartupAreDistinct) {
  ExclusiveControl legacy,required(true);
  EXPECT_NO_THROW(legacy.authorize_target("old","",1));
  EXPECT_THROW(required.authorize_target("old","",1),std::runtime_error);
  EXPECT_THROW(required.authorize_root("root","",1),std::runtime_error);
}
TEST(ExclusiveControl, WriterCannotBecomeOwnerOrChangeItsLease) {
  ExclusiveControl g;g.claim("guardian",root,1,1);
  g.delegate("guardian",root,"source",old_writer,1.01);
  EXPECT_NO_THROW(g.authorize_target("source",old_writer,1.02));
  EXPECT_THROW(g.authorize_target("guardian",root,1.02),std::runtime_error);
  EXPECT_THROW(g.renew("source",old_writer,1,1.02),std::runtime_error);
  EXPECT_THROW(g.delegate("source",old_writer,"source",brake_writer,1.02),std::runtime_error);
  EXPECT_THROW(g.authorize_root("source",root,1.02),std::runtime_error);
}
TEST(ExclusiveControl, HandoverRejectsOldCapabilityEvenWithNewTimestamp) {
  ExclusiveControl g;g.claim("guardian",root,1,1);
  g.delegate("guardian",root,"source",old_writer,1.01);
  g.delegate("guardian",root,"guardian",brake_writer,1.02);
  EXPECT_THROW(g.authorize_target("source",old_writer,1.03),std::runtime_error);
  EXPECT_THROW(g.authorize_target("guardian",old_writer,1.03),std::runtime_error);
  EXPECT_NO_THROW(g.authorize_target("guardian",brake_writer,1.03));
}
TEST(ExclusiveControl, ExpiryStopsOnceAndDoesNotRestoreLegacyAcceptance) {
  ExclusiveControl g;g.claim("guardian",root,.02,1);
  g.delegate("guardian",root,"source",old_writer,1.01);
  EXPECT_FALSE(g.expire(1.019));EXPECT_TRUE(g.expire(1.02));EXPECT_FALSE(g.expire(1.021));
  EXPECT_THROW(g.authorize_target("source",old_writer,1.02),std::runtime_error);
  EXPECT_THROW(g.renew("guardian",root,1,1.021),std::runtime_error);
  EXPECT_THROW(g.renew("guardian",root,1,1.019),std::runtime_error);
  EXPECT_THROW(g.claim("other",next_root,1,1.021),std::runtime_error);
  EXPECT_NO_THROW(g.release("guardian",root,1.022));
  EXPECT_TRUE(g.required());EXPECT_THROW(g.authorize_target("source","",1.023),std::runtime_error);
  g.claim("guardian",next_root,1,1.024);
  EXPECT_THROW(g.authorize_root("guardian",root,1.025),std::runtime_error);
}
TEST(ExclusiveControl, StopRevokesWriterButRequiresExplicitNewDelegation) {
  ExclusiveControl g;g.claim("guardian",root,1,1);
  g.delegate("guardian",root,"source",old_writer,1.01);g.revoke_writer();
  EXPECT_THROW(g.authorize_target("source",old_writer,1.02),std::runtime_error);
  EXPECT_NO_THROW(g.authorize_root("guardian",root,1.02));
  g.delegate("guardian",root,"source",brake_writer,1.03);
  EXPECT_NO_THROW(g.authorize_target("source",brake_writer,1.04));
}
TEST(ExclusiveControl, InvalidOperationsDoNotReplaceLiveAuthority) {
  ExclusiveControl g;g.claim("guardian",root,1,1);
  g.delegate("guardian",root,"source",old_writer,1.01);
  EXPECT_THROW(g.claim("other",next_root,1,1.02),std::runtime_error);
  EXPECT_THROW(g.delegate("guardian",root,"source",root,1.02),std::invalid_argument);
  EXPECT_THROW(g.renew("guardian",root,std::numeric_limits<double>::quiet_NaN(),1.02),std::invalid_argument);
  EXPECT_NO_THROW(g.authorize_target("source",old_writer,1.03));
}
}  // namespace
