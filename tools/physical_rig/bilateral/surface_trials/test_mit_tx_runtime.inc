
TEST_F(RuntimeTest, MitContextTravelsWithExactTargetAndClearsOnStopAndNeutral)
{
 ready();enable("a");Target t;t.torque=.123456789;t.kd=.8;
 t.provenance={true,false,"context-app","",3,9,uint64_t(now*1e9),uint64_t((now+.05)*1e9),1234};
 bus->command("a",t,now);transport->sent.clear();step();
 auto it=std::find_if(transport->sent.begin(),transport->sent.end(),[](const auto& f){return f.tx_context.origin.present;});
 ASSERT_NE(it,transport->sent.end());EXPECT_EQ(it->tx_context.origin.sequence,9u);EXPECT_EQ(it->tx_context.origin.source_id,"context-app");
 EXPECT_DOUBLE_EQ(it->tx_context.feedforward,t.torque);EXPECT_EQ(it->tx_context.prepared_steady,uint64_t(now*1e9));
 EXPECT_EQ(it->data,target_frame(1,t,{}).data);EXPECT_GT(it->tx_context.feedback_count,0u);
 bus->disable("a",now);transport->sent.clear();step(3);
 for(const auto& f:transport->sent)EXPECT_FALSE(f.tx_context.origin.present);
 enable("a");bus->command("a",t,now);bus->neutralize("a","context test");transport->sent.clear();step();
 for(const auto& f:transport->sent)EXPECT_FALSE(f.tx_context.origin.present);
}
