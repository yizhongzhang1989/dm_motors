# 篡改目标故障的因果核验

`withdrawal_fault_causality.py`只读取已记录证据，不控制机器人，也不修改原运行结果。入口为`review_forged_target(monitor, receipt, recorded_target, raw_fd_ns, expected_source)`。

监护`stop_requested`是回调入口，不是回调内部实际作出停止决定或发送FD的时刻。因此不能要求内部注入早于该字段，也不能用它计算STOP响应延迟。

核验联合检查源身份、首个动态序号之后第6条/修订5、原独立目标与回执一致、诊断原目标未变、注入视图速度恰好增加0.01、仅前5条被接纳、对应raw/target仍待核验、首次失败精确为目标不匹配、同一回调入口及注入/读取/固定截止次序。独立记录的三轴FD必须在读取之后，并逐轴匹配原OffProof。字段缺失或不一致直接拒绝。

本模块不替代原两路STOP、2秒禁能尾、退役或完整进程退出审查，不证明物理性能、精确故障决策时刻或停止完成时限。158实际运行的原审查失败保留，补充审查将时间语义修正单列。测试覆盖1个实际正例、14个证据变异负例及1个正常流程负例。

详见[第1126轮报告](../../../../docs/bilateral-withdrawal-forgery-and-physical-binding-20261201.md)。
