# 高刚度、低拖动阻力双边力控实现教程

**当前适用边界（2026-12-02）：** 部分空载与撤力组件已有进展，整套K20–1000使用资格仍未完成。部署、目标和后续动作以[唯一当前状态](bilateral-current-status.json)及[最新流程复核](bilateral-goal-and-workflow-review-20261202.md)为准。以下历史实现和参数不构成当前双面台架的启动准入。

**2026-11-19：** [双面实测、可调阻尼和空载输入力矩对照](bilateral-surface-usability-20261119.md)。此前九档接触报告不能替代不同表面和轻拖动验证。

**更新（2026-11-18）：** [实机接触／释放结果及逐项证据](bilateral-contact-results-20261118.md)。K20、50、75、100、200、300、500、750、1000 九个指定增益均有本工装有限接触、释放与停机的完整原始帧审计。最终连续候选采用对称平滑弹簧限力 0.64 N·m，九档均完成实测、1,672/1,672 个有界模型工况通过；完整 P+D+FF 的 0.8 N·m 硬门不变。K500、K750、K1000 高频目标为 50，与较早 K200/高频75 或 T7 不同。

在本轮实验配置中，K 是弹簧的静态系数。固定 K500 的独立研究 profile 用 K_HF=50、τ=0.5 s；固定 K1000 同样用 K_HF=50、τ=1.5 s。原生 MIT P0/D1，A/B 带时间标记的共同位置先做频率整形，再计算差分力矩；不使用 Maxwell、摩擦前馈或最近邻力矩编码。实验程序要求两个目标都通过带当前速度项的 0.8 N·m 预发布检查，才发送这一对目标。以上是有界实测配置，未替换生产节点。

**此前实际 contact26-008 已失败并完成停机：ABC 新鲜禁能，研究节点 PID 1378548 已关闭。** [实际记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-ordinaryK20-contact26-008/result.json)的 source 为 `bilateral_1ecb9e2659162b2`；当前累计 **132 次采集启动／112 份完成有限记录／141 次使能尝试**。此前约 1.057488 s 的 IDLE 就绪已通过，但本次有限协议未完成。

008 在 monitor 初始化后约 **0.9886 s** 达成一次 READY；CAP 准入采用 A 的 RELIABLE 回复与 B 的临时 BE 回复，两只临时读者均成功销毁。AB START 已接受，monitor 内部 ACTIVE 持续约 **0.200 s**，但 B 轴维护证据未闭合，未发出 `ACTIVE_OBSERVED`；parent 因此前置条件缺失而没有 BEGIN，也没有 C ENABLE 或 C GO。[完整启动诊断](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-CONTACT26-ACTUAL008-STARTUP-DIAGNOSTIC.json)保留 B queued 请求 659 与成功读回请求 668：相同 source／request／header 的回复在 monitor 比 recorder 晚约 **0.628／0.532 s** 才进入回调，均在 monitor 停机之后。它证明两个读者的处理时序不同，不唯一定位 DDS 原因，也没有证明 parent 的反馈订阅失效。

原 26 s GO 输入、正常 100 ms 中性段及 C-off 五秒观察均未运行，**完整协议 false、六指标为空**。008 原始帧前缀与双份完整禁能尾的独立审计仍在准备，不能预写通过。仅将 monitor A/B MotorReply 改为 BE256、C 保留 RELIABLE256 的新候选正在静态制作，**尚未测试**；原源／请求／操作号、RID32、禁能与 owner 门，以及启动、力矩、时限和尾段要求不变。

此前 [IDLE007 失败](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-ordinaryK20-contact26-007/FAILURE.json)保留：十秒内 `paired=false`，GetParameters 未发送，无 ENABLE 或目标，节点已关闭。ordinary A/B 反馈单独改为 BE256 后，[原 11 项私域检查及 3 项端点检查](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-ORDINARY-K20-NODE-SOFTWARE-CONCLUSION002.json)通过；T7/default 及其余接口、控制数学不变。端点 history/depth 实际均为 `UNKNOWN/0`，仍记未观测，256 的请求由源码证明；不能将软件和一次 IDLE 就绪写成全部延迟已修复。

**此前实际 contact26-006：六秒 READY 期限到期，无 producer、无 ENABLE。** ROOT 已关闭 PID 1374939 及旧研究节点、确认 ABC 禁能；累计 **131／112／139**。[独立保存审计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-prestart-audit006/AUDIT.json)通过无驱动和双份完整 raw／typed 两秒禁能尾，**完整协议 false、六指标为空**；原失败及 coverage 清理异常保留。A CAP 1345 在 recorder BE4096／monitor RELIABLE256 的回调时间分别为 3050048.281048／3050053.193656 s，不能唯一归因。临时 BE CAP 读者随后通过两项纯检查并用于上述 008，未替代维护回复证据。

[八秒只读双读者对照](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-REPLY-DELIVERY-OBSERVER-REVIEW001.json)收到八对相同的 2752 字节 CAP CDR，RELIABLE／BE 源年龄均小于 1 ms，未复现五秒延迟。观察进程的发现流量 socket 在订阅建立阶段已有 50 次丢弃，采集中未再增加，用户数据 socket 为零；namespace UDP 错误增量不能单独归因。大包／分片因果未证，小拓扑结果不替代完整监视器验证。

[一次新进程缓冲区对照](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-REPLY-RECEIVEBUFFER-REVIEW001.json)确认四个 FastDDS socket 的接收缓冲区为 425984 字节，但发现流量 socket 仍有启动丢弃 172→172，用户数据为零；八对 CAP 的 RELIABLE／BE 最大源年龄为 .970／1.125 ms。扩容生效不等于消除启动丢弃，两次运行也不能作因果强弱比较。旧 XML、环境和内核参数未改，新环境未选作实际试验；上述 008 仍使用原环境。

父程序 C 准备回调修改的两项纯检查及软件汇总已通过，但 006 未进入使能后验证。此前 contact005 在 5.6419 s READY 后实际使能 ABC，父程序在原 50 ms C 准备门失败，而 monitor 约 20.55 ms 已确认；C GO 未开始，其启动来源及双尾独立审计通过。6 s 禁能准备、原 32／35／40 s 预算及 46 s 证据上限均未放宽。见[完整记录、软件范围与模型比较图](ordinary-k20-baseline-20261118.md)；运动、接触释放、平顺和高 K 目标仍未验收。

**此前实际 005：输入开始后 3.229106 s 因 parent 的 native80 反馈超过原 20 ms 新鲜度门而停止。** monitor 随后记录 ParentABORT，原速度、行程和力矩峰值门未触发。[独立保存审计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-c26-actual-audit005/AUDIT.json)通过来源及 parent／monitor 两份完整两秒禁能尾检查；26 s 输入及正常撤回／五秒观察未完成，**完整协议 false、六指标为空**。ABC 已禁能、旧 001–005 研究节点关闭，累计 **127 次采集启动／112 份完成有限记录／136 次使能尝试**。保存时序显示来源继续而 recorder 处理延后，不能证明 parent DDS 队列或唯一 GC 原因。见[005 记录与时序边界](ordinary-k20-baseline-20261118.md#ordinary005-native-stale)；[004 启动前失败及软件修复记录](ordinary-k20-baseline-20261118.md#ordinary004-prestart)保留。生产 b38 未改，真实运动、接触释放和高 K 目标仍未验收。

此前[普通 K20 实际 002](ordinary-k20-baseline-20261118.md#002联合加载前缀与-native80-失鲜停止)在 C 输入开始后 **25.3765065 s** 因 native80 反馈失鲜中止，未完成 26 s 输入、正常 100 ms 中性段及 C-off 后 5 s ACTIVE，没有六指标或接触释放通过结论。保存证据审计及 parent／monitor 双两秒 ABC 禁能尾独立复核通过，**完整协议仍为 false**；首次审计的捕获边界失败保留，修正版明确不验证 recorder 结束后的三条 parent latest。B 的 3173 条前缀有效 RID81 恒定，compact ±1 格不能证明真实运动或接触。该轮计数为 124／112／133；001 启动前失败及八模型、节点 11 项软件通过记录保留，生产 b38 不变，目标未完成。以下为较早阶段记录，当前状态及计数以页首 contact26-008 段为准。

后续[普通 K20 加载／反坡模型](ordinary-k20-baseline-20261118.md#ordinary-contact26-models)的 −153／+134 码候选，八例通过有限门、条件接触后完整离端见证及独立保存审计；四个零摩擦例离端窗的相对 PP 仍超原 3 mrad 门。C-off 五秒窗通过不能替代此前失败，模型中心相位和材料条件也不能当作当前真实状态。软件、私域及模型证据均未完成真机接触资格，随后选定的有限实际响应采集在准备阶段失败，未执行波形，原定范围也不是平顺验收。

相同 plan004 只更新 readonly005 初值后的[模型005评审](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-ORDINARY-K20-CONTACT26-MODEL-REVIEW002.json)已确认八例有限门、raw 和条件接触／完整离端通过；四例 GO 窗 PP 仍失败，八例 C-off 窗满足六项。最大 C 真行程 .0491428243 rad 更接近原 .05 rad 界，没有新增实际或平顺合格结论。

2026-11-18新增[命令感知 shadow 对照](command-aware-shadow-20261118.md)：三组纯检查及八条离线状态历史完成，无数值／历史失败；但六个有本轴命令的轴×时距组合，整记录误差均差于 no-command 对照，C 禁能的两项相同。少数阶段 RMSE 改善未改变总体失败，**不部署现预测器**；这是量化报告位置预测，非真实轴端精度或闭环稳定性证明，生产与真实计数不变。

后续状态日志诊断已完成，重放预测与原文件逐字节相同，确认撤驱后保留的估计负载项造成内部虚假预测加速度；这是离线预测器的计算机制，未证明真机加速度或真实接触振源。

2026-11-18新增[零外部脉冲对照](t7-coff-pulse-study-20261118.md#zero-input)：四例已完成，J1两例满足运动门及六指标，J4两例仍有约6 Hz、相对RMS约4.17–4.18 mrad的ACTIVE振动并在禁能尾越过行程门，说明所选J4模型无需外加脉冲也会失败；原脉冲结果与拒绝实际执行的结论不变。

2026-11-18最新：[T7 K500、C禁能的单A负向.12 Nm／20 ms脉冲](t7-coff-pulse-study-20261118.md)已完成6项纯检查、1个旧C26完整字节回归及8个模型：6个通过全程运动门，2个J4零摩擦例在禁能尾段滑行越过.05 rad门。八例均有完整5秒ACTIVE评分窗；J1零摩擦相对PP为5.722 mrad，J4零摩擦相对RMS约4.16 mrad，均超指标。仅四个全程未动的原摩擦案例满足六门，不能作为运动验证。**拒绝当前实际试次，继续结构修复；研究节点未在实际硬件域启动、未部署。** 生产b38仍K500/T.04/Dc.65，三轴禁能，真实计数122／112／130不变，目标未完成。

此前[T7双边K500／K1000缓慢接触筛查](t7-k500-k1000-contact-screen-20261118.md)的16个模型保留12个完整通过、4个J4零摩擦行程失败；K1000／J4／原摩擦／硬挡板在C-off后仍有约3 Hz振动，相对RMS .638201 mrad超原.5门。隔离研究node在构建与实际部署运行库环境中均通过同一组8项私域软件检查，但这些软件结果及有限模型窗口不构成真实运动资格。

2026-11-18补充：[A/C慢速加载、反向与卸载](ac-quasistatic-path-study-20261118.md)已完成八个有限模型及一次26秒真机测试，在线与独立原始数据检查通过，启动摘要快照缺陷已由当时事件与原始帧核对并单独记录。双轴负载分配和回零残差仍与旧模型不同。此前[B侧加载／卸载](b-stop-load-release-20261118.md)的原始审计通过。累计122次采集启动／112份完成记录／130次使能尝试；三轴禁能，生产配置未改，高K双边目标仍未完成。

**新增有界能量偿还阻尼未通过仿真。** 固定新案例在32／64kHz分别于1.740／1.756s加载阶段超速停止，早于原T7对照；两档各92项纯检查及关闭功能的九文件回归通过，但不代表控制效果通过。完整禁能尾段保留，尚无五秒释放窗口，没有新真机动作。后续去量化单变量诊断也在1.748s加载阶段失败，单独去除PC速度量化不足以修复；100项检查及原九文件回归通过。生产仍K500/T.04、三轴禁能。见[完整控制律、曲线及失败分析](bounded-repayment-tdpc-20261118.md)。

**当前工装与进度（2026-11-18）：** AC已重新连接，B有刚性／厚硅胶双面挡板，用户已清空现场并授权持续分阶段全自动测试。最新独立A原生P164/D1的反向120码、10s往返及原始记录审计通过，B/C保持禁能，A/C固定原点位移峰35.096／33.951mrad，C跨越90个compact格；末尾ABC已独立确认禁能。累计120次采集启动／110份完成计划或有限记录／127次使能尝试。该次检验先前冻结的联轴器模型，独立预测数据合格，但18个冻结模型全部未达原误差标准；生产仍为K500-only、Maxwell T=.04，全K范围与新工装接触释放验收未完成。下文旧工装、S19及较早计数属于历史。见[最新真实结果](ac-reconnected-two-face-tests-20261117.md#native-reverse120-actual)及[当前结论](k20-k1000-current-summary.md)。

**硬接触修复进展（2026-11-17）：** A/B 独立手柄模型可在持续握持假设下定性复现约 5 Hz 减力回摆。K500 慢整形＋Maxwell60/T.02＋local D.2＋nearest FF 候选已完成第六次 A/B 四脉冲及五秒 ACTIVE 观察。T.02 接触仿真曾在 64 kHz 与负量化相位下未达到释放减半；随后只将 Maxwell 时间常数改为 .04 s，固定 10 个接触和 8 个自由协议案例均通过原条件，两个边界案例约从 65 mrad 降至 47 mrad。T.04 现已独立完成 trial007 四脉冲及五秒 ACTIVE 观察，在线和完整记录审计通过；三轴均禁能，C 不驱动，AC 保持机械断开。默认选项仍关闭，本次新现场确认的有限范围已完成，未开启人工接触会话。新手柄定量预测与真实接触修复仍未验收。见[第七次结果、图及解释边界](ab-handles-contact-release-fix-20261117.md#t004-trial007)。

本文说明当前差模力矩双边控制的算法、软件接口、跨机器部署及验收。全文使用SI单位：rad、rad/s、Nm、s。当前主路径为 `differential_torque`：主机计算反向弹簧力，电机保留本地速度阻尼；两轴共同运动时不施加世界坐标位置约束。实际运动仍有惯量、速度滤波与通信延迟带来的动态反力。

**最新手动试验（2026-11-17）：** 用户拆除A/C连接、恢复A/B手柄后，开启的是名义DC K500／高频12.5／τ.5 s、P0/D1.305、摩擦补偿比例0的S19会话。144秒硬接触与释放记录确认明显振荡，三个典型窗约4–5 Hz；误差过零后仍可继续发送原方向弹簧请求。尚未修复或通过接触验收。该记录结束时A/B仍使能、C禁能；随后已停止手动会话并完成A004/B001各4秒独立小脉冲，**三轴均禁能**。脉冲的记录与停止检查通过，旧模型对新手柄的定量预测仍不足。后续 T.02 共享候选为 K500/r.025/τ.5、Maxwell60/T.02、Dc.65/local D.2、nearest FF，source `bilateral_e00def015b0d0da`；其第六次有限自由脉冲及五秒观察完整通过，C 无 ENABLE/MIT，并确认三轴禁能。该 T.02 历史结果保留；当前 T.04 的 trial007 自由脉冲也已完成，仍未开启人工接触会话，见第3.7节。真实硬接触仍未验收。见[完整实测与解释](ab-handles-k500-contact-release-20261117.md)。

**本教程的三轴配置基线（2026-11-10）**使用静态名义K=200 Nm/rad、Dc=0.65、本地阻尼B=0.005 Nm·s/rad，原生MIT请求P0/D1.305；弹簧频率整形比例0.375、时间常数40 ms，高频名义刚度趋于75。它不是全频段K200，也不是校准后的机械端口刚度200。配置见[三轴物理配置](../config/bilateral_physical_rig.md)，实测性能及限制见[K200验证报告](shaped-stiffness-200-20261110.md)。后续K20–1000研究使用独立运行参数，当前试次及恢复状态以[研究报告](k20-k1000-control-20261110.md)为准；本段不表示现场控制器此刻正在以K200使能运行。

下文“K200台架配置”及其公式、示例均指这份2026-11-10基线；现场恢复实例的参数另见下段，不能只凭教程示例判断设备当前设置。

通用默认仍为 `shared_reference`。正文标为“基础示例”的K50/Dc0.4975/B0.005、P0/D1用于解释未整形差模控制，不代表当前台架参数。第3.6节及第5节给出当前整形路径；移植时必须一起核对算法、参数、部署版本和验收范围。

截至2026-11-17，独立P0研究版本K1000／高频25／τ2 s已完成第86次真机采集。本次C负向.3 rad/s、固定6码辨识输入的完整来源、原五秒释放和短／长工作点通过，但五项平顺性仍失败；平台固定原点同步误差RMS为1.025618 mrad。该记录通过原CT48四项有限辨识检查，只支持继续离线设计，不能代替同步或减振验收。方向、起点和历史不同的4码／6码记录也不能作为幅值的配对比较。该轮结束时恢复的S19实例经只读确认采用K1000、高频比例.025、τ .5 s、Dc .65和本地D .005，处于Idle且三轴禁能；不能将本教程历史K200基线当作当前运行配置或K1000验收。τ2依赖独立研究源码与验证，不能靠只改K或τ复现。详见[最新实测](high-stiffness-experiments-20261116.md#53-6码负向真机采集完成五秒释放通过五项平顺性仍失败)、[辨识证据及限制](high-stiffness-experiments-20261116.md#54-6码真机记录的条件辨识原四项有限检查全部通过)与[该轮只读状态](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-p500-dynamics-ablation-preparation/ROOT-POST-MODEL-READONLY-001.json)。

另已完成B单轴I_BW（电流环参数）的训练与独立输入对照。两组75%输入各完成1000→2000→1000三段记录，独立频点的位置响应幅值约增大30%–62%，动态模型比仅增益模型更好地预测新频点；高频返回与观测偏差仍限制解释。这不是带宽翻倍、执行τ减半或高K配置建议，也没有新双边平顺通过证据。I_BW已恢复1000，V_BW保持100，该轮结束时S19配置保持上述恢复实例且三轴禁能。见[记录、冻结预测与控制边界](current-loop-bandwidth-experiment-20261117.md)及[末次恢复核验](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-validation-preparation/ROOT-FINAL-RESTORED-001.json)。

11月17日进一步测试了“native位置P＋主机慢弹簧”的条件模型：P50部分频带波动下降但持续同步变差；P150出现速度／方向与平顺性失败，两者均未推广到真机。这条结构需要经过验证的设备本地坐标，并会增加共同位置反馈，不能直接替换本教程的P0路径。见[条件对照与完整失败记录](high-stiffness-experiments-20261116.md#47-11月17日本地p50四组对照完成改善部分相对波动但尚未消除旧模型振动)。

最新[独立A/C标定](2026-11-06-independent-ac-calibration.md)和[联轴减阻对照](2026-11-06-reconnected-friction-comparison.md)保留详细测量；重复阶段记录移入[历史索引](experiment-history.md)。源码精简后的新构建和硬件验收见[清理记录](cleanup-validation.md)。历史结果不替代新机器自身的试验。

目录：

- [1. 目标与适用范围](#scope)
- [2. 三种控制结构及演进原因](#architecture)
- [3. 当前控制律与坐标约定](#law)
  - [3.6 K200弹簧频率整形与离散实现](#spring-shaping)
- [4. 滤波、摩擦与协议编码](#signal)
- [5. 正常控制循环的伪代码](#loop)
- [6. 生命周期、反馈失鲜与停机](#lifecycle)
- [7. 软件组成与移植接口](#software)
- [8. 在另一台计算机上构建和仿真](#simulation)
- [9. 创建真机部署配置](#hardware-config)
- [10. 新机器上的调试顺序](#commissioning)
- [11. 自动和人工验收](#acceptance)
- [12. 数据记录与效果评价](#measurement)
- [13. 常见问题定位](#troubleshooting)
- [14. 已验证结果、边界及交付清单](#evidence)

相同硬件换计算机时，可先按第8、9节完成构建和配置，再按第10、11节调试验收，并用第12节保存记录。更换电机或在非ROS平台实现时，先阅读第3～7节，明确坐标、控制律、采样时间和停止接口，再开始移植。第2节解释从最初方案到当前方案的变化及其原因。

实施时可复制[迁移验收记录模板](bilateral-control-deployment-record.md)，逐项填写本机配置与每轮实验路径。模板中的结果默认“未执行”；本教程中的历史通过记录不作为新机器的验收结果。

<a id="scope"></a>
## 1. 目标与适用范围

双边力控需要同时处理两种运动：

| 运动 | 例子 | 期望行为 |
| --- | --- | --- |
| 相对运动，也称差模 | A 转动而 B 未跟上；两轴向相反方向运动 | 较大恢复力和阻尼，使两轴保持相对关系 |
| 共同运动，也称共模 | 两轴以相同的方向映射、相近速度一起转动 | 尽量少的阻力，不把两轴固定到世界坐标 |

本实现是基于位置、速度反馈的双向耦合，没有独立外力传感器闭环。电机报告力矩不等于操作者手力。它支持方向映射 d=+1 或 −1，未实现任意位置比例、力矩比例、多自由度雅可比映射或主动惯量抵消。

迁移分为两种情况：

1. **相同电机及适配器，换计算机**：重点检查软件版本、串口、ID、协议量程、坐标、标定文件、调度与通信时间。
2. **换电机、驱动器或机械传动**：还要适配实际力矩接口、本地速度反馈、输出轴单位、惯量、摩擦、负载和内部动态，重新选择增益并验收。不能只复制 K=50、Kd=1。

项目当前内置的电机 profile 为 `j4310_v11`、`j4310_v12`。其他型号需要先适配驱动和能力检查。纯力矩接口若没有等效的本地速度环，不能直接把这里的 D 项移到一个有较大延迟的主机循环，并继承本次验证结论。

<a id="architecture"></a>
## 2. 三种控制结构及演进原因

### 2.1 最初的对端跟随：native

扣除两轴启动原点并对齐方向后，记相对位置为 e=xA−xB。理想连续控制为：

```text
τA = −K e − Dc(vA − vB) − B vA
τB = +K e + Dc(vA − vB) − B vB
```

早期实现让每个电机直接跟随对端位置和速度，由原生位置环和速度环产生上述耦合。最初默认 K=16、Dc=0.35、B=0.35、控制频率 200 Hz，并使用 0.5 Nm 应用预算；后来提高到 K=50、减小本地阻尼后，暴露出轻推后持续振荡的问题。

实际反馈会经过采样、速度滤波、传输和执行。高刚度放大过时位置产生的误差；有迟滞的速度反馈也不能按理想耗散项理解。31 Hz 的周期约为 32 ms，4 ms 纯延迟就相当于约45°相位滞后。增大 D 可能同时放大这条存在相位误差的通道。

历史真机记录出现约28–31 Hz反相振动。握紧电机时增加的机械阻尼和约束可能压住振动，轻推后释放则可能显露自激。这是与记录相符的机制解释，不是对电机内部滤波节点的唯一辨识。

### 2.2 先稳定相对运动：shared_reference

共享参考取共同位置 c=(xA+xB)/2，两侧原生 Kp=2K，并使用共同速度目标。理想情况下，单轴位置恢复力仍是 ±Ke。

方向已对齐、两轴同时使用相同参考，并忽略量化、内部动态、摩擦补偿及其他独立前馈时，力矩差为：

```text
τA − τB = −2K e − (2Dc+B)(vA−vB)
```

共同参考从力矩差中抵消，使相对恢复更依赖本地反馈，减弱对端参考迟滞的影响。两轴惯量不同、命令到达错相及本地滤波仍限制这个结论。

历史真机对照显示：共享参考在 V_BW=40 Hz 下仍有持续过程纹波；共享参考结合实际读回的 V_BW=100 Hz 才通过正反30°完整流程。因此抑振依据是结构和实际速度反馈条件的共同改变，不能归因于单一摩擦参数。

### 2.3 再消除共同位置拖拽：differential_torque

共享位置参考会落后实际共同运动。若两轴一起以 v 转动，参考滞后 T，每轴的位置误差近似为 −Tv。由于原生 Kp=2K：

```text
每轴额外位置反力 ≈ −2K T v
两轴合计额外反力 ≈ −4K T v
```

K=50、T=0.004、v=1 时，两轴合计约 −0.8 Nm。即使 B=0.005，仍可能明显难推。历史实际 CAN 目标重建得到约3.9–4.3 ms的共同位置滞后，以及约−0.80～−0.86 Nm/(rad/s)的位置项合计斜率，支持这一解释。

当前模式将原生 Kp 设为0，直接发送主机计算的反向弹簧力，去掉滞后的共同位置环；原生 Kd=2Dc+B及共同速度参考继续保留（基础示例为1，当前台架为1.305）。**弹簧经过主机和通信后仍有延迟，P0本身不是无条件稳定保证。** 该结构的参数需要用相应电机模型、实际链路和真机流程共同验证。

11-04版本直接用两轴各自latest位置求弹簧。11-05高速台架暴露了另一条延迟路径：共同速度为v、两轴反馈错时Δt时，伪角差约为vΔt，伪弹簧约为KvΔt。当前实现仅将弹簧位置改为已收到历史中的共同时间插值，见[第6.2节](#common-time-spring)；它没有更改本地速度阻尼，也没有消除全部通信延迟。

| 模式 | 原生 Kp | 原生 Kd | 弹簧实现位置 |
| --- | ---: | ---: | --- |
| native | K | Dc+B | 电机追随对端位置 |
| shared_reference | 2K | 2Dc+B | 电机追随共同位置 |
| differential_torque | 0 | 2Dc+B | 主机计算反向前馈力矩 |

### 2.4 抑振与减阻分别改变了什么

从最初实现迁移时，应保留整个反馈和执行结构，不能只复制一组 K、D 数字：

| 改动 | 解决的具体问题 | 不能据此推断的结论 |
| --- | --- | --- |
| 相同的共同速度目标，保留电机本地原生D | 两轴目标一致且同时执行时，共同参考从差模力矩中抵消；相对速度由本地反馈阻尼抑制 | 异步执行、内部滤波和饱和也会影响闭环 |
| 实际V_BW从40改为100 Hz，并在每次START读回 | 改善本次电机的速度反馈动态；原40 Hz条件下的共享参考仍有纹波 | 寄存器数值100对所有型号都有效，或已经准确辨识内部环路 |
| 主机速度参考使用8 ms低通 | 限制通过通信返回的参考速度高频分量，本地D不串联这个主机滤波器 | 低通本身能消除任意延迟造成的不稳定 |
| 差模主机弹簧、原生P0 | 保留相对刚度，去掉滞后共同位置参考造成的拖拽 | 主机弹簧无延迟，或P0自动保证稳定 |
| 摩擦零速/换向状态机、幅值和变化率约束 | 降低运动阻力，同时避免直接使用速度符号切换大助力 | 摩擦补偿是最初28–31 Hz振荡的唯一原因或唯一解法 |

因此，“不抖”和“轻便”是分两步取得的：共享参考与实际速度反馈条件先改善了相对运动稳定性，差模力矩随后降低了共同运动阻力。去掉原生位置环时仍保留本地D；将P、D一起清零后只发送 `−K·e`，并不是本文方案。

本机历史记录支持上述设计方向，但没有给出任意电机、任意刚度下的稳定性保证。迁移的判据仍是目标参数下的静置、轻推释放、往返和角差全过程测试；第14.2节的新模型失败也说明，更小的标定残差不能替代闭环验证。

### 2.5 历史、通用默认与当前台架对照

这些配置属于不同版本和用途；基础公式中的数值不能直接当作当前台架读回值。

| 项目 | 最初真机默认 | 当前通用真机默认 | 11-04历史差模 | 11-10当前三轴台架 |
| --- | --- | --- | --- | --- |
| 控制结构 | 对端跟随，等效`native` | `shared_reference` | `differential_torque` | `differential_torque` |
| 名义K | 16 | 50 | 50 | 静态200，高频极限75 |
| 弹簧整形 | 无 | 默认关闭 | 无 | r_s=0.375、τ_s=0.04 s |
| 耦合阻尼Dc | 0.35 | 0.4975 | 0.4975 | 0.65 |
| 本地阻尼B | 0.35 | 0.005 | 0.005 | 0.005 |
| 正常未缩放原生Kp / Kd请求 | 16 / 0.7 | 100 / 1 | 0 / 1 | 0 / 1.305 |
| 控制器 / 驱动频率 | 200 / 500 Hz | 500 / 500 Hz | 500 / 500 Hz | 500 / 500 Hz |
| 应用预算`max_torque` | 0.5 Nm | 0 | 0 | 0，当前节点不接受正预算 |
| 原模型摩擦比例 / 每轴合计上限 | 未实现 | 0.6 / 0.2 Nm | 0.6 / 0.2 Nm | 0.3 / 0.4 Nm |
| 附加速度助力 | 无 | 默认0 | 无 | A=0，B=0.02584737521699079 Nm·s/rad |
| RAM速度带宽 | 无本方案核验 | A/B100 Hz | A/B100 Hz | A/B100、C40 Hz |
| 主机反馈调度 | 历史实现 | 以部署为准 | 历史实现 | A/B事件触发，C周期 |
| 差模真机只读许可 | 无该选项 | 默认关闭 | 显式开启 | 显式开启 |

最初的200 Hz指控制器循环，不代表当时驱动也只运行200 Hz。原生增益还需协议编码，表中是请求值，不是精确解码值。只复制K不能复现控制结构、整形、内部带宽和机械状态；当前台架完整参数以[物理profile](../config/bilateral_physical_rig.yaml)及实际读回为准。

<a id="law"></a>
## 3. 当前控制律与坐标约定

### 3.1 坐标与方向只能转换一次

驱动先把原生编码器坐标转换成关节坐标 q、v、τ，处理本轴 `direction` 和 `software_offset`。控制器再使用整数 `direction=d∈{−1,+1}` 表示两轴的相对转向。这两个方向配置不能互相代替。

每次显式START使用新鲜失能反馈建立起点，并在独立V_BW读回后的新鲜配对上重新记录本轮 qA0、qB0：

```text
xA = qA − qA0
xB = d (qB − qB0)
e  = xA − xB + δ
```

式中的位置在实际弹簧路径中取合法共同采集时间的值。正常拖动 δ=0。δ 是自动检测时的虚拟相对角差，不修改编码器零点或软件零偏。START 捕获原点也不是物理回零；自动测试中的回零是单独的真实运动。

2026-11-17禁能后的[单次原生位置读回](ac-reconnected-two-face-tests-20261117.md#native-coordinate-read)给出B的RID80 p_m为−328.991943359375rad，超出当前MIT位置给定±12.5rad编码范围。因此主机局部原点或compact回绕不能直接替代设备内部P坐标；这次读取没有验证跨圈比较规则，也没有启用P或改变坐标。C80的禁能后单点不补齐A002动态序列，80/81不同通道的差值不作间隙／齿轮刚度解释。只读操作有短暂maintenance占用，最终已另行确认释放及ABC新鲜禁能。

若系统需要非1:1传动或位置缩放，必须同时推导位置、速度与力矩变换并保持功率一致；当前只支持正反方向映射。更换减速比时，要先确定协议位置、速度和力矩究竟对应电机轴还是输出轴。

### 3.2 弹簧、阻尼与前馈

主机弹簧使用的误差记为 `e_s`：未整形时 `e_s=e`，整形时按[第3.6节](#spring-shaping)由共同时间误差及其历史计算：

```text
CA = −K e_s
CB = −d CA
```

令各轴按自身采集时间滤波后的速度为 vfA、vfB：

```text
vc = (vfA + d vfB) / 2
Dh = 2Dc + B
ρ  = 2Dc / Dh               # Dh=0时令ρ=0；与弹簧整形比例r_s不同
vrefA = ρ vc
vrefB = d ρ vc
KpA = KpB = 0
KdA = KdB = Dh
```

正常未限幅时，记协议编码后电机实际收到的速度和阻尼为`vwire`、`Dwire`。忽略前馈力矩字段自身的量化时，电机侧力矩为：

```text
τA ≈ Dwire(vwireA − vlocalA) + CA + FA + QA
τB ≈ Dwire(vwireB − vlocalB) + CB + FB + QB
```

F 为模型摩擦补偿，Q 为已知速度目标编码误差修正。补偿完全抵消该误差、且Dh可精确编码时，上式化为`τA≈Dh(vrefA−vlocalA)+CA+FA`，B轴同理；这里不能再次加Q。`vlocal` 是电机本地速度反馈，不是主机又经通信送回的速度；其实际动态仍取决于固件及配置。普通运行没有独立测试扰动，测试接口的扰动力矩需另外计入前馈及限幅。

方向对齐后的连续弹簧满足 CA+d·CB=0，所以不主动固定共同位置。不同电机的实际执行延迟、力矩转换误差、量化和饱和可能使实际机械力矩不完全抵消。

### 3.3 为什么可以既硬又轻

基础示例取 Dh=1、ρ=0.995。忽略延迟、在稳态下：

| 运动 | 速度参考 | 阻尼行为 |
| --- | --- | --- |
| 两轴同向同速1 rad/s | 各自方向上的0.995 rad/s | 每轴约0.005 Nm阻尼 |
| 方向对齐后A为+1、B为−1 rad/s | 共同速度为0 | 每轴约1 Nm阻尼，抵抗相对运动 |

K=50时，1°相对误差对应每侧约0.873 Nm弹簧力矩。刚度保留在相对坐标上；原生 Kp=0不等于两轴之间没有刚度。

当前台架则为Dh=1.305、ρ≈0.996169。K200整形弹簧在恒定1°误差下的名义稳态力矩约3.491 Nm；瞬态取决于滤波状态，不能用这个稳态数值代替全过程力矩。

8 ms参考滤波、通信、惯量及剩余摩擦仍会造成加速阻力和释放后的滑行。当前方案没有使用速度导数前馈、位置预测或主动惯量抵消。

```mermaid
flowchart LR
  FB[两轴带采集时间的反馈] --> CT[已收位置历史共同时间插值]
  CT --> ERR[相对位置误差 e]
  ERR --> SH[可选弹簧整形 H；关闭时直通]
  SH --> SPR[主机弹簧 CA=-K·e_s / CB=-dCA]
  FB --> LP[各轴8 ms速度低通]
  LP --> CV[共同速度参考]
  FB --> FC[各轴摩擦补偿]
  SPR --> ENC[协议余量检查与编码修正]
  FC --> ENC
  CV --> ENC
  ENC --> MA[A轴 MIT Kp=0 / Kd=Dh]
  ENC --> MB[B轴 MIT Kp=0 / Kd=Dh]
  MA --> FB
  MB --> FB
```

### 3.4 用理想模型理解增益，再用实际链路验证

本节的储能、固有频率和阻尼比公式针对未整形弹簧（`spring_high_frequency_ratio=1`）。
可选频率整形使用 `K(s)=K·[r_s+(1-r_s)/(1+τ_s·s)]`，须将其作为额外动态状态纳入模型。
它保留静态名义 K，但高频趋于 r_sK，且引入相位滞后；不能套用下面的储能式宣称该扩展无源。
在连续近似下，单独整形弹簧的阻抗实部为 `−K(1-r_s)τ_s/[1+(ωτ_s)²]`，说明其稳定性仍依赖完整装置及工况。

先把B轴转换到同一方向，令其速度为`vB=d·dqB/dt`。正常运行取δ=0，忽略采样、滤波、延迟、量化、摩擦补偿和饱和后，当前控制律回到第2.1节的连续形式。弹簧储能为`E=K·e²/2`，控制器对两轴做功满足：

```text
τA·vA + (d·τB)·vB + dE/dt
    = −Dc·(vA−vB)² − B·(vA²+vB²)
```

右边的第一项只耗散相对运动，第二项同时阻碍共同运动。这说明为什么需要较大的Dc和较小的B，而不是给每轴添加很大的对地阻尼。这个式子不包含主动摩擦补偿，也不包含实际采样链路；它是解释设计意图的理想模型，不是对离散系统的无条件无源性证明。

若两轴换算到同一输出轴单位后的惯量均为J，忽略物理摩擦和其他机械负载，则相对误差与共同速度分别近似满足：

```text
J·d²e/dt² + (2Dc+B)·de/dt + 2K·e = τexternal,A − d·τexternal,B
J·dvc/dt + B·vc = (τexternal,A + d·τexternal,B)/2
```

相对运动的无阻尼固有频率为`sqrt(2K/J)/(2π)`，阻尼比为`(2Dc+B)/(2·sqrt(2KJ))`。增大K会提高响应频率，也会让固定通信延迟占据更大的相位比例；减小电机惯量并不意味着可以无条件增大K。在相同理想阻尼比下，所需Dh随`sqrt(KJ)`变化，但驱动的D上限、实际反馈带宽和采样延迟往往先限制可用增益。

共同运动方程仍包含J，因此本方案降低拖动反力，并没有消除真实转动惯量。两轴惯量不同、有减速器弹性或附加负载时，上述简化方程不再充分，应使用双轴模型验证。J也必须有可信的动态辨识依据；仅凭低速摩擦拟合残差很小，不能认定同时拟合出的惯量准确。

### 3.5 移植时先用数值例子核对符号和力矩分工

以下是**不连接电机的控制公式检查**。取K=50、Dc=0.4975、B=0.005，因此Dh=1、ρ=0.995；关闭弹簧整形和摩擦补偿，假设参考滤波已经达到稳态、本地速度等于给定速度，忽略量化、延迟和限幅。表中速度均为各轴自己的关节坐标，e已经按第3.1节完成方向映射；“总控制力矩”包含电机本地D产生的力矩。

| 输入状态 | d | e / rad | vA、vB / (rad/s) | vrefA、vrefB / (rad/s) | 弹簧CA、CB / Nm | 总控制力矩τA、τB / Nm |
| --- | ---: | ---: | --- | --- | --- | --- |
| 静止但A相对领先1° | +1 | +0.0174533 | 0、0 | 0、0 | −0.872665、+0.872665 | −0.872665、+0.872665 |
| 同向共同运动 | +1 | 0 | +1、+1 | +0.995、+0.995 | 0、0 | −0.005、−0.005 |
| 两轴反向运动 | +1 | 0 | +1、−1 | 0、0 | 0、0 | −1、+1 |
| 镜像映射下静止相差1° | −1 | +0.0174533 | 0、0 | 0、0 | −0.872665、−0.872665 | −0.872665、−0.872665 |
| 镜像映射下共同运动 | −1 | 0 | +1、−1 | +0.995、−0.995 | 0、0 | −0.005、+0.005 |

MIT的前馈字段在这组简化条件下只写CA或CB；表中速度案例的阻尼力矩由本地Kd产生，**不能再把总控制力矩写进前馈，否则会重复施加阻尼**。恢复摩擦补偿和编码修正后，才按第3.2节把F和Q加入前馈。

再做三个纯软件检查：两轴共同平移`qA+=a、qB+=d·a`时弹簧不变；改变δ时只有相对位置目标改变，编码器原点不变；增大相对误差到前馈编码余量不足时，两侧弹簧按同一比例缩小，在正常恢复且无应用预算的条件下仍保留原生D。生产代码的相应回归见[test_differential.cpp](../src/dm_motor_bilateral_control/test/test_differential.cpp)。这些例子用于排除符号、单位和重复阻尼错误，不是将所列状态或力矩直接施加到实物的操作指令。

<a id="spring-shaping"></a>
### 3.6 K200弹簧频率整形与离散实现

当前台架在共同时间位置误差之后、弹簧力矩及协议余量计算之前，加入单位直流增益的一阶整形：

```text
r_s = spring_high_frequency_ratio
τ_s = spring_transition_time
H(s) = r_s + (1−r_s)/(1+τ_s·s)
e_s = H(s)·e
CA = −K·e_s, CB = −d·CA
```

`r_s`是弹簧高频比例，与第3.2节的速度参考系数ρ无关。当前K=200、r_s=0.375、τ_s=0.04 s，因此静态名义系数为200，高频极限为75；连续原型在1、5、10 Hz处的幅值分别约194.83、137.67、101.60 Nm/rad。整形会引入相位滞后，不能沿用普通理想弹簧的储能式宣称整个系统无源，也不能把K200推广为全频段或任意接触环境的保证。

生产实现见[SpringResponse](../src/dm_motor_bilateral_control/include/dm_motor_bilateral_control/spring_response.hpp)。设第n次合法共同采集时间为t_n、低通状态为z_n，按实际时间间隔作Tustin更新：

```text
Δt = t_n − t_(n−1)
a = Δt / (2τ_s)
z_n = [(1−a)z_(n−1) + a(e_n+e_(n−1))] / (1+a)
e_s,n = r_s·e_n + (1−r_s)·z_n
```

首次观测令 `z=e_s=e`，不是从0缓慢建立初始弹簧力；相同共同时间保持上次输出，不重复推进状态。时间倒退、非有限值或共同时间间隔超过`feedback_age`会抛出异常，由节点撤出输出。首帧之后每步使用真实共同采集时间，不能用固定2 ms或控制回调时间替代。

节点先构造共同参考、施加虚拟角差，再计算共同时间误差及整形；所以测试角差δ也在整形输入之内。实现以成对修正内部位置参考的方式复用`differential_output()`，原始测量位置和时间戳不被改写，最终MIT位置字段仍是P0的可编码中性位置。原生D、共同速度滤波、摩擦与编码修正保持原路径。

本节生产实现中，`r_s=1`时完全关闭整形。两项参数都只在启动时设置：`0<r_s≤1`、`0<τ_s≤0.5 s`，默认1和0.04 s。启用仅支持`control_mode=differential_torque`且`coupling_mode=bilateral`；不能直接用于A单向带B模式。START、显式STOP、进入输出撤出、恢复比例为0，以及停止状态下接受设置变更时，都会清除整形状态；不继承上轮滤波记忆。

控制器的`state.message`会显示启用的比例和时间常数。标准面板没有这两项可编辑字段，可用以下只读命令确认当前节点实际参数：

```bash
ros2 param get /bilateral_control stiffness
ros2 param get /bilateral_control spring_high_frequency_ratio
ros2 param get /bilateral_control spring_transition_time
```

三轴采集入口还须传入 `--spring-high-frequency-ratio 0.375 --spring-transition-time 0.04`，入口将参数读回不匹配视为开始前失败。这两项不是运行中的调节旋钮；修改磁盘配置后须重启相应控制器，不能只在界面把K改成200。

<a id="parallel-maxwell-research"></a>
### 3.7 默认关闭的研究用并联 Maxwell 接口

共享 [SpringResponse](../src/dm_motor_bilateral_control/include/dm_motor_bilateral_control/spring_response.hpp) 的并联支路已进入仓库源码。T=.02 和新增 T=.04 候选分别通过 trial006、trial007 的有限自由脉冲，真实硬接触仍未验收。`spring_parallel_maxwell_stiffness` 默认 0，关闭时保持原计算顺序；`spring_parallel_maxwell_transition_time` 默认 .02 s。允许的组合仅为 `(K1,T)=(0,.02)、(60,.02)、(60,.04)`，两项参数均只读。启用支路必须满足 K500、原整形 r=.025/τ=.5、双向差模力矩模式及共同速度扩展关闭（ratio=1）。T=.04 还必须满足下一节的 nearest 配置，并关闭摩擦补偿、将补偿比例和 A/B 额外黏性均置零；不提供通用扫参接口。

```text
0.5 zdot = e − z
T xdot = e − x                 # 所选 T=.02 或 .04 s
CA = −500(0.025e + 0.975z) − 60(e − x)
CB = −d CA
```

z、x 按同一合法共同时间分别作 Tustin 更新，首次令 z=x=e；相同时间不推进状态。原生 D、完整 MIT 编码及整对缩放保持原路径。名义静态刚度仍为500，高频极限为72.5 Nm/rad；原慢态及释放余力仍存在，不能由局部阻尼改善宣称全频或真实机械端口被动。

启用域在启动及接受设置前检查；旧三参数 `update` 在支路启用时明确拒绝缺少 K 的调用。START、STOP、设置接受、恢复比例为0及异常 NEUTRAL 清除状态；新分支即使已经 inhibited 也会清空。两轴完整目标经核心编码检查后才记录 `coupling_scale`，只记名义分力，不反算 z/x。`state.message` 增加支路参数、状态、分力及 `nominal_pair_valid`；消息 ABI 不变，该标志不表示两轴已收到或同步应用命令。

早期整合的两项核心 CTest、三项私域节点检查和 8×4 文件等价结果保留在[原收据](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-SHARED-REPO-INTEGRATION-001.json)，对应当时 local D.005 的 7/8 接触结果。新增 T=.04 软件版本的独立构建和仓库构建各通过五项 CTest；旧 T=.02 三项与新 T=.04 九项节点检查均已覆盖，完整隔离协议通过。一次测试自身的 Enum 比较错误及仅补跑该项的结果均保留。见[新软件验证收据](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-MAXWELL-T004-SOFTWARE-VALIDATION-001.json)。这些检查不代替真实硬接触验收，也不扩大到 K1000 或未测模型条件。

当前 T=.04 部署为 PID1287927/start296370034，source `bilateral_b38c17e24969a0fc`；停止态替换的 37 项参数回读只有 Maxwell T .02→.04，broker/A/B/C 驱动和连续坐标未重置。见[替换结论](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-T004-REPLACEMENT-CONCLUSION-001.json)与[执行收据](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/deployment-v2/runs/replace001/result.json)。新进程[实际加载的 transport](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-T004-LOADED-TRANSPORT-001.json)仍为 H_ENV 中的 `fd2b05c6…` 版本。此后单独授权的 [trial007](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-TRIAL007-COMPLETED-CONCLUSION.json) 已完成四脉冲、五秒 ACTIVE 观察及完整审计，STOP 后三轴均禁能，C 无 ENABLE/MIT/目标、AC 断开。累计为 **107 次采集启动／98 次完成计划或记录／115 次使能尝试**；`USER-CLEARANCE-002` 的有限范围已完成，不承接 manual，当前未开启人工接触会话。

trial007 的 A/B 上报速度峰值约 0.110/0.159 rad/s、距固定原点最大位移 1.14/1.91 mrad、host native 力矩估计峰值 0.347/0.398 Nm，满足原 `.5/.05/.8` 观测门；这不是 .8 Nm 执行器硬限幅。末秒 A80/B81 读数 PP 为 0.192642/1.525879 mrad，与 T.02 相同；整个五秒 B81 为 6.134033 mrad，高于 T.02 的 3.082275 mrad。两种角度通道不跨轴相减，跳码不是机械振幅真值，也不能从单次记录推出因果改善。见[原指标对照及两张图](ab-handles-contact-release-fix-20261117.md#t004-trial007)。

<a id="nearest-feedforward-research"></a>
### 3.8 默认关闭的 nearest FF 研究选项

隔离 [production-source-v2](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/production-source-v2/METHOD.md) 引入 `nearest_feedforward` 布尔设置和同名只读 ROS 参数，默认 false。该版本已整合仓库并完成现场 T=.02 的有限自由脉冲；共享核心与独立诊断的 16×4 份输出逐字节一致。后续 [production-source-v3](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/production-source-v3/METHOD.md) 只增加上述固定 T=.04 启用域，未改变 nearest 算法，已整合源码、完成禁能部署及 trial007 有限自由脉冲。以下是研究接口说明，真实硬接触尚未验收。

启用域固定为 K500、Dc.65/Dl.2、原整形 r.025/τ.5、Maxwell60/T=.02 或 .04、max_torque0、双向差模力矩模式及 common ratio1；T=.04 另受上一节的零摩擦辅助约束。原完整耦合缩放后，只对最终 joint FF 加 `axis_direction × TMAX/4095`，再进入原 MIT floor 编码、总力矩估计与检查；其作用是给 native FF 加半个 bin。关闭时保留原算序。`raw_torque`、弹簧/扰动分量和原速度量化补偿字段仍保留名义含义，重建启用后的最终 target FF 须另加这项偏移；估计力矩则使用最终解码 tuple。它不修改 spring 状态或反算 z/x，也不意味着精确零力矩、零均值残差或机械被动性。

T=.02 诊断的 32 kHz 八例自由运动和八例候选接触通过各自原门，64 kHz 与负四分之一编码格的释放减半失败仍保留。T=.04 的固定 10 个接触和 8 个自由协议案例随后通过原门；这只支持该有限矩阵。见[新旧结果与敏感性边界](ab-handles-contact-release-fix-20261117.md#11-固定-t04-方案通过既定离线矩阵)。

<a id="signal"></a>
## 4. 滤波、摩擦与协议编码

### 4.1 根据采集时间更新速度参考滤波

8 ms速度参考滤波在每轴独立推进，使用反馈字段`receive_time`的时间差Δt。该字段是**主机单调采集/接收时间**，不是ROS墙钟，也不是电机内部采样时间；具体契约见[MotorFeedback.msg](../src/dm_motor_interfaces/msg/MotorFeedback.msg)。电机内部采样、报告滤波及帧到达主机之前的延迟，不会被这个时间戳自动扣除。

```text
α = 1 − exp(−Δt / 0.008)
vf = (1−α) vf_previous + α v_centered
```

首个样本建立时间基准，输出从0开始；相同采集时间不再次推进这个参考滤波；时间倒退或无效输入不能继续控制。不能把重复的状态消息当成新的物理样本，也不能按“本循环应该是2 ms”覆盖实际时间。

摩擦补偿内部的10 ms滤波使用另一时钟：控制循环的实际单调时间差`dt = time - last_tick`。在反馈仍满足质量门限时，即使本次循环沿用同一反馈值，摩擦滤波和力矩斜率限制仍按该dt推进；质量降级时清除其状态。移植时应保留这个区别，不能把这些滤波器都改成按消息次数或固定2 ms更新。

| 状态 | 时间基准 | 典型时间常数 |
| --- | --- | --- |
| 每轴共同速度参考滤波 | 该轴反馈`receive_time`增量 | 8 ms |
| 摩擦助力滤波与斜率限制 | 实际控制循环`dt` | 10 ms |
| 弹簧频率整形 | 两轴合法共同采集时间增量 | 当前台架40 ms；默认关闭 |

第3.6节的弹簧状态不随摩擦循环时钟推进，也不能用8 ms速度滤波代替。

项目 compact 速度码按12 bit、范围±VMAX解码。对以码区间下沿表示的速度，控制计算采用区间中点估计：`v_centered=clamp(v + axis_direction×VMAX/4095, −VMAX, +VMAX)`；原始反馈和保护判断保持原值。这里的 `axis_direction` 是驱动本轴的方向，不是两轴映射的 `d`。其他协议若已经使用最近舍入或不同码定义，不应照搬这个修正。

### 4.2 摩擦补偿与适用域

当前使用各轴自身速度及独立标定模型，不根据对端速度猜摩擦，也不把惯量、重力、传感器偏置当成摩擦加入。

| 项目 | 本机配置或实现 |
| --- | --- |
| 补偿比例 | 通用基础配置0.6；当前K200台架0.3 |
| 每轴补偿合计上限 | 11-04历史配置0.2 Nm；11-05显式B100台架配置0.4 Nm，原模型与extra助力共用 |
| 摩擦速度滤波时间常数 | 10 ms，与参考速度8 ms滤波不同 |
| 零速门限 / 平滑尺度 | 0.02 / 0.03 rad/s |
| 正常助力跟随斜率上限 | 5 Nm/s |
| 零速、换向及失鲜 | 可立即清除旧助力，不受上述斜率限制；静止不主动起步 |
| 超出标定速度域 | 解析模型按相应边界计算，并标记域外限制；查表模型在最低已测滑动速度以下不助力 |

具体状态机以 `system_parameters.hpp` 中的 `FrictionCompensator` 为准，不能用一个裸 `sign(v)` 替代。实验性的细位置摩擦补偿不属于本教程基准方案，也不需要开启125 Hz寄存器位置观察。

当前两轴使用库仑＋黏性模型，模型滑动摩擦为`f(v)=Fc·sign(v)+b·v`。令传给补偿器的本轴控制速度为 `vin`，上一周期助力为 `Fprev`。关闭补偿、`abs(vin)≤0.02` 或 `Fprev·vin<0` 时先立即复位；其他情况下按下面的顺序计算：

```text
vf ← vf + (1−exp(−dt/0.01))·(vin−vf)
若 abs(vf)≤0.02：输出0，保留vf继续积累
v = clamp(vf, velocity_min, velocity_max)
w = tanh(max(0, abs(v)−0.02)/0.03)
cap = min(0.5, friction_torque_limit, resolved_driver_torque_limit)
若 max_torque > 0：cap = min(cap, 0.5·max_torque)
Frequest = clamp(fraction·w·f(v), −cap, +cap)
F = clamp(Fprev + clamp(Frequest−Fprev, −5dt, +5dt), −cap, +cap)
```

以上是原标定模型、附加速度助力为零时的补偿路径；查表模型还在输入低于该方向最低已测滑动速度时复位。`resolved_driver_torque_limit`是驱动坐标映射与命令限制共同给出的前馈力矩限值，不是本周期的实测力矩。生产节点先合并驱动与用户补偿上限，补偿器再施加0.5 Nm硬上限；当前节点固定`max_torque=0`，上式的正预算分支仅供理解保留的历史/离线逻辑。它限制的是补偿分量，后续仍需检查完整MIT目标。11-04历史减阻验收无额外应用预算，`fraction=0.6`、`cap=0.2 Nm`；11-05显式B100台架配置将共享补偿cap设为0.4 Nm。两者沿用的原模型系数来自2026-10-30的40秒快速辨识：

| 轴 | 库仑摩擦Fc / Nm | 黏性系数b / (Nm·s/rad) | 实测速度域 / (rad/s) |
| --- | ---: | ---: | --- |
| A | 0.14169 | 拟合接近0 | −0.4108～+0.3915 |
| B | 0.10165 | 拟合接近0 | −0.3272～+0.3228 |

这些模型通过的是该次快速辨识的0.02 Nm残差门限，不是精密流程的0.003 Nm标准，也不是外部力矩传感器认证。黏性项拟合接近0不能证明全速黏性为0。域外钳制防止无约束外推，不能证明域外精度；后续较快拖动的系统表现与模型辨识覆盖是两种不同证据。

11-05源码增加默认0的`extra_viscous_a/b`及独立`extra_viscous_velocity_limit`。它是显式控制器助力增益，不写回registry，也不扩张上表的标定速度域。启用该增益时，在上述共享限幅与斜率限制之前改为：

```text
ve = clamp(vf, −extra_viscous_velocity_limit, +extra_viscous_velocity_limit)
we = tanh(max(0, abs(ve)−0.02)/0.03)
Frequest = clamp(fraction·w·f(v) + extra_viscous_axis·ve·we, −cap, +cap)
```

附加项不再乘`fraction`，但仍由整个摩擦补偿开关控制；`fraction=0`、零速、换向及失鲜会清除整个助力状态。两项使用同一个10 ms速度滤波、合计力矩上限和5 Nm/s斜率限制。默认extra为0时保持原算法；不能通过扩大原registry的速度域来模仿这一项。

本机B100显式配置为A系数0、B系数0.02584737521699079 Nm·s/rad、独立速度上界13.2 rad/s、共享cap 0.4 Nm；原模型比例历史上为0.6，当前K200配置为0.3。B100表示使用本次独立辨识B黏性估计值的100%，不是总摩擦完全抵消。A/C同轴记录不能唯一分配A和C的个体黏性，故该配置没有据此给A增加速度助力；这些数值不能直接移植到另一台电机。历史选择依据见[三电机记录](experiment-history.md#three-motor-bilateral-baseline-2026-11-05)，当前释放结果见[K200报告](shaped-stiffness-200-20261110.md)，完整接口见[包说明](../src/dm_motor_bilateral_control/README.md#从共享标定启用摩擦补偿)。11-04历史减阻验收的extra为0；第5节伪代码则按实际配置传入附加助力参数。

`velocity_min/max`只是注册表保存的外边界，不代表边界之间的每一段速度都有独立验证数据。当前解析补偿器不会自动识别这个范围内未采到的低速区间；应另外检查正、反方向的训练与验证覆盖，尤其是零速附近。查表模型的最低滑动速度门禁也不能推广为所有模型共有的行为。迁移时将这项检查和轻推、换向验收一起保留，不能只比较两个端点。

新机器先关闭补偿完成基础耦合检查，再用本机实际保存的模型启用。标定文件按完整 namespace 和 hardware/simulation 分类；当前加载器还核对 motor ID、模式、方向、偏置及协议量程。这个核对不包含电机物理序列号，不能代替现场确认“文件确实属于这台电机”。

过补会供能。摩擦随温度、姿态或负载降低时，即使补偿比例小于1，也可能改变释放后的滑行和稳定性。较低的平均拖动力不能代替轻推释放、反转及静止漂移检查。

### 4.3 原生 MIT、力矩单位与协议边界

MIT形式为：

```text
Tref = Kp(pdes−p) + Kd(vdes−v) + tff
```

移植前必须核对本机协议量程、位宽、正负号和力矩单位。若命令是电流，需使用正确的力矩常数及传动映射；如果固件已有转换，不要重复乘减速比。不能只因为帧长度相同就假设为相同电机协议。

当前MIT协议和本机驱动支持Kp≤500、Kd≤5；旧Kd≤1描述不再适用。差模要求`2Dc+B≤min(5, A.kd_limit, B.kd_limit)`，当前请求1.305合法。其他电机仍须以双方新鲜能力为准。差模的主机K不是原生Kp，不能把原生Kp≤500当作主机弹簧稳定上限。

Kp=0时位置字段仍必须合法。本实现选择协议和关节边界交集内的中性位置，而不把很大的相对参考角写入一个已经不参与控制的位置字段。

无额外应用预算时，速度目标编码会产生已知误差，使用：

```text
Dwire = decode(encode(Kd))
Q = Dwire × (vref − decode(encode(vref)))
```

修正按各轴坐标变换后计算，并纳入力矩字段余量。MIT力矩码本身不一定有精确零点；不能伪造一个“零码完全无力矩”的假设。

### 4.4 三种限制必须分清

| 限制 | 行为 | 对阻尼的影响 |
| --- | --- | --- |
| 协议前馈余量不足 | 两轴用同一比例缩小弹簧，保留反向关系 | 正常恢复比例、`max_torque=0`时保留原生D |
| 核心保留的正应用预算分支 | 离线/历史调用可共同缩小弹簧与原生增益；当前ROS节点固定`max_torque=0`并拒绝运行时改为正值 | 不能当作当前部署的可选操作 |
| 反馈降级或STOP | 撤销助力/控制，必要时双轴失能 | 不能依赖这时仍保留D或机械抱闸 |

前馈余量还要扣除摩擦、量化修正、独立测试扰动和编码余量。`max_torque=0`仅表示不启用额外应用预算，设备物理极限、协议范围和驱动保护仍有效。限制前馈字段不能证明原生D与前馈叠加后的实际电机力矩具有同样的硬上限。

<a id="loop"></a>
## 5. 正常控制循环的伪代码

以下只展示 **ACTIVE、质量正常、恢复比例为1、无独立扰动、`max_torque=0`** 的算法骨架。真实实现还需要下一节的生命周期、降级、超时和STOP路径。不能把这段循环单独用于实物。

```python
# q、v已处于各轴关节坐标；d为两轴方向关系。
# 8 ms参考滤波只随本轴新的主机采集时间推进。
# 摩擦补偿使用控制循环dt，弹簧整形使用共同采集时间；三种时钟不混用。
validate_samples_and_active_contract()
control_dt = monotonic_now - previous_control_tick
vf_a = update_filter(center_velocity(sample_a), sample_a.receive_time)
vf_b = update_filter(center_velocity(sample_b), sample_b.receive_time)

spring = common_time_positions(history_a, history_b, monotonic_now,
                               max_age=feedback_age,
                               max_bracket_gap=min(feedback_age, 4 / rate))
require_or_withdraw_output(spring is not None)  # 失败即撤输出、复位并退出本循环，不回退latest
q_a, q_b = spring.position  # 仅位置对齐，不替换上面的速度输入
e = (q_a - origin_a) - d * (q_b - origin_b) + angle_offset
e_s = (spring_response.update(e, spring.time, maximum_gap=feedback_age)
       if spring_ratio < 1 else e)  # 持久状态；异常走同一输出撤出路径
c_a = -K * e_s
c_b = -d * c_a

dh = 2 * Dc + B
velocity_ratio = 0 if dh == 0 else 2 * Dc / dh
vc = (vf_a + d * vf_b) / 2
vref = [velocity_ratio * vc, d * velocity_ratio * vc]

for i in [A, B]:
    friction[i] = friction_state_machine(
        model[i], center_velocity(sample[i]), control_dt,
        enabled=friction_enabled, fraction=friction_fraction,
        cap=friction_cap[i], extra_viscous=extra_viscous[i],
        extra_viscous_velocity_limit=extra_viscous_velocity_limit)
    target[i] = MIT(p=encodable_neutral_position(i), v=vref[i],
                    kp=0, kd=dh, ff=friction[i])
    decoded_v = encode_decode_velocity_in_joint_coordinates(target[i], i)
    decoded_kd = encode_decode_damping(target[i].kd, i)
    correction[i] = decoded_kd * (vref[i] - decoded_v)
    base_ff[i] = friction[i] + correction[i]
    headroom[i] = allowed_ff[i] - abs(base_ff[i]) - torque_code_reserve[i]
    require_or_withdraw_output(headroom[i] >= 0)

scale = min(1, ratio_or_one(headroom[A], abs(c_a)),
               ratio_or_one(headroom[B], abs(c_b)))
target[A].ff = base_ff[A] + scale * c_a
target[B].ff = base_ff[B] + scale * c_b

for i in [A, B]:
    validate_encode_decode(target[i], capabilities[i])
    send_with_source_sequence_and_expiry(target[i])
record_feedback_targets_scaling_and_quality()
```

`spring_response`应在节点初始化时按只读参数构造，不能每次循环重建；`spring_ratio`对应第3.6节的`r_s`。`friction_cap[i]`按第4.2节合并各上限，关闭补偿时清除其状态并返回0。`ratio_or_one(h, 0)`返回1。当前ROS节点不启用正应用预算；恢复及核心保留的预算分支不要自行拼接到该简化代码，应对照生产核心 `differential_output()`：补偿、扰动、原生增益、量化修正和弹簧缩放有明确的计算次序。

<a id="lifecycle"></a>
## 6. 生命周期、反馈失鲜与停机

启动网页、加载配置、重连和收到新反馈均不能自动使能。标准生命周期为：

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> ACQUIRING: 显式START并通过前置检查
  ACQUIRING --> ENABLING: 能力与实际带宽核验完成
  ENABLING --> ACTIVE: 两轴使能确认及随后新鲜配对
  ACQUIRING --> FAULT: 前置/准备失败，撤出输出
  ENABLING --> FAULT: 使能流程失败，撤出输出
  ACTIVE --> ACTIVE: 可恢复异常，撤出输出并等待新鲜数据
  ACTIVE --> FAULT: 显式NEUTRAL结束本轮并释放会话
  ACQUIRING --> STOPPING: 显式STOP
  ENABLING --> STOPPING: 显式STOP
  ACTIVE --> STOPPING: 显式STOP或计划正常结束
  FAULT --> STOPPING: 显式STOP
  STOPPING --> IDLE: 新鲜双轴失能确认
  FAULT --> ACQUIRING: 故障条件解除后新的显式START
```

`FAULT`或`output_inhibited=true`不等于已失能。当前节点异常进入`begin_neutral()`：发送中性输出、清除补偿/整形状态，保留已有使能；ACTIVE中的可恢复异常保留阶段并等待条件恢复，满足新鲜配对和恢复规则后才能重新输出，不能自行使能已经失能的轴。开始/使能阶段的异常或显式NEUTRAL结束本轮则进入FAULT并释放操作会话。显式STOP、计划正常结束及节点显式关闭走`begin_stop()`；驱动超温失能另行执行。

新的START不自动清除驱动故障、修改零点或恢复旧扰动。设备没有重新就绪且失能时，即使收到START也应拒绝。

### 6.1 开始前检查

- 两轴真实/模拟身份一致；差模真机需要只读启动参数 `allow_differential_hardware=true`。
- 两轴处于MIT模式，失能、静止、反馈新鲜、绝对位置连续性有效，无设备或主机故障。
- 方向、偏置、量程及能力已读取；控制器频率不超过驱动能力；当前只运行一个运动应用。
- 驱动初始化时准备实际速度带宽；每次START再次独立读回两轴V_BW，并取得读回后的新鲜失能反馈。
- 补偿开启时，两轴模型均已加载并匹配；没有未结束的维护操作。
- 建立新的操作会话、原点和滤波状态，不复用上次的偏置、脉冲或补偿记忆。

Dashboard会话不是排他的运动锁。其他程序向同一驱动发目标可能覆盖本控制器；来源检测也无法保证发现短于状态发布间隔的瞬时覆盖。

### 6.2 当前配置的时间边界

| 参数 | 本机参考值 | 含义 |
| --- | ---: | --- |
| controller / driver control rate | 500 Hz / 500 Hz | 名义控制周期2 ms |
| `feedback_age` | 0.020 s | 配对超过此年龄进入降级 |
| `pair_skew` | 0.005 s | 合格配对的最大主机采集/接收时差 |
| `feedback_stop` | 0.080 s | 持续失鲜抛错并撤出输出；不是自动失能期限 |
| `recovery_time` | 0.100 s | 三组新鲜配对后渐进恢复 |
| `target_validity` | 0.050 s | 控制目标有效期 |
| 控制回调停顿门限 | 0.050 s | `min(target_validity, feedback_stop)`，实际回调间隔超过此值后撤出输出 |
| `operator_timeout` | 1.0 s | 操作会话心跳时限 |
| driver watchdog / feedback timeout | 0.2 / 0.1 s | 驱动层时限，另有0.25 s命令超时 |

500 Hz是名义控制调度频率，不是电机内部MIT环频率，也不是已证明的硬实时期限。`BilateralState`当前每20 ms发布一次，即50 Hz；不能用它替代逐帧`MotorFeedback`重建500 Hz控制输入。移植时分别统计采集间隔、控制周期、发送间隔和两轴错相，保留极值与失鲜事件，不能仅凭平均频率达到500 Hz认定时序等价。

控制回调停顿检查与反馈失鲜检查独立：在启动或持续控制阶段，若本次与上次控制回调相隔超过50 ms，节点在这次回调中报告`Bilateral control timer stalled`并撤出输出，即使收到的反馈仍新鲜。这个检查依赖控制回调恢复执行，不能保证主机完全卡住时在50 ms内完成撤出，更不能当作失能确认；目标过期、设备看门狗和独立监督具有各自语义，需另行核验。

<a id="common-time-spring"></a>
反馈配对使用主机单调采集时间`receive_time`和序号。上述20/80 ms门限据此判断主机可见反馈的新鲜度，不是设备内部采样到执行的总延迟上界。11-04差模版本直接使用两轴latest位置；11-05节点通过`FeedbackPairs::common_time_positions()`另取弹簧位置：优先以两轴最新时间戳的较小值为共同时间，已有精确样本就使用该样本，否则只在已收到的前后两个连续关节位置间线性插值。若此处没有合法插值区间，则按时间倒序搜索两轴已经收到的样本端点，选择最近的共同合法时间；全部候选都失败才返回无效。

共同时间及所有插值端点必须在`feedback_age`内；当前源码还要求每轴插值跨度不大于`min(feedback_age, 4/rate)`，本机500 Hz对应8 ms。某个较新的跨度超界时也不能跨越它插值；较早的共同时间只有在同样的跨度、端点年龄限制内才可使用。没有合法交集时拒绝启动；活动耦合中同步结果无效则撤出输出，不以latest代替。该路径不外推、不消费健康配对，也不使用仿真真值或将原始native位置跨±12.5折返直接插值；输入是驱动已解绕并完成方向/零偏转换的关节位置。核心中可选同步输入省略后的旧分支用于离线对照和中性验证，不是实际节点的降级策略。

初版同步实现使用5 ms边界，真机9 rad/s轮在约5.01177 ms插值跨度处STOP。历史批次最大约6.652 ms，推动了8 ms版本的调整；当时的20 ms端点年龄与epoch/时间无效检查仍保留。其后V13高速释放又因8.121353 ms接收跨度停止，推动了上述较早共同时间搜索修复；并未继续放宽8/20 ms边界。修复后的V14 B80通过0.6、3、13.2 rad/s双向短轮及13.2 rad/s释放，V15 B100通过13.2 rad/s短轮及释放重试。随后V16完成301.24 s连续变速真机验收；这些STOP是历史版本的处理方式；当前异常撤出语义见本节。失败、重试及各版本作用域见[三电机历史记录](experiment-history.md#three-motor-bilateral-baseline-2026-11-05)。

**只对齐弹簧的位置输入。** 各轴最新速度、按自身采集时间推进的8 ms速度参考滤波、电机本地D、摩擦与编码修正保持原路径。主机接收时间也不等于电机内部采样时间，因此这不是硬件同步采样或同步执行保证。Dashboard的`position_error`与`virtual_position_error`仍来自健康历史pair；它们不一定等于本周期共同时间弹簧误差，不能直接乘K推断实际力矩。应同时保存实际目标、CAN与逐帧反馈。

普通持续耦合中，超过20 ms配对年龄时，当前生产路径将恢复比例置0、撤销控制前馈及原生增益并清除滤波/补偿状态；超过80 ms或控制检查抛错时进入`begin_neutral()`。两者都不等于立即失能，也不保证保留D。自动角差活动遇质量或会话降级时会撤出输出并取消角差，不保留旧角差等待恢复；正常保持结束才执行STOP。独立扰动脉冲遇降级会取消，恢复后不会自动重发。驱动故障或超温可能独立导致失能，应核对实际状态。在其他平台上修改任何时限都要重新核对撤出与停止链。

采集节点与控制器当前依赖同一主机单调时钟。跨计算机部署不能直接比较两台机器各自的monotonic时间；需要另外设计时钟对应、误差界和网络延迟验证。

### 6.3 停止完成的判定

STOP服务返回接受请求，不等于电机已经失能。应同时确认：

1. 两轴都有采集时间严格晚于本轮STOP开始的新鲜状态，报告失能，控制会话及待处理请求已释放。生产停止判据见[stop_confirmation.hpp](../src/dm_motor_bilateral_control/include/dm_motor_bilateral_control/stop_confirmation.hpp)。独立记录还要核验驱动活动目标已撤销；该helper本身不检查`target_active`。
2. 控制器发布新的停止确认，旧会话不能通过迟到回包重新激活。
3. 不再继续发送普通运动目标；停止未确认时明确报告，不用旧缓存冒充成功。

`BilateralState.stop_confirmed`是状态布尔值，不携带本轮STOP的唯一标识。读取到一次`true`不能单独证明刚发出的停止请求已经完成；记录器必须保留本轮停止时刻及之后的状态、反馈和目标变化，再与控制器确认一起判断。

当前节点进入STOPPING时立即向两轴发送STOP，随后每200 ms重发并释放控制会话。只有双轴确认成立、且距本轮停止开始超过600 ms，才转入IDLE；超过3秒仍未确认则显示`STOP UNCONFIRMED`并继续重试。3秒是报告异常的时间，不是停止重试或判定成功的期限。相关实现见`bilateral_control_node.cpp`中的`begin_stop()`和`stop_tick()`；迁移时保留“请求、重试、新鲜确认”三步，具体时限再按目标驱动验证。

反馈计数用于检查本进程内的连续性；驱动重启后计数可以归零，不能要求新进程的计数大于旧进程STOP前的值。需要同时记录发布者/进程代际和主机采集时间，不能用计数归零否定新的有效失能反馈。

失能反馈不是轴已机械静止的证明；低阻力下仍可能滑行。当前方案也不提供机械抱闸。

<a id="software"></a>
## 7. 软件组成与移植接口

| 层 | 当前源文件 | 移植责任 |
| --- | --- | --- |
| 控制核心 | [bilateral.cpp](../src/dm_motor_bilateral_control/src/bilateral.cpp)、[bilateral.hpp](../src/dm_motor_bilateral_control/include/dm_motor_bilateral_control/bilateral.hpp) | 模式映射、共同速度、差模弹簧、编码及离线保留的预算分支 |
| 弹簧整形 | [spring_response.hpp](../src/dm_motor_bilateral_control/include/dm_motor_bilateral_control/spring_response.hpp) | 单位DC增益、Tustin状态、共同采集时间、异常及复位 |
| 控制生命周期 | [bilateral_control_node.cpp](../src/dm_motor_bilateral_control/src/bilateral_control_node.cpp) | START/STOP、身份、反馈质量、模型及实际带宽核验 |
| 摩擦模型 | [system_parameters.hpp](../src/dm_motor_control/include/dm_motor_control/system_parameters.hpp) | 读取匹配模型、补偿状态机、速度域 |
| 电机驱动 | [motor_node.cpp](../src/dm_motor_control/src/motor_node.cpp)、[runtime.cpp](../src/dm_motor_control/src/runtime.cpp) | 坐标、模式、看门狗、目标时效和失能 |
| 编解码 | [core.hpp](../src/dm_motor_control/include/dm_motor_control/core.hpp)、[protocol.cpp](../src/dm_motor_control/src/protocol.cpp) | 电机协议量程、量化、能力限制 |
| CAN服务 | [can_bus](../src/can_bus/README.md) | 唯一适配器所有者、实际收发、状态和观察记录 |
| 仿真 | [VirtualMotor / JointPhysics](../src/dm_motor_control/src/simulation/README.md) | 机械积分、执行动态、报告滤波、外部手柄输入 |
| 操作及测试 | [dashboard.py](../src/dm_motor_bilateral_control/dm_motor_bilateral_control/dashboard.py)、[auto_test.py](../src/dm_motor_bilateral_control/dm_motor_bilateral_control/auto_test.py) | 显式会话、报告、独立观察及STOP确认 |

不使用ROS时，至少需要等价的五类接口：带原始时间和序号的反馈、明确的电机能力/坐标描述、有有效期的目标发送、可独立执行的双轴停止、设备状态与故障读取。把通信适配与控制公式分开，控制核心不应读取仿真真值或网页状态。

当前ROS接口包括 `/motor_1/feedback`、`/motor_2/feedback`、各轴`state`和目标/请求接口，以及 `/bilateral_control/state`。具体字段以[消息定义](../src/dm_motor_interfaces/msg)为准。程序操作使用带会话与时间戳的[operator_control](../src/dm_motor_interfaces/srv/BilateralControl.srv)；一次裸`start`服务调用不包含完整的操作者心跳和独立监督逻辑。

目标、反馈和状态的源码/接口版本需要一起部署。只替换控制器可执行文件、继续运行旧Dashboard或旧消息库，可能造成参数查询失效或消息不兼容。

<a id="simulation"></a>
## 8. 在另一台计算机上构建和仿真

### 8.1 构建完整工作区

先把与本文对应的完整源码、配置及新增文件带到目标机器。本文核对时，当前实现包含尚未提交的修改和未跟踪文件，最新提交本身不包含全部方案；只克隆该提交，或只复制`git diff`，都会遗漏实现。交付时应形成包含新增文件的明确版本或源码归档，并保留文件清单；不要把本机`build/`、`install/`直接当作另一台机器的构建结果。

参考环境为Ubuntu 22.04、ROS 2 Humble。先安装对应ROS开发环境、colcon和rosdep；新机器若尚未初始化rosdep，先执行一次`sudo rosdep init`。使用未加载旧工作区overlay的新终端，在仓库根目录执行以下命令；只重新source一次ROS环境不会清除终端中继承的旧overlay。构建前应退出该工作区的旧控制进程：

```bash
source /opt/ros/humble/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
dm_build_base="$PWD/build"
dm_install_prefix="$PWD/install"
colcon build --build-base "$dm_build_base" --install-base "$dm_install_prefix" \
  --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
source "$dm_install_prefix/setup.bash"
```

上面的两个目录是本次从当前源码构建时明确选择的输出位置；也可以改为独立的build/install目录，后续构建、测试与启动沿用同一组路径。目录中原来已有文件不代表它们属于当前源码。新终端须恢复本次构建的实际`dm_install_prefix`，不能不经核对便加载另一套旧overlay。

`--symlink-install`不会自动重编C++。核心依赖包括common、can_bus、dm_motor_interfaces、dm_motor_control、dm_motor_bilateral_control、dm_motor_bringup；标定另需dm_motor_calibration。移植时建议整体构建，避免使用另一工作区残留的消息或Python模块。

构建结束后，先确认当前终端找到的是这份工作区中的程序。下面只查看安装前缀、实际文件路径和文件哈希，不启动电机：

```bash
bilateral_install_prefix=$(ros2 pkg prefix dm_motor_bilateral_control)
printf '%s\n' "$bilateral_install_prefix"
readlink -f "$bilateral_install_prefix/lib/dm_motor_bilateral_control/bilateral_control_node"
sha256sum "$bilateral_install_prefix/lib/dm_motor_bilateral_control/bilateral_control_node"
```

对驱动及仿真器也保留对应的实际程序路径。路径和哈希说明所选文件的身份，不能单独证明已启动的进程使用了它；启动后还要核对进程、模式和参数读回。批量读取ROS参数时，逐项检查返回数量、类型和值；缺项或空列表应视为核验失败，不能将请求名称与空结果直接配对后当成通过。仅看到源文件已修改、构建命令退出成功或网页标题正确，都不足以确认运行版本。

### 8.2 不连接硬件的离线检查

先运行控制核心、差模、带宽核验和停止确认的纯软件回归，检查新机器上构建出的实现：

```bash
colcon test --packages-select dm_motor_bilateral_control \
  --ctest-args -R '^(test_bilateral|test_differential|test_spring_response|test_velocity_bandwidth|test_stop_confirmation)$' \
  --output-on-failure
colcon test-result --verbose
```

这五项不启动真实总线或使能电机。确认测试数量非零，并检查每一项结果；`colcon test`命令本身结束不等于全部断言通过。它们覆盖公式、方向、限幅、弹簧整形及状态判据，下面的物理基准再检查闭环运动。

项目内基准直接调用生产控制核心、物理模型、摩擦补偿和编解码器，不启动ROS或打开硬件传输：

```bash
python3 src/dm_motor_bilateral_control/test/offline_benchmark/run_benchmark.py \
  --binary build/dm_motor_bilateral_control/offline_bilateral_benchmark \
  --output "$(mktemp -d /tmp/bilateral-porting-short.XXXXXX)"
```

默认10场短回归；加`--full`执行固定88场矩阵。每次使用新的输出目录。矩阵覆盖正反拖动、轻推释放、方向、通信延迟、发送错相、K50/80/100及惯量/摩擦变化，但不是所有参数组合。详见[离线基准说明](../src/dm_motor_bilateral_control/test/offline_benchmark/README.md)。

上述离线基准用于未整形基础算法，单独把K改成200不会复现当前生产整形。K200模型验证使用[三轴物理工具](../tools/physical_rig/README.md)及`three_motor_fixture`，必须同时传入`position_feedback_mode=synchronized`、`spring_high_frequency_ratio=0.375`和`spring_transition_time=0.04`，并核对Dc、带宽、摩擦与时序。当前配置的生产路径对照和适用边界见[K200报告](shaped-stiffness-200-20261110.md)。

另有独立的 `angle` 场景，复用生产 `AngleOffset` 五次曲线及同一控制路径，无外部手柄力矩。默认流程为5秒静置、2秒角差过渡、5秒保持，再经过模拟驱动和传输队列执行双轴STOP，随后观察1秒失能状态；默认总时长约13.002秒。它不在上述固定10/88场列表中，创建输入与直接执行的命令见[离线基准的角差示例](../src/dm_motor_bilateral_control/test/offline_benchmark/README.md)。新机器可用该场景先检查±5°，再按预先确定的门限扩展到±30°。

角差轨迹中的 `virtual_error` 是观测相对位置加已施加角差，不要求两轴各移动一半。评分时用 `simulated_stop_requested` 划分控制与停止阶段；STOP后的观测列保留最后普通反馈，不能当作新鲜采样。`.stop.json` 记录模拟FD的发送、设备接收及失能结果，仅证明这次离线模拟的停止过程。

上述CLI退出0仅表示各场程序成功且轨迹有效。要执行仓库定义的拖动力、释放停稳、饱和、半步长一致性及新增±5°角差断言，再运行以下离线测试；它通过CMake提供正确的基准二进制路径：

```bash
colcon test --packages-select dm_motor_bilateral_control \
  --ctest-args -R '^test_offline_benchmark$' --output-on-failure
colcon test-result --verbose
```

确认该测试确实执行并通过，而非因找不到 `DM_OFFLINE_BENCHMARK` 被跳过。断言针对仓库参考模型；更换模型时，需要为新模型预先定义自己的验收值，不能直接把参考模型数值当成新电机的实测值。

新机器的模型参数应单独保存，再通过`--profile`选择。物理积分需要对步长减半检查；不能通过增大模型摩擦来压住振动，再宣称控制器稳定。

### 8.3 运行完整ROS物理仿真

仓库的优化仿真配置已经显式选择差模模式，使用虚拟总线、空硬件端口和`require_virtual_bus=true`。示例使用隔离ROS域和独立HTTP端口；端口与域需与本机已有实例区分：

```bash
ROS_DOMAIN_ID=143 ROS_LOCALHOST_ONLY=1 \
ros2 launch dm_motor_bringup bilateral_control.launch.py \
  simulation:=true \
  config_file:="$PWD/config/bilateral_optimized_simulation_20261104.yaml" \
  can_dashboard_ports:='{main: 8180}' \
  motor_dashboard_ports:='{motor_1: 8181, motor_2: 8182}' \
  dashboard_port:=8184
```

双边页面为`http://127.0.0.1:8184/`。仿真命名空间是`/bilateral_optimized_simulation`，操作该实例的其他终端必须使用相同ROS域及发现设置。ROS域隔离不隔离HTTP端口。

开始前检查页面的模式为“差模力矩”（`differential_torque`）；进入ACTIVE后原生增益为P0/D1，补偿模型来自simulation树。分别对A/B施加短时外力、往返拖动，撤去外力后保持观察，再显式停止。仿真真值只用于环境施力和评分，不能进入生产控制器。

同域中的自动角差例子：

```bash
ROS_DOMAIN_ID=143 ROS_LOCALHOST_ONLY=1 \
ros2 run dm_motor_bilateral_control auto_test --simulation \
  --controller /bilateral_optimized_simulation/bilateral_control \
  --motor-a /bilateral_optimized_simulation/motor_1 \
  --motor-b /bilateral_optimized_simulation/motor_2 \
  --angle-offset-deg 5 --transition-time 2 --observe-seconds 5
```

该工具也会实际移动模拟关节回零。上述优化配置是本机辨识得到的候选模型，不是所有电机的出厂模型。完整bringup默认真机，遗漏`simulation:=true`不会自动进入仿真。

### 8.4 为其他电机建立模型时，分开三条动态通道

高刚度控制对反馈时序敏感。仿真至少应区分：驱动命令到实际力矩的执行通道、电机原生D使用的本地速度通道，以及通过CAN返回主机的报告通道。不能把Dashboard上速度曲线的滞后全部串入本地D；也不能拿已经滤波的报告力矩直接代替实际电磁力矩驱动物理模型。

当前候选配置明确使用以下参数，两轴相同；它们是本次记录支持的模型选择，不是设备固件的唯一辨识：

| 通道 | 配置字段 | 当前候选值 | 在模型中的用途 |
| --- | --- | ---: | --- |
| 力矩执行 | `torque_time_constant` | 0.002 s | 从需求到实际电磁力矩的响应 |
| 本地速度 | `velocity_time_constant` | 0 s | 原生D使用的内部速度估计附加滤波 |
| 报告速度来源 | `feedback_velocity_source` | `physical` | 选择物理速度作为报告滤波输入 |
| 报告速度滤波 / 延迟 | `feedback_velocity_time_constant` / `feedback_velocity_delay` | 0.0045 / 0.0015 s | 主机收到的速度通道动态 |
| 报告力矩滤波 / 延迟 | `feedback_torque_time_constant` / `feedback_torque_delay` | 0.012 / 0.002 s | 主机收到的力矩通道动态 |

本地附加滤波取0不证明真实固件无延迟；真实系统仍有执行、采样及通信动态。主机控制器的8 ms参考低通是另外一层，应继续保留。通信队列和发送错相也要单独建模，不能把这些时间常数相加成一个“总延迟”后就认为闭环等价。

生产[反馈模型](../src/dm_motor_control/include/dm_motor_control/simulation/feedback.hpp)在每个物理子步之后更新一次滤波器；读取反馈不会再次推进滤波。纯延迟通过带时间戳的历史样本插值，支持非整数步长的延迟；这是查询过去状态，不是控制器预测未来状态。反馈采集时间也不会被回写为滤波前的时间。迁移积分器时，应保留这个更新顺序，并用相同事件时间表做减半步长复核。

本机模型的J、库仑摩擦和静摩擦先验、饱和平台及独立验证误差见[模型校核记录](../src/dm_motor_bilateral_control/docs/2026-11-04-manual-identification.md)。换电机后应重新记录单轴与跟随轴数据，用实际发送目标及其时间回放，在独立动作上同时检查位置、报告速度和报告力矩。双手同时拖动时外力未知，不能按零外力拟合；只靠增大摩擦压住仿真振动，也不能说明模型正确。当前模型尚未复现的低速纹波见第14.2节，移植后的仿真通过仍需真机闭环验收。

<a id="hardware-config"></a>
## 9. 创建真机部署配置

### 9.1 运行配置与标定文件分开

运行配置是本项目的`version: 2`结构，通过`config_file`选择；不是ROS原生`--params-file`，也不是launch中的旧`config`拓扑覆盖参数。

先复制完整文件再编辑，不能拿下面的局部片段替换整个文件：

```bash
mkdir -p deployment/my_bilateral
cp -n config/dm_motors.yaml deployment/my_bilateral/runtime.yaml
```

`cp -n`保留已有部署文件。顶层标定路径改为同目录文件：

```yaml
version: 2
system_parameters_file: system_parameters.yaml
```

若已有这对电机的匹配标定，把其共享文件部署到`deployment/my_bilateral/system_parameters.yaml`。正式部署优先使用自动合格的模型；加载器也支持有显式人工拖动接受记录的候选，但保留其`qualified:false`，不能据此宣称精度合格。没有标定时，创建下面的空注册表，并在调试阶段显式关闭补偿：

```yaml
version: 1
motors:
  /motor_1:
    description: 本机A轴
    hardware:
      calibrations: {}
  /motor_2:
    description: 本机B轴
    hardware:
      calibrations: {}
```

标定文件的schema版本与运行配置不同。不要复制仓库中旧电机的数值后只改身份字段。如果添加namespace，例如`/robot1`，注册表键应对应`/robot1/motor_1`和`/robot1/motor_2`。

完整运行配置还包含`packages.dm_motor_calibration.quick_profiles`。它是**本机标定实验的激励方案引用**，含原报告绝对路径、文件哈希和机器身份；不是双边控制器消费的摩擦模型。换计算机时，应从部署副本中删除该块，或设为`quick_profiles: {}`，待本机完成合格实验后再登记本机引用。不要把旧报告路径或机器哈希改写成新机器的值来绕过检查。缺失或不匹配的引用会回退为未验证的标定候选，不会阻止已配置好的双边模型加载。

这三个位置的职责如下：

| 配置位置 | 内容 | 迁移方式 |
| --- | --- | --- |
| `runtime.yaml`的控制器/驱动/profile | 控制律、增益、拓扑、启动与保护参数 | 结合本机能力编辑并核对最终展开值 |
| `system_parameters_file`指向的注册表 | 按电机身份保存的实际摩擦模型 | 同一实物换计算机可携带匹配模型；换实物须重新标定 |
| `quick_profiles` | 本机合格实验的激励配方及来源凭据 | 新机器重新建立，不是通用电机参数 |

### 9.2 显式选择当前控制方式

在完整runtime.yaml的以下位置修改。此片段是未整形基础调试示例，不是当前K200台架配置；新型号应先完成低增益调试：

```yaml
packages:
  dm_motor_bilateral_control:
    nodes:
      bilateral_control_node:
        motor_a: motor_1
        motor_b: motor_2
        control_mode: differential_torque
        allow_differential_hardware: true
        required_velocity_bandwidth: 100.0
        rate: 500.0
        direction: 1
        stiffness: 50.0
        spring_high_frequency_ratio: 1.0  # 基础调试关闭整形
        spring_transition_time: 0.04
        coupling_damping: 0.4975
        local_damping: 0.005
        max_torque: 0.0
        friction_compensation_enabled: false
        friction_compensation_fraction: 0.6
        friction_torque_limit: 0.2
        extra_viscous_a: 0.0
        extra_viscous_b: 0.0
        extra_viscous_velocity_limit: 0.0
```

这里刻意将补偿设为false，以便空注册表下完成基础调试。完成本机标定和模型核验后，将其改为true，并在确认双轴失能后重启控制器及配套面板，使修改后的YAML生效。也可在停止状态通过面板或ROS参数接口修改该开关，回读确认后再START；这种运行时修改仍需同步保存到部署配置，才能在下次启动时保留。关闭补偿时的手感不等同于已记录的60%原模型补偿结果。

当前[显式三电机物理配置](../config/bilateral_physical_rig.yaml)在同一`bilateral_control_node`键下保存以下差异；这是核对片段，应合并到完整profile，不能作为独立启动YAML：

```yaml
stiffness: 200.0
coupling_damping: 0.65
local_damping: 0.005
spring_high_frequency_ratio: 0.375
spring_transition_time: 0.04
friction_compensation_enabled: true
friction_compensation_fraction: 0.3
friction_torque_limit: 0.4
extra_viscous_a: 0.0
extra_viscous_b: 0.02584737521699079
extra_viscous_velocity_limit: 13.2
```

A/B的事件反馈与100 Hz RAM带宽、C周期反馈与40 Hz带宽在驱动/拓扑层配置，不能靠上述控制器片段复现。stage19已经验证从该profile读取参数后的施力复核和六档速度预试；K200长测/释放见第14.1节。V14/V15、V16的整套冷启动属于历史版本，没有被计作stage19的全栈冷启动。其他实物仍需建立自己的低增益、无补偿基线，不能直接复制这些数值。

**START会重新读取摩擦模型注册表，但不会重新解析磁盘上的运行YAML。** 因此，保存新模型后可在下一次START加载；修改运行配置文件则需要重启相应节点，或使用该参数支持的运行时接口。`control_mode`、硬件许可及两个整形参数均为只读启动参数，必须通过重启更新。

`control_mode`和`allow_differential_hardware`都不是现有launch的声明参数。不要用`ros2 launch ... allow_differential_hardware:=true`代替上述配置。许可必须是布尔true，默认false、运行中不可修改，且只允许搭配差模模式；混合真机/模拟身份始终拒绝。

若跳过launch直接`ros2 run`控制节点，需按节点参数机制显式提供许可，不能假设节点会自行从业务YAML取出该键。完整bringup是本教程的推荐入口。

### 9.3 修改实际总线与电机拓扑

仍编辑同一份完整配置，在对应bringup profile中填写本机设备。下面的串口路径是占位符；配置不会更改设备ID或保存Flash。由于示例启用了`configure_mode_on_startup`，启动时驱动会在失能阶段按配置设置RAM控制模式：

```yaml
packages:
  dm_motor_bringup:
    launches:
      bilateral_control.launch.py:
        parameters:
          namespace: ''
          control_rate: '500'
          dashboard_host: 127.0.0.1
        system:
          bus_names: [main]
          motor_names: [motor_1, motor_2]
          buses:
            main:
              backend: serial
              port: /dev/serial/by-id/REPLACE_WITH_THIS_ADAPTER
          motors:
            motor_1:
              bus: main
              motor_id: 1
              master_id: 0
              mode: 1
              configure_mode_on_startup: true
              profile: j4310_v12
              direction: 1.0
              software_offset: 0.0
            motor_2:
              bus: main
              motor_id: 2
              master_id: 0
              mode: 1
              configure_mode_on_startup: true
              profile: j4310_v12
              direction: 1.0
              software_offset: 0.0
        nodes:
          dm_motor_control:
            motor_node:
              startup_velocity_bandwidth: 100.0
```

这是第二个编辑位置示意，合并到已有键下，不能在YAML中重复添加第二个`packages`键。未列出的原有端口、超时、保护和simulation variant应保留并逐项检查。

| 部署项 | 必须核对的内容 |
| --- | --- |
| 串口与适配器 | 稳定的by-id路径、当前用户读写权限、支持的串口帧协议；同适配器仅一个CAN进程 |
| CAN物理配置 | 实际比特率、经典CAN/CAN-FD、供电和终端；不能由设备路径推断 |
| motor ID | 当前launch范围1～15，同总线唯一，与实际设备一致 |
| master ID | 与设备实际反馈CAN ID一致，避免与控制ID和模式偏移冲突；两轴都为0不必然非法 |
| profile与量程 | 与设备固件版本、PMAX/VMAX/TMAX相符；能力读回不能替代协议确认 |
| 坐标 | 单轴direction/offset、控制器direction、绝对位置连续性、实际可动范围 |
| 机械范围 | 按本机安装填写position_min/max及速度、温度等限制，不能直接把示例大范围当成物理可达范围 |
| 标定 | namespace、硬件环境、设备及坐标身份、模型适用域均匹配 |

当前`serial`后端面向特定适配器：串口固定921600 baud，发送使用30字节封装、接收使用16字节封装，只支持通道0的标准经典CAN帧，不支持CAN-FD。任意USB-CAN即使也显示为`/dev/ttyACM*`，也不保证兼容；适配器格式见[transport.cpp](../src/can_bus/src/transport.cpp)。更换适配器时，使用兼容的协议实现，或选择受支持的`socketcan`后端并把`port`填为已配置好的Linux CAN接口名。`can_bitrate`在当前服务中用于信息记录，不负责设置物理总线位时序；串口波特率与CAN比特率也不是同一个值。接口能力与独占规则见[CAN服务说明](../src/can_bus/README.md)。

`startup_velocity_bandwidth=100`由驱动在失能初始化阶段准备RAM寄存器；`required_velocity_bandwidth=100`由控制器在每次START时再次读取核验。二者作用不同。STOP不恢复40 Hz；掉电后的值取决于Flash配置，需重新完成初始化与核验。

如果新型号没有这个寄存器或含义不同，需要实现相应驱动能力及测试。单纯关闭读回要求不能证明它具有相同的速度反馈动态。

### 9.4 当前输出撤出、热失能与实验结束策略

当前控制节点固定`motion_limits_enabled=false`、`max_torque=0`，拒绝运行时改为启用运动停机或正应用预算。驱动的旧速度、报告力矩、估算力矩及行程阈值已不再作为主机自动失能条件；把旧参数写进配置不会恢复旧行为。核心中保留的预算数学分支用于离线/历史调用，不代表当前ROS节点支持该部署策略。

当前驱动的MOS/转子热阈值独立生效，不依赖旧`host_protection_enabled`开关。通用默认55°C；当前台架A/B为50°C、C为48°C。达到任一热阈值时请求失能；它与数据异常撤出输出、用户显式STOP、有限实验正常结束STOP分别记录。电机固件自身故障保护仍有独立行为。

当前自动/人工试验守卫监测反馈、来源、父进程心跳和预定时段，不再使用旧10 rad/s、0.8 rad/s、0.7 Nm或45°C等独立运动中止门。速度、力矩、行程仍用于编码能力检查、记录和离线验收；额定协议范围也没有被取消。实验失败先撤出本轮输出，正常结束或显式STOP才执行失能确认。实际检查项见[auto_test_guard.py](../src/dm_motor_bilateral_control/dm_motor_bilateral_control/auto_test_guard.py)和[热策略](../src/dm_motor_control/include/dm_motor_control/thermal_policy.hpp)。

迁移时逐项核对真实固件、驱动策略和机械条件，不能从一个名为`feedback_stop`或`host_protection_enabled`的字段推断实际失能语义。

### 9.5 启动前只做配置结构核对

加载构建环境后，在仓库根目录执行以下只读脚本。它检查第9.3节的串口适配器示例，不启动ROS节点，不读取实物寄存器。若适配其他受支持后端，例如SocketCAN，需要相应修改总线断言并预先配置Linux CAN接口：

```bash
python3 - <<'PY'
if not __debug__:
    raise SystemExit('此检查依赖assert，请移除PYTHONOPTIMIZE后重新运行')

from common import ConfigManager
from dm_motor_control.system_parameters import SystemParameters, system_parameters_path

cfg = ConfigManager('deployment/my_bilateral/runtime.yaml')
profile = ('dm_motor_bringup', 'bilateral_control.launch.py')
launch = cfg.launch(*profile)
control = cfg.node_parameters('dm_motor_bilateral_control', 'bilateral_control_node', profile)
driver = cfg.node_parameters('dm_motor_control', 'motor_node', profile)

assert control['control_mode'] == 'differential_torque'
assert control['allow_differential_hardware'] is True
assert control['required_velocity_bandwidth'] == 100.0
assert driver['startup_velocity_bandwidth'] == 100.0
assert float(launch['parameters']['control_rate']) >= control['rate']
assert control['stiffness'] >= 0  # 主机K，不是原生Kp；不构成稳定性验收
assert control['coupling_damping'] >= 0 and control['local_damping'] >= 0
assert 2 * control['coupling_damping'] + control['local_damping'] <= 5.0
assert 0 < control.get('spring_high_frequency_ratio', 1.0) <= 1.0
assert 0 < control.get('spring_transition_time', 0.04) <= 0.5
assert control.get('spring_high_frequency_ratio', 1.0) == 1.0 or control.get('coupling_mode', 'bilateral') == 'bilateral'
assert control['max_torque'] == 0
assert not control.get('motion_limits_enabled', False)
buses = launch['system']['buses']
assert buses, '总线配置不能为空'
assert all(bus['backend'] == 'serial' and bus['port']
           and 'REPLACE_' not in bus['port'] for bus in buses.values()), \
       '请填写本机串口配置，不能保留示例占位符'
SystemParameters(system_parameters_path(cfg))
print('配置结构与预期参数检查通过；尚未核验实物身份或寄存器')
PY
```

结构检查通过还不代表串口存在、模型匹配、实际坐标正确或硬件可以开始。实际参数仍需在启动后的状态与能力读取中确认。

### 9.6 启动完整真机系统

确认选中了本机配置、停止其他同总线运动程序并检查机械条件后：

```bash
ros2 launch dm_motor_bringup bilateral_control.launch.py \
  simulation:=false \
  config_file:="$PWD/deployment/my_bilateral/runtime.yaml"
```

该命令会启动真实总线/驱动并执行配置的失能初始化，仍需显式START才使能。双边页面默认为`http://127.0.0.1:8084/`。浏览器按配置host访问；使用本机监听地址时，远程访问另行使用可信的转发方案。

只有已存在且配置正确的两轴驱动时，才使用附加入口：

```bash
ros2 launch dm_motor_bilateral_control bilateral_control.launch.py \
  config_package:=dm_motor_bringup \
  config_launch:=bilateral_control.launch.py \
  config_file:="$PWD/deployment/my_bilateral/runtime.yaml"
```

这里通过`config_package`和`config_launch`复用上述bringup的namespace、面板和节点覆盖；只附加控制器与面板，不启动驱动。省略它们时会使用附加入口自己的profile，修改过的bringup namespace等设置不会自动继承。

附加入口不修改现有驱动的模式、频率、V_BW或保护。每个控制、观察、记录进程必须使用一致的ROS域与namespace；不要同时再启动完整bringup。

### 9.7 让标定写入同一份部署注册表

双边控制与标定必须使用同一份`config_file`，才能通过顶层`system_parameters_file`找到同一个共享文件。只在双边启动命令中指定部署配置、随后按默认入口启动标定，会使二者可能读写不同的注册表。

先在部署副本的以下位置设置标定的真机许可，并按本机机械条件检查该节点的`max_torque`、`max_speed`、`max_travel`、`max_temperature`、`feedback_timeout`及激励参数：

```yaml
packages:
  dm_motor_calibration:
    nodes:
      calibration_node:
        allow_hardware: true
```

仍然合并到已有键下，不重复添加`packages`。这个许可与`allow_differential_hardware`相互独立；`calibration.launch.py`没有名为`allow_hardware`的launch参数。设置许可只允许之后的显式开始，不会自动运动。

由第9.6节启动两轴驱动后，保持双边控制停止；在另一个已加载工作区的终端附加A轴标定：

```bash
ros2 launch dm_motor_calibration calibration.launch.py \
  config_file:="$PWD/deployment/my_bilateral/runtime.yaml" \
  motor_namespace:=/motor_1 namespace:=calibration_motor_1 \
  dashboard_host:=127.0.0.1 dashboard_port:=8087
```

该入口仅启动标定节点和面板，不重复启动电机驱动。A轴完成、明确停止并确认失能后，再逐轴处理B；相应参数为`motor_namespace:=/motor_2 namespace:=calibration_motor_2 dashboard_port:=8085`。端口须未被其他实例占用；自定义机器人namespace时，`motor_namespace`填写实际完整电机名。

当前标准 `calibration.launch.py` profile 默认 `quick_excitation: auto`：先进行有界预探测与实测回位，选择满足跟踪、速度覆盖和保护要求的激励，再采集正式训练与独立验证数据。预探测样本不混入正式拟合；未选出候选时保留失败报告并停止，不自动放宽门限。面板可以显式选择 `fixed`。裸节点、离线CLI及其他精密辨识入口的默认值分别定义，不能仅凭它们也叫“标定”便假定同样启用了自动选择；实际实验以报告保存的请求配置、选中配置和分区数据为准。

当前源码还提供`low_speed`短行程低速采集入口，用固定空间区间的正反向运动、重复采集和独立速度档检查低速行为。它目前只输出诊断，始终保留`qualified=false`，不生成可供双边加载的`calibration.json`，也不发布共享模型；完成采集不表示已经获得合格摩擦参数。该入口的协议及限制见[短行程低速摩擦采集](../src/dm_motor_calibration/README.md#短行程低速摩擦采集)。不要把它的正反向平均阻力直接当成精确库仑摩擦或静摩擦常数。

以下模型发布步骤针对实际产生模型结果的标定流程，例如标准快速标定：

1. 在标定面板完成新实验，查看原始数据、独立验证与速度覆盖。实验结束只保存报告，不会自动更新共享模型。
2. 在“拖动测试”选择该模型，完成补偿运动检查并显式停止。**标定面板的持续拖动模式以显式STOP结束，关闭网页不会停止**；双边面板也不能依赖关页停机，其额外的控制器会话心跳问题见第11.3节。
3. 确认两轴停止后，在“应用模型”中选择来源，勾选“认可测试结果，替换该电机的共享机械参数”，点击“保存参数”。保存端再次核验当前失能、模型身份与哈希、对应测试的正常结束、补偿采样及停止确认。
4. 检查保存成功提示中的实际路径，必须是该部署的`system_parameters.yaml`。保存只原子替换对应电机的机械模型，保留另一轴。人工接受的不合格候选仍保留`qualified: false`。
5. 退出本次标定操作，确认其不再发送目标，再在下一次双边START加载并验收新模型。先核对状态中的模型来源，再比较手感或执行角差测试。

共享文件的相对路径以`runtime.yaml`所在目录解析，标定进程需要该目录的写权限。运行报告和共享模型是不同产物；仅把`calibration.json`复制到某个实验目录，并不会让双边控制器自动使用它。

<a id="commissioning"></a>
## 10. 新机器上的调试顺序

1. **失能检查通信与坐标。** 逐轴手动小幅转动，核对位置、速度方向和连续性，确认A/B映射；检查反馈率、计数、时间、温度及设备状态。坐标错向可能把恢复力变成推动力。
2. **验证本地执行通道。** 使用已受控的单轴流程核对力矩符号、编码量程和本地速度阻尼。不同型号应先确定稳定的D与速度反馈条件，不能因为协议允许D=5就直接使用。
3. **关闭摩擦补偿、以适合本机的较低K验证双向耦合。** 逐步提高K和Dc，固定记录每次配置；基础错误未解决时不通过补偿掩盖它。
4. **检查静止、短触碰及释放。** 分别推动A/B，观察相对运动、共同漂移、持续窄带振动和控制质量。出现增长振荡时停机分析，不继续依靠手握住维持稳定。
5. **使用统一标定入口标定本机摩擦。** 通过[标定系统](../src/dm_motor_calibration/README.md)选择单轴、适当速度域和模型。当前标准入口先自动预探测；选定后依次训练、实测回位、使用另一条轨迹独立验证，默认正式训练40秒、验证20秒，预探测与回位时间另计。保存完整报告，确认预测误差和正反速度覆盖均合格，再完成补偿对照及所选模型的拖动检查，最后保存到共享参数文件。人工手感接受不替代独立轨迹精度验证；预测合格也不等于其中的惯量J已准确辨识。标定和双边控制不同时占用同一电机。
6. **开启匹配模型并逐步增加补偿。** 以关闭补偿为基线，比较正反、低速、反转和松手；本机60%是经过验证的取值，不是迁移公式。
7. **达到目标K之后重新执行完整验收。** 记录真实驱动配置、负载、姿态、温度、外部输入和完整STOP。低增益通过不能代替目标增益通过。

同时改变K、D、补偿、带宽和滤波会使结果难以解释。每轮保持可比较的基线，单独记录失败和未执行阶段，不覆盖原始报告。

有负载、重力、弹性联轴器或额外惯量时，需要把它们加入模型和试验范围。当前摩擦补偿不自动承担重力补偿；把重力当成方向摩擦会在姿态变化时产生错误助力。

<a id="acceptance"></a>
## 11. 自动和人工验收

### 11.1 自动角差流程

当前`auto_test`识别差模模式并校验按配置映射的原生增益，即P0、D=2Dc+B，基础示例为P0/D1，当前台架为P0/D1.305。它会先用固定的原生P40/D1缓慢**物理移动到当前坐标0 rad**，不会重置编码器。因此运行前必须验证回零路径及P40/D1单轴动作适用于该机器。

推荐分别执行+5°、−5°，通过后再分别执行+30°、−30°。每轮独立保存报告并确认停止，不应在一次失败后无条件循环后续场景。下面是单轮示例：

```bash
ros2 run dm_motor_bilateral_control auto_test --hardware \
  --angle-offset-deg 5 --transition-time 2 --observe-seconds 5
```

如使用自定义namespace，通过`--controller`、`--motor-a`、`--motor-b`显式指定。每轮流程为：回零 → START及带宽核验 → 5秒静置 → 2秒五次曲线角差过渡 → 5秒保持 → 正常结束STOP及结果核对。

默认报告目录为`~/.ros/dm_motor_bilateral_control/auto-tests/<UTC时间>-<随机标识>/`，命令结束时输出实际`report.json`路径。主要文件为`report.json`、`feedback.csv`和`state.jsonl`。也可在命令后添加`--output /path/to/new-experiment`指定未创建或已有但为空的目录；工具拒绝覆盖非空目录。每轮保留原始通过或失败报告，再检查其中的停止确认和配置恢复结果。

真机角差过渡允许2～5秒。K=50时，瞬时30°阶跃理想请求约26.18 Nm，不是本流程验证过的输入。当前工具不再添加0.8 rad/s、0.7 Nm、45°C等旧运动中止门，也不再临时设置`motion_limits_enabled=true`等五项控制器参数；旧描述属于历史版本。记录器仍核验来源、反馈、父进程心跳和有限时段，异常撤出输出，显式STOP或计划正常结束才执行失能，驱动超温失能独立存在。

标准`auto_test`/`manual_test`的配置快照尚未包含两个整形参数，不能单独作为K200配置身份的完整证据。运行前另外保存ROS参数读回；当前K200规定速度/释放验收使用会核验整形参数的[三轴台架入口](../tools/physical_rig/bilateral/README.md)，不把K50历史角差通过记录当作K200通过。

差模自动评分检查相对闭合、方向、过冲、停稳及两轴/相对运动的振动，不强制要求两轴各转偏置的一半。共同坐标自由、摩擦和惯量不同，可能主要由一轴完成闭合。

### 11.2 固定时间的人工验收工具

仓库提供的`manual_test`会先回零，然后固定执行5秒基线、5秒人工接触、5秒释放观察。它不是持续使能入口：

```bash
ros2 run dm_motor_bilateral_control manual_test --hardware --axis a --scenario touch
```

另行选择`--axis b`或`--scenario drag`。该工具继承模式识别，要求已配置500或1000 Hz控制、V_BW要求100 Hz、操作会话超时不超过1秒；保留固定观察时段、数据新鲜度和来源检查，已移除旧速度/力矩/行程中止门。它仍是固定输入条件的短时人工试验，不替代规定速度长测；预检拒绝也可能是当前部署不满足工具条件。

默认报告目录为`~/.ros/dm_motor_bilateral_control/manual-tests/<UTC时间>-<随机标识>/`，同样支持`--output`指定新目录或空目录。除`report.json`、`feedback.csv`和`state.jsonl`外，查看`manual-analysis.json`中的接触、释放、同步误差和频谱分析；保留操作者实际动作的说明，避免把提示时间当作真实接触时间。

运行记录合格并正常退出后仍是 `pending_operator_confirmation`，还需离线人工声明；不能把程序提示“松手”当作已经松手。具体确认命令和声明项见[人工测试接口](../src/dm_motor_bilateral_control/README.md#短时人工轻推与往返拖动)，只有操作者实际完成了对应动作，才填写相应确认。

### 11.3 持续拖动与现场交互

持续运行必须有明确的控制器会话和结束方式，不能把关闭网页当成电机STOP。当前网页`/api/release`和网页会话超时只释放浏览器操作权，不发送STOP；页面上的旧“退出即停止”提示不能作为停机证据。停止应使用显式STOP，并按第6.3节核对新鲜失能反馈。

还需区分两种心跳：当前`PairedDashboard.heartbeat()`只更新网页会话时间，未向`/bilateral_control/operator_control`转发`HEARTBEAT`；而控制器通过该服务START后要求操作会话心跳。仅保持页面可见不能据此证明持续耦合，这条网页持续操作路径不在stage19台架验收范围内。自动采集入口使用自己的控制器心跳与有限时序。

需要持续记录时，监督进程应绑定本轮PID/source/目录，发送正确的控制器会话心跳，记录反馈、温度、速度、控制来源、实际P0/Dh及带宽。计划正常结束或显式STOP后核验失能；数据异常撤出输出并单独记录`neutral_confirmed`，不能用它冒充`stop_confirmed`。

2026-11-04使用的持续手测脚本是绑定当时进程和记录目录的本地实验工件，不是仓库通用CLI，本教程不依赖它，也不要求复制其绝对路径。

| 人工动作 | 记录重点 |
| --- | --- |
| A轻推、B自由；随后交换 | 跟随方向、起动阻力、是否出现持续振动 |
| 慢速正反拖动 | 连续性、停走、方向差异、摩擦适用域 |
| 往返换向 | 换向冲击、旧助力是否残留、角差和力矩峰值 |
| 明确松手并保持不再接触 | 释放后速度、位置滑行、持续振荡及漂移 |
| 两轴共同运动 | 共模阻力；双手输入不能按零外力拟合 |
| 受控快速拖动 | 延迟、跟随误差、物理饱和和实际保护触发原因 |

<a id="measurement"></a>
## 12. 数据记录与效果评价

### 12.1 每次实验的最小记录

每次实验使用独立目录，至少保存：

- 运行配置、标定文件及哈希，提交号、未提交差异及未跟踪源码文件，实际二进制和进程身份；只记HEAD或保存`git diff`无法描述全部当前源码。
- 两轴原始CAN TX/RX、完整MotorFeedback、MotorState、BilateralState、故障和状态变化。
- 原始主机采集时间`receive_time`、记录器接收时间、反馈序号、目标序号/来源、目标有效期及控制周期；当前协议没有提供的设备采样时间不能自行补造。
- 操作者动作标签：哪一轴、另一轴是否自由、接触/释放提示及实际反馈、停止原因。
- 新鲜双轴停止证明，以及记录器是否正常结束。

使用rosbag或其他记录器前先验证话题发现和持续写入。MotorState是快照，可能重复同一feedback_count，也可能未覆盖每一帧；逐帧统计优先使用完整MotorFeedback和CAN观察，并保留源时间。

`auto_test`和`manual_test`会保存评分用的反馈CSV、状态和事件，但没有订阅原始CAN，也没有在CSV中保存完整MotorFeedback字段。需要上述完整证据时，另开同ROS域、同工作区环境的记录终端。已安装rosbag2、使用默认真机namespace时，可执行：

```bash
bilateral_record_dir=$(mktemp -d /tmp/bilateral-record.XXXXXX)
ros2 bag record -o "$bilateral_record_dir/rosbag" \
  /can/main/rx /can/main/tx_observed /can/main/status \
  /motor_1/feedback /motor_1/state \
  /motor_1/setpoint /motor_1/target \
  /motor_1/control /motor_1/control_result /motor_1/task_events \
  /motor_2/feedback /motor_2/state \
  /motor_2/setpoint /motor_2/target \
  /motor_2/control /motor_2/control_result /motor_2/task_events \
  /bilateral_control/state
```

`setpoint`是当前双边控制器发布 `MotorSetpoint` 的高频通道，保留目标的来源、序号和有效期；`target`是驱动支持的另一兼容入口，保留它可记录使用该入口的其他程序，但它不会镜像`setpoint`流量。`control`/`control_result`保留操作请求与结果，`task_events`保留回零等任务事件。它们仍是软件层记录，不等于电机内部执行应答。

自定义namespace时先核对实际话题名。确认记录器已订阅全部目标话题并持续写入，再开始运动；STOP后保留到新鲜失能反馈写入，随后正常结束记录器。原始CAN观察队列的`observer_dropped`及反馈计数需随记录检查；仅启动了rosbag不等于已证明零丢包。配置文件、源码/二进制哈希及操作者标签仍需一并保存在该次目录，rosbag不会替你生成这些依据。

### 12.2 力矩字段不能混用

| 量 | 实际含义 | 不能据此直接声称 |
| --- | --- | --- |
| 设备报告torque | 电机报告通道的值，可能带滤波和内部估计 | 人手实际施加的力矩 |
| `target_a/b.torque` | 差模弹簧＋摩擦＋编码修正＋显式扰动的前馈字段 | 总电磁力矩或纯摩擦 |
| `friction_torque_a/b` | 摩擦模型补偿，加上显式启用时的独立extra速度助力 | 双轴耦合力矩或全速度域已标定摩擦 |
| `estimated_torque` / `raw_torque` | 根据目标与反馈计算的需求/估算 | 独立测得的轴端输出 |
| 仿真手柄外力 | 模拟环境中已知施加的外力矩 | 真机手力测量 |

差模模式下，前馈还包含主机弹簧。不要沿用只包含摩擦、量化和脉冲的旧字段说明解释它。当前BilateralState没有单独发布完整的弹簧缩放系数；`gain_scale=1`也不证明弹簧未受协议余量限制，需要结合饱和标记和实际目标分析。

### 12.3 位置误差与整形内部状态不能混用

`BilateralState.position_error`来自用于质量检查的历史反馈配对；`virtual_position_error`在它上面加已施加的δ。二者都不是逐控制周期的共同时间整形误差，不能直接用`−K·state.position_error`重建真实弹簧力。

当前弹簧先计算合法共同时间的未整形误差`e`，再用`SpringResponse`得到`e_s`。`e_s`没有作为独立字段完整发布。要验证实际计算，应保存反馈回调/控制时序和原始目标后作生产算法回放；stage19已做此核对。评价同步效果则使用未滤波的编码器位置在共同采集时间上的差，不能用变小的`e_s`冒充更好的真实同步。

同步验收同时报告方向对齐后、固定原点且未去均值的A−B误差均值、RMS和绝对值最大值，并注明持续窗口和全程采样范围。去趋势后的3–80 Hz位置波动与CT滤波速度响应用于不同判断，不能替代同步误差。候选比较需保留位置参考、方向和工况；跨场景差值不作单参数因果结论。

每轮记录还应包含K、r_s、τ_s、D、反馈时序、实际带宽和补偿参数；同时区分名义频率响应、协议输出、实际位置同步及经外部传感器测量的力。具体比较方法见[K200报告](shaped-stiffness-200-20261110.md)。

### 12.4 验收看什么

自动输入记录应检查相对闭合误差、过冲、停稳时间、全过程持续窄带振动、真实运动范围、速度和温度峰值、降级、饱和及完整STOP。

手感评价应在相同速度、输入方式、负载和温度下比较基线与候选；有外力传感器时才能直接量化手力和阻力曲线。没有传感器时保留操作者原话与电机记录，不能把Dashboard上一个力矩读数称为摩擦或手推阻力。

不要只看最后1秒已经静止：过程可能振动后因摩擦或保护停下。低阻力下较长的共同滑行也不必然是自激，应结合明确释放标签、速度趋势和振动频带判断。

传输审计还需说明：CAN帧未必携带软件目标序号，时间附近字节一致只能证明相容性，不能总是唯一关联到某一次软件发布；空的DDS丢失事件字典不等于零丢包。

<a id="troubleshooting"></a>
## 13. 常见问题定位

| 现象 | 优先检查 | 合适的处理方向 |
| --- | --- | --- |
| 页面显示shared_reference或P100/D1 | 配置文件、profile覆盖、旧进程/安装包 | 显式选择差模并重启匹配版本，不能只修改页面标签 |
| 差模真机START被拒绝 | 只读许可、两轴身份、实际参数是否传到节点 | 检查完整YAML与参数展开，不绕过身份门禁 |
| 带宽不符 | 驱动入口是否完成RAM初始化；实际读回 | 失能状态重新准备驱动；仅重启附加控制器不会设置V_BW |
| 补偿无法开启 | 文件路径、namespace、hardware/simulation、坐标与量程 | 使用本机匹配标定，先关闭补偿定位基础问题 |
| 轻触后出现增长振荡 | 方向、反馈/执行迟滞、本地D稳定性、过补 | 保存全程记录；按低增益、无补偿基线逐项排查 |
| 稳定但共同拖动很重 | 是否仍有原生位置环；真实发送目标及其年龄 | 分离位置滞后反力、速度动态与摩擦，不盲目增大摩擦补偿 |
| 推动后无输出 | `output_inhibited`、原始异常、源变化、热事件与真实使能状态 | 区分撤输出和失能；旧速度/力矩停机门不再是当前策略 |
| 大相对角差无输出 | 协议/关节边界、目标位置字段、协议余量缩放 | P0采用中性可编码位置；查看弹簧饱和与D保留条件 |
| 松手后继续滑行或缓慢漂移 | 共同阻尼、实际摩擦下界、补偿与量化偏置 | 比较有/无补偿；区别惯性滑行与持续供能 |
| 刷新网页后显示ACTIVE但实际未使能 | 状态时间、source、目标状态、陈旧缓存 | 以新鲜驱动反馈为准，建立本轮确认，不自动重启 |
| STOP返回但轴仍在动 | 已失能还是停止未确认、是否有惯性/外力 | 分开记录电气失能与机械静止，保留停止链证据 |

<a id="evidence"></a>
## 14. 已验证结果、边界及交付清单

### 14.1 已验证结果及范围

stage19已归档的K200整形方案完成340例研究仿真、27轮真机采集（其中6轮C轴准备），并通过301.24秒连续运动、612个速度窗口和七轮规定速度释放。0.8/1.2 Nm输入的施力区间同步误差RMS平均比同带宽K75降低17.3%/31.9%；连续变速长轮RMS比历史K75高12.2%，所以不能称所有工况都更同步。13.2 rad/s释放的持续停稳判据最晚确认分别为4.6和3.8秒，观察时长为5秒。

这是当前A/C重新固定、B自由的有限工况验收。全频段K200、校准后的机械端口刚度200、K500和真实硬接触没有验证成功；用户尚无法安装B止挡。生产计算回放、失败方法、模型边界和完整记录见[当前K200报告](shaped-stiffness-200-20261110.md)。下面的K50、B100及2026-11-06减阻结果保留为历史证据。

随后针对人工感到的低速空载微振，另行冻结了频谱与位置波动验收尺度，并继续实测K500/K1000。两者在0.8 Nm驱动下有实质跟随运动，但所有已测低速双边候选仍未通过新的平稳性要求；延长慢支路、降低高频刚度或整形共同速度反馈都没有解决全部问题。**K20–1000平稳工作范围尚未验证成功**，研究运行参数不等于生产配置或本教程推荐值。逐轮结果及失败限制见[K20–1000研究报告](k20-k1000-control-20261110.md)。

此前第二序列测量在K1000／高频25／τ0.5 s下完成21.6 s负向0.3 rad/s驱动，来源、完整释放与短/长工作点通过；三轴均在释放后.55 s确认停稳。六项平顺性仍有五项失败，相对位置3–80 Hz RMS为.927 mrad、主峰11.5 Hz。冻结此前正向记录的响应系数，在新留出数据上降低预测MSE 5.43%，略超过预定5%门；这不是减振率，也没有获得可信误差界或鲁棒稳定性资格。对新记录的一次原CT48重新估计随后未通过：留出改善仅.763%，分半响应差1.131，新响应未用于反馈设计。此前正向固定码与M0试验的五项失败保持。这些测量节点均未成为本教程的生产实现；原S19与C周期反馈已恢复，三轴禁能。实测、独立预测及研究边界见[本轮实验报告第32–34节](high-stiffness-experiments-20261116.md#32-第二序列负向真机完成释放通过五项平顺性仍失败)和[第二轮文献综述](high-stiffness-research-20261116.md)。

2026-11-12本轮调查结论见[可行性结论报告](k20-k1000-feasibility-conclusion-20261112.md)。独立mode4研究工具已验证受限启动与停止流程，但2 mrad微步没有可辨响应；20 mrad能力对照已有位置变化，仍因速度守卫提前停止，未完成往返。它尚未形成新的双边控制实现，也未替换本教程的生产MIT控制路径。原PI、模式和启动限幅已恢复；不能将研究工具的单轴软件测试等同于全K性能验收。

同日完成的独立1 kHz研究工况也未成为推荐实现：A/B与控制器升频、C保持500 Hz，完整运动和STOP结束后仍有五项平顺性失败；RID81最大间隙还略超原20 ms门，完整释放没有正式资格。已恢复A/B500、C周期反馈和原S19参数，教程中的生产设置未因该试验更改。见[当前研究结论](k20-k1000-current-summary.md)。

研究报告第17节的完整零叠加基线采用K1000／高频25／τ0.5／Dc0.65，约0.3 rad/s时相对位置3–80 Hz RMS为0.944 mrad，主峰34.5 Hz，仍超过原0.5 mrad平顺性上限。该次采集、来源和完整5 s的C驱动释放检查通过，说明“松开后能停稳”与“持续低速无微振”必须分别验收；C当时仍与A机械连接，A/B在释放窗口内保持耦合。详情见[研究报告第17节](k20-k1000-control-20261110.md#17-第三次零叠加测试背景测量有效低速平顺性仍失败)。这不是将K1000或新的实验保护代码推广到生产默认配置。

随后反向零叠加测试同样取得完整来源与释放证据，但相对RMS为0.898 mrad，主峰40 Hz，平顺性仍失败。原25–38 Hz窄带虽然通过，最差4 Hz频带及总波动仍超限，不能只盯住正向34.5 Hz一处。两次方向、绝对角度及时间不同，峰位差异的原因尚未唯一确定，见[研究报告第19节](k20-k1000-control-20261110.md#19-反向零叠加基线约40-hz相对波动平顺性仍失败)。

另一次只增加localD至0.105的有限真机测试，相对RMS为0.826 mrad，主峰为6.5 Hz；原平顺性及一项B轴80–200 Hz不利变化检查仍失败。完整释放通过，结束后恢复localD0.005，没有把该候选加入生产默认配置。不同频带、同步误差与运动幅度的代价见[研究报告第20节](k20-k1000-control-20261110.md#20-locald0105有限试验部分波动降低平顺性与不利变化仍失败)。

后续K25诊断参考首次在使能前因控制器反馈陈旧被拒绝，没有产生性能测量。全禁能观测随后复现A compact回调约8.19 s的空窗和旧样本积压，而A State与B compact仍更新；因此网页或记录器反馈新鲜，不能替代控制器自身的反馈年龄核验。原80 ms限制正确拒绝旧样本。独立BEST_EFFORT副本的有限禁能对照未复现积压，但不证明永久修复，见[研究报告第22–23节](k20-k1000-control-20261110.md#23-全禁能诊断复现a反馈积压原新鲜度保护有效)。

后续C紧凑反馈也在20 s禁能诊断中出现约8.196 s回调空档及旧样本交付；仅把其订阅改为BEST_EFFORT128的同条件对照中，最大回调间隔为6.001 ms。初始约92 ms旧样本仍保留，原新鲜度与配对保护必须继续执行。这是研究通信路径的有限对照，不能据此宣称控制平顺性通过，见[研究报告第36–37节](k20-k1000-control-20261110.md#37-c-的-best_effort128-禁能对照本次未再出现秒级积压)。

随后纯K25／BEST_EFFORT完成一次有效运动测量及5 s释放检查，原六项平顺性要求全部失败，相对3–80 Hz RMS仍为0.886 mrad。完整6 s未去均值的AB同步误差RMS为4.611 mrad，旧反向K1000参考为0.844 mrad：慢支路移除没有消除微振，却伴随明显同步代价。两次刚度、QoS、角度和预载不同，不能作单参数因果结论。该候选未推广，见[研究报告第25节](k20-k1000-control-20261110.md#25-纯k25有效测量振动未解决运动同步误差明显增加)。

21.6 s K1000／高频25长背景记录和完整5 s释放通过；原0.8–5.3 s相对3–80 Hz RMS为1.017 mrad，六项平顺性要求仍全部失败。12 s背景用于后续有限辨识，不能当作消振或全范围验收。见[长背景实测与评分修正](k20-k1000-control-20261110.md#29-首个216秒长背景记录与释放通过低速振动仍未通过)。

后续31 Hz、±6码的21.6 s有限加载辨识已完成，来源、五通道的长窗响应及完整释放通过。B单频响应约8.524 mrad/请求Nm、相位−122.06°，只能用作局部分析约束；原短窗历史频带比较仍有两项失败，整体辨识研究及补偿准入未通过。该历史阶段已恢复stage19并禁能；不能据此推定其后恢复实例仍采用K200参数。最新状态、同步代价和未解决项见[当前结论](k20-k1000-current-summary.md)，完整数据见[研究报告第32节](k20-k1000-control-20261110.md#32-长31-hz辨识完成单频响应可用整体研究仍未通过)。

参考配置下，自动角差、现场拖动、三轴恒速往返、释放以及一次302.04秒连续变速已有历史记录。2026-11-06的32轮历史同配置对照中，13.2 rad/s的C平均驱动力矩：单边0.60653→0.47931 Nm，双边0.59678→0.45235 Nm。新增项为A独立测得的粘性系数0.00966546367 Nm·s/rad，位于原60%模型补偿比例之外；生产注册表未因此改写，测试后恢复原参数。新双边平均负担接近新单边，但波动仍较大，低速改善也有方向差异，见[完整结果](2026-11-06-reconnected-friction-comparison.md)。

C是测量驱动器，C上报力矩含自身损耗；它不是独立手力传感器。短时稳速减阻、主动惯量抵消、自由释放稳定和手动触感是不同验收项目，不能互相代替。跨控制器版本的历史降幅也不能单独归因于某个新系数。

### 14.2 模型和稳定性边界

原模型、固定激励新模型、自动激励v3模型曾分别做过独立验证；v3虽通过标定和单轴对照，在双边应用中仍出现约10 Hz纹波，未部署。因此消费模型时要核验身份、方向、速度域及实际应用表现，不自动选择最新文件或增大补偿比例。

新增独立B测试在A/C失能、无双边反馈、巡航输入恒定时仍观察到波纹。其中约720次/报告坐标圈的分量随速度由约17.5 Hz移动到52 Hz，不能把所有峰都当作同一个固定频率的自激振荡。高分辨率0x50 `p_m`与紧凑位置来自电机侧测量；两者一致可以排除仅由紧凑量化造成的解释，却不能证明输出轴实际同幅振动。0x51 `xout`是另一个输出侧读数，采样时刻、带宽、准确度及减速器内部运动须另行核验，不能将两个位置读数混用为控制坐标。早期固定角度误差表未通过跨速度独立预测。随后独立实验工具在单一负向速度、原生D1.305下测试固定25%空间补偿，“关闭—开启—关闭”的原始位置3–80 Hz RMS为0.4887→0.4045→0.4816 mrad，通过局部预定比较；它尚未加入生产双边控制器，也未取得跨速度、真实输出侧或K20–1000资格。该研究补偿与本教程的生产摩擦补偿是不同功能，参数不能互换，见[K20–1000研究报告第12节](k20-k1000-control-20261110.md#12-首次有限补偿真机对照局部测量波动下降双边目标仍待验证)。

拆除C、假设B物理粘性比辨识低20%、存在反馈批次的B100仿真释放曾仅有0.1238个百分点增长余量。这个敏感性结果限制了稳定性外推，不能因为台架释放通过就宣称任意负载或人手接触都稳定。更高刚度、不同内部带宽、跨机器链路和更强补偿都应建立自己的轻触/释放证据。细节及原失败记录见[历史实验](experiment-history.md)。

### 14.3 当前保留的验证入口

- 纯控制与编码：`test_bilateral`、`test_differential`、`test_spring_response`、`test_velocity_bandwidth`、`test_stop_confirmation`。
- 物理仿真：离线基准、三轴fixture、`test_light_touch`；整形只在共同时间双向差模路径启用，`scan_stiffness.py`从配置传递整形参数，历史`compare_identified.py`拒绝不支持的整形数据；节点回归覆盖共同时间弹簧、单边反作用隔离、源切换和失鲜输出撤出。
- 真机自动与手动：标准 `auto_test`、`manual_test`；联轴短轮/释放/长轮复用[物理工具](../tools/physical_rig/README.md)。
- 标定与恢复：quick独立验证、低速分析、独立高速采集、模型身份与最新实验恢复。

一次性参数搜索、弃用的位置摩擦补偿和旧80/81双寄存器采样已移出生产树；当前速度补偿、原生位置观察、反馈时序和确认停机保持。构建与测试必须使用当前源码对应的安装前缀，不把历史二进制通过当作新一轮结果。

### 14.4 迁移完成应交付的内容

按[迁移验收记录模板](bilateral-control-deployment-record.md)汇总下列内容，报告链接指向本机实际保存的实验目录，并保留未通过和未执行项：

- 一份明确的完整运行配置和本机标定文件，包含设备身份、坐标、模型适用域及版本。
- 一份源码/二进制/参数清单，能确认实际运行的是差模P0/D1或新平台对应的等效实现。
- 单轴通信、坐标和本地执行检查记录；失鲜、超时、STOP及迟到消息不重新使能的验证。
- 基础仿真、目标参数下自动角差、A/B轻推释放及往返拖动报告；失败与未执行阶段保留。
- 操作者手感确认与完整原始数据；若声称量化减阻比例，需要对应的外力测量或明确标注为仿真结果。
- 当前两轴已确认停止、如何启动/停止、重新上电后如何恢复驱动配置的操作说明。

### 14.5 延伸阅读

- [静态K200整形：仿真、真机、同步性能与完整证据](shaped-stiffness-200-20261110.md)
- [K200/K500前阶段方法搜索与失败证据](high-stiffness-feasibility-20261110.md)
- [近期研究核查及方法选择](high-stiffness-research-20261110.md)
- [控制器完整接口与历史实验](../src/dm_motor_bilateral_control/README.md)
- [本机手动记录与模型校核](../src/dm_motor_bilateral_control/docs/2026-11-04-manual-identification.md)
- [差模仿真对照、失败候选及模型边界](../src/dm_motor_bilateral_control/docs/2026-11-04-differential-simulation.md)
- [差模真机自动与手动测试](../src/dm_motor_bilateral_control/docs/2026-11-04-differential-hardware.md)
- [优化仿真配置及运行方法](../config/bilateral_optimized_simulation_20261104.md)
- [通用电机标定入口](../src/dm_motor_calibration/README.md)
- [快速标定独立验证与双边应用记录](experiment-history.md#calibration-quick-validation-2026-11-04)
- [自动激励实现与新模型标定记录](experiment-history.md#calibration-automatic-excitation-2026-11-04)
- [起动阈值、原始记录与物理解释边界](experiment-history.md#calibration-breakaway-2026-11-05)
- [三电机V14/V15短轮、B100选择与V16连续变速验收](experiment-history.md#three-motor-bilateral-baseline-2026-11-05)
- [仿真器说明](../src/dm_motor_control/SIMULATION.md)

源码、配置和部署示例使用仓库相对路径。本机实验归档的本地绝对路径用于补充核验证据，不是构建、启动或移植本方案所需的依赖。
