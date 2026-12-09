# 当前工装的普通 K20 基线：模型、软件与实际部分记录

**更新（2026-11-18）：** [实机接触／释放结果及逐项证据](bilateral-contact-results-20261118.md)。K20、50、75、100、200、300、500、750、1000 九个指定增益均有本工装有限接触、释放与停机的完整原始帧审计。最终连续候选采用对称平滑弹簧限力 0.64 N·m，九档均完成实测、1,672/1,672 个有界模型工况通过；完整 P+D+FF 的 0.8 N·m 硬门不变。K500、K750、K1000 高频目标为 50，与较早 K200/高频75 或 T7 不同。

**此前实际 contact26-008 已失败并完成停机：ABC 新鲜禁能，研究节点 PID 1378548 已关闭。** [实际记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-ordinaryK20-contact26-008/result.json)的 source 为 `bilateral_1ecb9e2659162b2`；当前累计 **132 次采集启动／112 份完成有限记录／141 次使能尝试**。此前约 1.057488 s 的 IDLE 就绪已通过，但本次有限协议未完成。

008 在 monitor 初始化后约 **0.9886 s** 达成一次 READY；CAP 准入采用 A 的 RELIABLE 回复与 B 的临时 BE 回复，两只临时读者均成功销毁。AB START 已接受，monitor 内部 ACTIVE 持续约 **0.200 s**，但 B 轴维护证据未闭合，未发出 `ACTIVE_OBSERVED`；parent 因此前置条件缺失而没有 BEGIN，也没有 C ENABLE 或 C GO。[完整启动诊断](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-CONTACT26-ACTUAL008-STARTUP-DIAGNOSTIC.json)保留 B queued 请求 659 与成功读回请求 668：相同 source／request／header 的回复在 monitor 比 recorder 晚约 **0.628／0.532 s** 才进入回调，均在 monitor 停机之后。它证明两个读者的处理时序不同，不唯一定位 DDS 原因，也没有证明 parent 的反馈订阅失效。

原 26 s GO 输入、正常 100 ms 中性段及 C-off 五秒观察均未运行，**完整协议 false、六指标为空**。008 原始帧前缀与双份完整禁能尾的独立审计仍在准备，不能预写通过。仅将 monitor A/B MotorReply 改为 BE256、C 保留 RELIABLE256 的新候选正在静态制作，**尚未测试**；原源／请求／操作号、RID32、禁能与 owner 门，以及启动、力矩、时限和尾段要求不变。

诊断 SHA-256：`9d2f73cc8e701f57fe0f7b314486084a125ac3957218f3d3ba6a981431715257`。请求 659 的精确 header 为 `1794992501288021174` ns，请求 668 为 `1794992501390674260` ns；monitor 的内部 ACTIVE／STOP 时刻分别为 `3052950.856875245／3052951.056956675`，parent 随后于 `3052951.057714007` 记录终止。

此前 contact26-007 仅 IDLE 启动，十秒内始终未形成反馈对，节点已关闭。[失败记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-ordinaryK20-contact26-007/FAILURE.json)及[准备诊断](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-ordinaryK20-contact26-007/READINESS-DIAGNOSTIC.json)保留 `paired=false`；GetParameters 的调用条件未满足，因此请求没有发送。没有实际试验、START、ENABLE 或目标发布。A 反馈约在节点启动后 9.17 s 首次出现旧帧警告，不能据此唯一定位传输或处理延迟原因。

随后仅 ordinary 研究分支的 A/B MotorFeedback 订阅由 RELIABLE256 改为 BE256；T7/default 仍为 RELIABLE256，状态、回复、命令及控制数学均原样。[新软件汇总](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-ORDINARY-K20-NODE-SOFTWARE-CONCLUSION002.json)确认原 11 项私域检查及 3 项端点检查通过。[保存端点证据](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-feedback-qos-private001/RESULT.json)确认各分支的 reliability 和 VOLATILE；三例的 history/depth 实际均为 `UNKNOWN/0`，仍记未观测，KEEP_LAST256 的请求由源码闭包证明。研究节点原本允许反馈计数跳号，失鲜进入原降级／NEUTRAL 路径，可保留使能；这不是新增“漏一帧立即 STOP”。独立监视器保护仍须单独成立，软件和一次 IDLE 就绪不证明所有实际延迟已修复。

**此前实际 contact26-006：六秒禁能准备期限到期，未 READY、未创建 producer，也没有 ENABLE。** ROOT 已关闭 PID 1374939 及旧研究节点、确认 ABC 禁能；累计 **131 次采集启动／112 份完成有限记录／139 次使能尝试**。[独立保存审计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-prestart-audit006/AUDIT.json)通过无驱动及 parent／monitor 两份完整 raw／typed 两秒禁能尾，**完整协议 false、六指标为空**。原 READY 期限失败和 coverage 清理异常保留，不能把审计通过写成试次完成。

006 的 A CAP 请求 1345 对应回复在 recorder 的 BE4096 回调时间为 3050048.281048 s，在 monitor 的 RELIABLE256 回调时间为 3050053.193656 s；这是同一回复在两个读者中的处理差异，不是驱动未生成回复的证据。临时 BE CAP 读者随后通过两项纯检查，并用于上述 008；它未替代 RID32 维护回复证据。

[八秒双 raw 读者对照](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-REPLY-DELIVERY-OBSERVER-REVIEW001.json)已完成，两路深度均为 4096，收到八对完全相同的 CDR；CAP 实际为 **2752 字节、49 个寄存器描述**，不能把展开的 JSON 大小当成传输负载。RELIABLE／BE 的 ROS 源年龄分别为 .164–.840／.225–.942 ms，小拓扑未复现五秒延迟，仍不能证明大包、分片或唯一 DDS 原因。新观察进程自身的发现流量端口 7440（inode 31440472）在订阅建立后已有 50 次丢弃，八秒后仍为 50；用户数据端口 7441 为零。namespace 的 UdpRcvbufErrors 同时增加 50，但全局计数不能单独归因到该进程。

随后[单次接收缓冲区对照](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-REPLY-RECEIVEBUFFER-REVIEW001.json)只给新观察进程设置 `receiveBufferSize=212992`：四个 FastDDS socket 实测 `SO_RCVBUF=425984` 字节，额外 UDP 发送 socket 为 212992 字节。扩容确实生效，但发现流量端口 7440 在订阅建立后仍已有 172 次丢弃，八秒后仍为 172，用户数据端口为零；namespace 错误增加 172 不能单独建立因果。八对 CAP 仍及时到达，RELIABLE／BE 最大源年龄为 .970／1.125 ms，标准错误为空。两次独立启动的丢弃数不构成扩容优劣比较，也未证明 006 延迟原因。旧 XML、环境和内核参数未改，新环境未选作实际试验；上述 008 仍使用原环境，没有据此追加网络参数扫描。

父程序在依赖回调安装后立即尝试 C 准备证明的修改，已通过[两项纯检查](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-preparation-guards001/RESULT.json)及[软件汇总](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-supervisor-software004/RESULT.json)，原 50 ms 门和使能／GO 双证明未放宽。006 停在 READY 之前，未进入使能后的验证，不能据本轮判断该修改的实际效果。

**此前实际 contact26-005：禁能准备通过，ABC 已使能，父程序在 C GO 前因准备超时停止。** [实际记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-ordinaryK20-contact26-005/result.json)显示一次 READY 在 monitor 初始化后 5.6419 s 达成，随后 AB START／ACTIVE、C ENABLE／ARM 已发生；父程序的 C 准备仍在原 50 ms 门过期。独立监视器在 C ENABLE 后约 20.55 ms 已确认准备，随后收到 ParentABORT。两者观察不同，尚不能唯一归因。**C GO 没有开始，不是无驱动试次，也未执行 26 s 波形。** 该轮计数为 **130／112／139**，PID 1373345 已关闭。

005 的[独立保存审计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-enabled-before-go-audit005/AUDIT.json)已通过：启动及 ARM 的 MIT 来源、完整 P+D+FF 估计、相对原点运动记录，以及 parent／monitor 两份完整 raw／typed 两秒禁能尾均保留检查。启动 ENABLE 清零帧与终止 NEUTRAL 分别核验；审计没有虚构 C START，也没有补短窗评分。**完整协议 false、六指标为空**，没有接触释放或平顺通过结论。

此前 contact26-003 在使能前失败，[记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-ordinaryK20-contact26-003/result.json)中没有 PROBE、START、ENABLE 或 monitor READY；[独立保存审计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-prestart-audit003/AUDIT.json)通过无驱动及两份完整 raw／typed 两秒禁能尾，原 Fixed deadline 失败及 coverage 清理异常保留。该轮计数为 129／112／136。contact26-002 和 004 仅作 IDLE 启动与清理，没有运动调用。

003 的 BEST_EFFORT 反馈已新鲜且没有初始 stale-discard，但 A 的 CAP 能力回复约在 monitor boot+3.855 s 才进入监视器回调，晚于 boot+2.826 s 的 ABORT；同一回复在 recorder 中及时收到。见[监视器保存记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-ordinaryK20-contact26-003/monitor-result.json)。这区分了反馈通道与能力回复通道，不能宣称通信已经解决，也不能唯一归因于 executor 或 DDS。

三次只读 observer 各运行八秒：[global](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/monitor-subscription-observer-global001/RESULT.json) 的 B 首回调／源年龄约 1.270／1.254 s；[persistent](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/monitor-subscription-observer-persistent001/RESULT.json) 的 B 为 1.923／1.908 s、C 为 1.276／1.260 s；仅将 MotorFeedback 改为 BE4096 的 [global 对照](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/monitor-subscription-observer-be001/RESULT.json)中 ABC 首回调约 19 ms，最大源年龄 4.62／4.76／5.89 ms，3993／3992／3992 条反馈没有计数缺口、重复或倒退。这是单次禁能诊断，不是完整启动或运动资格。

随后 contact003 只采用 monitor MotorFeedback 的 BE4096 订阅改动，记录器保持原 QoS：反馈为 BE4096，target 和原始 CAN 流为 RELIABLE；原每帧门和 ARM 后连续计数检查保持。两项[修正版纯检查](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-feedback-guards002/RESULT.json)通过，覆盖缺帧／回退停止及 compact 原 100 ms 与 native80 原 20 ms 边界；[首版失败](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-feedback-guards001/RESULT.json)因夹具仍指旧计划，被真实构造校验拒绝，修正仅换为 contact004 计划引用。ARM 前仍按当前新鲜状态准入，不保证见到所有更早的瞬态过温帧。

005 使用的启动合同已通过[三项纯检查](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-warmup-guards001/RESULT.json)及[软件汇总](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-supervisor-software003/RESULT.json)：固定 6 s 禁能准备期限，以一次 READY 确立 trial_boot，保留 32／35／40 s 运动相关预算，另从 monitor 初始化时钟设置 46 s 证据／尾段上限。recorder 仍为 60 s，并在 ARM 前要求留足原完整试次与 7 s 收尾余量；这些协作检查不保证 ROS 调用或 OS 退出耗时。实际只通过了本次禁能准备，随后的 C 准备仍失败，不能据软件或 READY 通过宣称全流程合格。

此前 contact26-001 因 monitor 未 READY 而在使能前失败，B 反馈约旧 2.66 s，A/C 已新鲜；[独立审计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-prestart-audit001/AUDIT.json)已确认无驱动与双完整两秒尾。该轮计数为 128／112／136，原失败和清理异常保留。

**此前实际 005（2026-11-18）：启动后 3.229106 s 因 parent 的 native80 反馈超过原 20 ms 新鲜度门而停止。** monitor 记录的是随后收到的 ParentABORT，原速度、行程和力矩峰值门未触发。[独立保存审计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-c26-actual-audit005/AUDIT.json)通过原始来源及 parent／monitor 两份完整两秒 ABC 禁能尾检查；26 s 输入、正常 100 ms 中性段及 C-off 后 5 s ACTIVE 未完成，**完整协议 false、六指标为空**。ROOT 已确认 ABC 禁能、旧 001–005 研究节点关闭，累计 **127 次采集启动／112 份完成有限记录／136 次使能尝试**。生产 b38 未改，运动、接触释放和高 K 目标仍未验收。

此前实际 002 已执行普通 K20 联合加载，但在 C 输入开始后 25.3765065 s 因监视器报告 native80 反馈失鲜而中止，未完成 26 s 输入、正常 100 ms 中性段及 C-off 后 5 s ACTIVE。在线与独立保存审计均确认两份完整两秒 ABC 禁能尾；保存证据审计通过，完整协议仍为 false，六指标为空。首次审计的捕获边界失败及修正均保留，没有接触释放通过结论。该轮结束时 ROOT 已确认 ABC 新鲜禁能，001／002 两个隔离节点均已关闭，计数为 124／112／133；最新状态以页首 contact26-008 段为准。

模型和软件结果没有解决或验收 K500／K1000 的硬接触振荡。此前原 ±102 码输入的四个原摩擦模型中 B 全程未动；四个 A/C 零摩擦模型有 B 运动及上端接触，撤去 C 轴驱动后却没有脱离挡板。后续加载／反坡输入另作模型选择，不能把条件模型中的接触见证或数值指标当作实际材料、实际间隙相位及规定运动速度、方向、重复次数的验收。

<a id="ordinary005-native-stale"></a>

## 005 启动、失鲜停止与保存时序

提前并行准备 producer 后，[005 实际记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-ordinaryK20-C26-005/result.json)已进入普通 K20 联合加载。parent 在 C 输入后 3.229106 s 首次判定 native80 失鲜；独立审计按稍后的 monitor STOP fence 记录前缀 3.229299746 s，两者不是同一时钟终点。来源撤回及两份完整禁能尾均保留，parent／monitor 独立尾长为 2.000169308／2.000044759 s；这证明保存的禁能反馈窗口，不证明机械瞬时停止。

[固定时窗诊断](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-c26-native-timing005/RESULT.json)及[时序图](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-c26-native-timing005/native-callback-timeline.svg)保留首失鲜检查前后各 60 ms 的原始采集与各消息处理时钟。它支持来源继续而 recorder 处理延后的事实；recorder 后到的消息不能证明 parent DDS 当时已有待处理消息，也不能唯一归因于 GC、磁盘、调度或 DDS。B81 是独立输出传感器，不属于这次 A/C native80 新鲜度门。原 20 ms／50 ms、.5 rad/s／.05 rad／.8 Nm 限值及完整尾段均未放宽。

005 的[软件汇总](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-c26-supervisor-software005/RESULT.json)绑定并行启动后的源码、四项原合同检查及既有缓存／快照检查。软件与私域检查支持这些接口和有限时序条件，005 实际仍未完成完整协议；它们不构成完整真机或接触释放资格。

<a id="ordinary-contact26-models"></a>

## 负向加载与反坡离端：单独选定的条件模型

005 后的 [readonly004](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ac-position-readonly004/RESULT.json)提供新入口 A=8.957010269165039、B=−328.9954623384335、C=5.219122886657715 rad。AC 初始相位仍显式假设为中心零相位，未从实际记录辨识；上端 200／20000 Nm/rad 是替代材料模型。以下是模型结果；随后选定的 plan004 有限实际响应采集在准备阶段失败，未执行波形，原定范围也不是平顺验收。

保持普通 K20 及 C 的 P46431／V2047／Kp82／Kd32 编码，FF 在 0、1、7、8、20、21、26 s 的相对码依次为 0、0、−153、−153、正峰、正峰、0。负坡先加载，反坡在 C 仍使能时离端；先有连续 640 个 32 kHz 接触步、再反向脱离，且完整 GO+[21,26) 几何离端才满足新见证。原 C-off 后五秒窗口另行保留。FF 绝对上限 .75 Nm，完整 native 力矩 .8 Nm、速度 .5 rad/s、初点行程 .05 rad、停止尾及原六指标均不变。

| 固定候选 | 有限协议及原门限 | 接触／离端见证 |
| --- | --- | --- |
| [001，正峰 +108](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-results001/MODELS-COMPLETE.json) | 八例通过 | 八例接触；四个原摩擦例未反向脱离，四个零 A/C 摩擦例完整离端窗通过 |
| [002，正峰 +153](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-results002/MODELS-COMPLETE.json) | 四个原摩擦例通过；四个零摩擦例 C 正向行程越 .05 rad | 原摩擦四例完整离端窗通过；零摩擦四例已脱离，但约 19.6144 s 停止，没有完整评分窗 |
| [003，正峰 +130](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-results003/MODELS-COMPLETE.json) | 八例通过 | 七例完整离端窗通过，J1／原摩擦／硬端仍未脱离 |
| [004，正峰 +134](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-results004/MODELS-COMPLETE.json) | 八例通过；独立保存审计通过 | 八例接触、反向脱离及完整离端窗通过模型见证；四个零摩擦例的离端窗 PP 仍超门 |

002 的首个越限发生在 C 仍使能、FF 正向上升时，方向是远离上端；后续禁能滑行的更大 A/C 行程属于保留尾段，不能倒置为首次停止原因。003 的零摩擦 C 最大真行程约 .0465354 rad，原摩擦硬端剩余的未脱离案例促成 +134 这个单一新候选。004 的零摩擦 C 最大真行程为 .0484598483 rad，距 .05 rad 界约 1.54 mrad，门限未放宽；这不是对未建模条件的安全余量保证。

两项[波形／见证纯检查](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-pure001/RESULT.json)通过；各候选保留一个旧 T7 八文件逐字节回归。001 的[独立保存审计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-saved-check-results001/CHECK.json)已通过，但四个零摩擦案例的 GO+[21,26) 去趋势相对 PP 超过原 3 mrad 门，不能把完整离端写成六指标通过；其 C-off 五秒窗均通过原六指标。004 的[独立保存审计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-saved-check-results004/CHECK.json)也已通过：四个原摩擦例的两个固定窗均满足六指标，四个零摩擦例的 C-off 窗通过，但离端窗相对 PP 为 3.750531–3.797214 mrad，仍超原 3 mrad 门。该窗其它五项通过，不能覆盖 PP 失败。

002 的[首次独立审计失败](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-saved-check-results002/CHECK.json)保留。[修正版审计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-saved-check-results002-v3/CHECK.json)已通过：同一交付 tick 内，C neutral 的 status1 在 C FD 的 status0 之前，全批次反馈处理后才建立禁能尾；修正用保存 RX 行次序表达该边界，仍拒绝 FD 后同 tick 或更晚的 status1，未缩短或放宽两秒尾。[两项事件边界检查](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-saved-check-execution002-v3/BOUNDARY.json)通过。四个零摩擦例仍是有限协议 false、两个固定评分窗为空，行程失败没有改写。

003 的[独立保存审计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-saved-check-results003/CHECK.json)也已通过：四个零摩擦例仍在 GO+[21,26) 的 PP 项失败，C-off 窗通过。模型返回码、接触见证与六指标分别报告；保存的 2 kHz 真值只能支持已保存采样点，不能冒称独立重建全部 32 kHz 接触过程。

contact26-005 实际停止后的 readonly005 初值为 A=8.956933975219727、B=−328.9954623384335、C=5.218448638916016 rad。只更新该初值及引用、保留 plan004 的模型005已完成一个旧 T7 字节回归和八个新初值案例：[独立保存审计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-saved-check-results005/CHECK.json)及[ROOT 评审](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-ORDINARY-K20-CONTACT26-MODEL-REVIEW002.json)确认八例有限门、原始记录及条件接触后完整离端见证通过。四个零摩擦例的 GO+[21,26) PP 仍超门，八例 C-off 五秒窗满足原六项。最大 C 真行程 **.0491428243 rad**，更接近原 .05 rad 界；中心相位仍是假设，不能据模型宣称实际余量或平顺合格。下图仍为原 readonly004 的四候选比较，未替换为新初值曲线。

![四个 contact26 模型候选的 J1 硬端对照](assets/ac-reconnected-20261117/contact26-four-candidates.png)

左列为原 A/C 摩擦，右列为零 A/C 摩擦；三行依次为 B 真位移、C 真位移和保持的解码前馈，统一以实际模型 GO 请求 0.100 s 为时间零点。灰线是各例禁能尾，002 越限后的滑行不是控制时段；这些保存诊断不代表真机或平顺验收。可独立导出 [SVG](assets/ac-reconnected-20261117/contact26-four-candidates.svg)／[PDF](assets/ac-reconnected-20261117/contact26-four-candidates.pdf)，[生成记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact26-comparison-plot002/RESULT.json)绑定全部输入及图文件。

<a id="ordinary004-prestart"></a>

## 004 准备期限与后续启动修复

[004 失败记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-ordinaryK20-C26-004/result.json)停在 producer READY 之前：monitor 于 boot+2.009617 s READY，全局 boot+3 s 到期时尚无 PROBE、目标或 ENABLE，未走到 003 的 C_DISCOVERY 等待。因此它不能判断该等待调整是否有效。[004 独立审计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-c26-prestart-audit004/AUDIT.json)通过无驱动及双两秒尾检查；该轮累计 126／112／133。v6 的[两项时序检查及四项原合同回归](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-c26-discovery-wait-software002/RESULT.json)通过，[软件汇总](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-c26-supervisor-software004/RESULT.json)保留其范围；v5 假数据夹具缺三字段的[首次失败](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-c26-discovery-wait-software001/TEMPORAL.stderr.log)没有删除。软件检查不证明实际调度资格。

随后 005 已采用更早并行的 producer 发现准备，原准入和期限保持，并成功开始输入；运动中的失鲜问题另见上节。[负向加载／反坡离端输入草稿](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact-input-preparation-v1/METHOD.md)在 004 时尚未选择；后续只作模型选择，使用 005 后 fresh readonly004 锚点，不属于实际 004／005 的原 C26 波形。

<a id="ordinary003-preparation"></a>

## 003 新入口模型、软件验证与启动前失败

actual002 改变了 A/C 位置，已另做 native003 只读查询。selection003 使用 A=8.957468032836914、B=−328.9954623384335、C=5.208899021148682 rad；原 C26 波形、控制律、物理参数和门限保持。模型源码 v2／results002 的一个旧案例八文件回归及八个新入口案例均通过，未重复运行旧纯检查；独立保存审计与原六指标八例均通过。最大模型真速度／行程／力矩为 0.332122 rad/s／0.043101 rad／0.379279 Nm，最大相对 RMS／最强 4 Hz RMS／去趋势 PP 为 0.034479／0.020115／0.383366 mrad。仍是四个原摩擦例 B 不动、四个 A/C 零摩擦例接触后未脱离，不增加真实接触或运动资格。见 [CHECK](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-c26-saved-check-results002/CHECK.json)（`6c2cc16c…`）和 [ROOT 评审](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-ORDINARY-K20-C26-MODEL-REVIEW002.json)（`916d2944…`）。下文原模型表和图保留 selection002 旧入口结果。

监视器 freshness 缓存的三项纯检查通过；按 recorder 时钟投影的 276190 次判断与旧版完全相同，单次旧／新进程 CPU 为 2.84849／1.99841 s。这只是依赖字段投影与该次 CPU 记录，不重建实际 monitor 调度，也不证明 002 失鲜原因已修复。native 失鲜快照的两项纯检查及最终四项 C26 回归通过，失鲜时保存已安装消息和检查时刻，原 20 ms 门不变。见 [缓存结果](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-c26-freshness-cache001/RESULT.json)、[native 快照检查](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/native-stale-snapshot-software001/RESULT.json)和 [最终四项回归](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-c26-final-contract-software001/RESULT.json)。

003 研究节点曾单独以 IDLE 启动，source `bilateral_1d800f625f13ec03`、PID 1364678；[IDLE 读回](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-ordinaryK20-C26-003/RESULT.json) SHA256 `ef9e70eae6be30057c2b5032fedb0c61842020a62d461da23cf3b05fa14fb019`。随后采集在 C_DISCOVERY 准备阶段失败，未进入实际运动，**该节点已关闭、ABC 禁能**。[实际 parent 失败结果](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-ordinaryK20-C26-003/result.json) SHA256 `f3290cd5019f4586f11b97ed2169c143cbb0ba679d942a0c2bc7f1365a357cba`。独立保存审计 SHA256 `76d260a5dea06bcaaa3486fe4c64d142b2e2ce07a406992d039c730e3e888b98` 已完成，无驱动证据和两份 raw／typed 两秒禁能尾均通过，检查失败集合为空；完整协议和运动／接触资格仍为 false，六指标及评分窗口为空。准备失败的具体原因仍在诊断，不能把 PROBE／CHECK 已存在当作 monitor 联合资格通过。另存的[负向加载／反向卸载单一波形建议](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-contact-input-proposal-v1/METHOD.md)在实际 003 时尚未选择；之后另作上述模型研究，不属于该次原 C26 计划。

## 控制与输入

A/B 使用直接差模弹簧 K=20 Nm/rad、耦合阻尼 Dc=0、本地阻尼 Dl=1 Nm·s/rad，原生 P0/D1、速度请求 0；无弹簧频率整形、Maxwell 支路、avg2、摩擦或速度助力，nearest FF 关闭。控制频率 500 Hz，物理步长 1/32000 s。请求中的零速度和零前馈仍需经过原协议编码，不能视为设备上的精确零值。

C 沿用此前 AC 真机试验的固定 26 秒缓慢往返输入：原生 P/Kd 编码 82/32，位置编码 46431，前馈相对中点最大 ±102 码。**本轮 A 不使用旧 AC 试验中的本地 P 位置保持。** C 撤去来源后保留 100 ms 中性 MIT 阶段，再禁能；收到匹配的 C 禁能反馈后，A/B 保持 ACTIVE 五秒，最后禁能 A/B，并从新鲜 ABC 全禁能证明起保留完整两秒记录。

八个条件是 A/C 惯量 J1/J4 × 原摩擦/A-C 零摩擦 × 上端挡板刚度 200/20000 Nm/rad。B 摩擦保留原值，AC 间隙相位取既有条件模型的中心值，没有重新拟合。两个上端刚度是同一位置的替代模型，**不是已经测试过真实挡板的两面**。

B 初始绝对位置使用当时的新鲜禁能记录 −328.9954623384335 rad，距旧上端候选位置约 4.196 mrad；没有把 B 人为移到模型挡板上。A/C 原生位置锚点沿用独立只读查询，并核对期间位置未变。selection001 因旧 B 初值被 selection002 替代，前者从未执行。

## 完整流程与运动范围

四项新增纯软件检查通过；一个旧 T7 完整案例的六份数据和 stdout/stderr 共八份原始输出逐字节回归通过；八个新模型各执行一次，无自动重试或扩大参数搜索。独立保存数据审计再次核对输入树、原始控制帧、逐轴反馈、C 各阶段、FD 身份、五秒窗口和两秒尾段，没有重新运行物理模型。

八例均在 26.202 s 确认 C 禁能，31.202 s 请求 A/B 停止，31.204 s 建立新鲜 ABC 全禁能证明，33.204 s 完成记录。全程最大值如下，均保留原门限：

| 项目 | 八例最大值 | 门限 |
| --- | ---: | ---: |
| 模型真实速度 | 0.332897 rad/s | 0.5 rad/s |
| 模型从入口的最大位移 | 0.039390 rad | 0.05 rad |
| 模型真实电机力矩 | 0.353499 Nm | 0.8 Nm |
| 解码完整原生目标的力矩估计 | 0.353344 Nm | 0.8 Nm |
| 报告力矩 | 0.354090 Nm | 0.8 Nm |

32 kHz 真值峰和逐步停止门属于仿真器。独立审计核对原始反馈、保存的 2 kHz 真值和摘要一致性，没有把未保存的每个物理步独立重算。真机只能使用报告量和原生力矩估计，后者不是校准的轴端力矩。

![八个模型的 A/B/C 位移](assets/ac-reconnected-20261117/ordinary-k20-motion.png)

上图虚线竖线为 C 禁能确认，灰区为 A/B 停止后的记录；实线／虚线分别表示软／硬上端模型。曲线是相对入口的物理模型位移，C 与 A/B 的物理旋转符号不同。

原摩擦四例的 B 电机力矩峰约 0.0733–0.0781 Nm，低于保留的 B 静摩擦参数约 0.1220 Nm；B 不动与该模型一致。A/C 零摩擦四例的 B 最大入口位移约 22.89 mrad，在约 13.77 s 到达上端接触，接触持续至 A/B 停止。C 撤驱后仍可在联轴器间隙内运动，不能据 C 禁能直接宣称接触力已释放。

## 原五秒数值指标

从 C 新鲜禁能确认开始，固定取 2500 点、500 Hz 的共同接收时间网格，使用原 Welch 设置（1000 点窗、500 点重叠）及原指标。A、B、相对位置 3–80 Hz RMS 各 ≤0.5 mrad；相对位置任意连续 4 Hz 频带最大 RMS ≤0.3 mrad，25–38 Hz RMS ≤0.4 mrad，去趋势峰峰值 ≤3 mrad。没有缩短、平移窗口、补点或修改门限。

| A/C 惯量 | A/C 摩擦 | 上端刚度 | 相对 RMS 3–80 Hz / mrad | 最强 4 Hz RMS / mrad | 相对去趋势 PP / mrad | 六项 | 接触解释 |
| --- | --- | ---: | ---: | ---: | ---: | --- | --- |
| J1 | 原值 | 200 | <1e−8 | <1e−8 | <1e−8 | 全部满足 | 无 B 运动／接触 |
| J1 | 原值 | 20000 | <1e−8 | <1e−8 | <1e−8 | 全部满足 | 无 B 运动／接触 |
| J1 | A/C 零摩擦 | 200 | 0.002191 | 0.001197 | 0.381958 | 全部满足 | 接触，未脱离 |
| J1 | A/C 零摩擦 | 20000 | 0.001935 | 0.001056 | 0.381932 | 全部满足 | 接触，未脱离 |
| J4 | 原值 | 200 | <1e−8 | <1e−8 | <1e−8 | 全部满足 | 无 B 运动／接触 |
| J4 | 原值 | 20000 | <1e−8 | <1e−8 | <1e−8 | 全部满足 | 无 B 运动／接触 |
| J4 | A/C 零摩擦 | 200 | 0.025940 | 0.013363 | 0.382790 | 全部满足 | 接触，未脱离 |
| J4 | A/C 零摩擦 | 20000 | 0.027678 | 0.015680 | 0.383063 | 全部满足 | 接触，未脱离 |

四个原摩擦例的窗口内 compact 位置完全不变，表中极小非零数仅来自数值处理。四个 A/C 零摩擦例的 B compact 位置也不变，A 仅发生两次编码变化；数值平顺并不等于验证了持续运动。最大相对 RMS 为 0.027678 mrad，最强连续 4 Hz 频带 RMS 为 0.015680 mrad，去趋势 PP 为 0.383063 mrad。

![C 禁能后的完整五秒相对位置变化](assets/ac-reconnected-20261117/ordinary-k20-coff-window.png)

上图仅显示相对窗口首点的变化，原评分方法未改；约 0.3815 mrad 的短变化对应一个 compact 位置格，不能当作更高分辨率的真实轴端测量。

## 隔离节点与下一步

隔离节点明确选择 `ordinary_k20_dc0_dl1_v1`，启动、参数变更和 START 均校验固定配置。复用同一 accepted feedback 和真实 codec，在发送前检查 A/B 两侧完整原生力矩估计均不超过 0.8 Nm；任何一侧拒绝都走停止路径，不发送半对目标。core、Spring 和旧 T7 helper 保持原字节，普通路径的两个 T7 research flags 均为 false。

新节点在实际部署运行库环境中构建，随后在隔离 ROS domain 208、loopback 和假轴条件下执行一次检查：原八项回归及新增三项，共 11 项通过。新增检查覆盖错误配置在附着电机前被拒绝、直接 K20 共同时间输入与编码/来源/重启，以及 B 侧完整阻尼项单独超限时整对停止。它们是软件证据，没有使能真实电机。随后该节点在实际 ROS 域以 IDLE 启动，完整参数读回一致，source 为 `bilateral_9038a1311771b5c5`；该 IDLE 启动阶段只有 A/B 两次能力查询，没有 START、ENABLE 或目标发送。001 采集结束后，ROOT 已向这一个实例发送 SIGINT 并确认 PID 1359694 退出，节点不再运行。

002 使用同一已构建普通节点，重新以 IDLE 启动并读回，source 为 `bilateral_ba59779c4d257127`。它提供了有限加载／往返前缀，未提供规定的正常撤驱观察窗口；结束后 PID 1362263 已退出。生产 b38 仍为 K500/T.04/Dc.65 且处于空闲，三轴禁能。下一次动作仍须另行选择，本报告不代替实际准入或高 K 验收。

## 001 启动前失败与私域通信检查

`AB-ordinaryK20-C26-001` 使用冻结监督器；四项新增纯软件检查和绑定只读／dry 检查先行通过。实际 producer 发出 READY 和一次 PROBED seq1，driver 收到该目标并返回正确的“电机未确认使能”拒绝。recorder 的 `targets.jsonl` 却为空，没有发出 `C_TARGETS_READY`，联合准备条件未满足；parent 在 monitor boot+3 s 报 `Fixed prestart/start deadline expired`，随后 ABORT。没有 CHECK、控制器 START、C ENABLE／ARM／GO，也没有执行 26 秒计划。

独立保存审计的 `diagnostic_passed=true` 只表示这次**启动前无驱动诊断**通过；`full_trial_qualified`、`protocol_two_second_tail_qualified` 和运动／接触资格均为 false，没有六指标评分。原始证据如下：

| 证据 | A | B | C |
| --- | ---: | ---: | ---: |
| raw FC／MIT 帧 | 0／0 | 0／0 | 0／0 |
| raw FD 帧 | 213 | 213 | 209 |
| 完整 raw／typed 同采集匹配 | 4522 | 4522 | 4518 |
| 保存位置读数跨度 / rad | 0 | 0 | 0 |

位置跨度为零仅表示在这些记录的编码器分辨率下未变化，不能证明绝对机械静止或零轴端力矩。producer 日志中的未使能 PROBE 目标也不能当作已经发送到电机的 raw MIT。parent 和 monitor 的在线两秒尾窗均未起算，不能用后续 ROOT 的停止核对把它们改为通过。ROOT 另经 HTTP 向 ABC 提交禁能并取得新鲜终态；随后关闭上述研究节点，保存 timing trace 654 行、丢弃 0 行。该采集增加一次启动计数，不增加完成记录或使能尝试。

随后 ROOT 在隔离 domain 209 使用同一真实 producer，设置同进程四个订阅者（三个 RELIABLE、一个 BEST_EFFORT），只做一次 PROBE、观察两秒后 ABORT；四者都收到了同一 seq1。没有 ENABLE、ARM 或 GO，没有实体电机动作。这说明该简化通信条件下首目标可以送达；它未复现实际多进程和记录负载，**不是丢样根因证明，也不是修复验证**。当前不因这项检查放宽 boot+3 s 期限，不将 executor 或 QoS 推测写成已确定原因。

## 002：联合加载前缀与 native80 失鲜停止

随后 producer 增加显式 `--required-target-readers 4`，默认值仍为 3。新配置等待四个 target 读者，READY 保存各轴当时实际计数；延迟第四读者的隔离检查确认新配置等待后四者收到首目标。该修复针对已确认的读者数量缺口，不证明它是 001 丢样的唯一底层原因，也不把数量当作身份或交付证明。监督器仍需独立 PROBE／CHECK 来源回包和 recorder／monitor 准备证据。

实际 002 的 A/B 于 3036097.671085978 s 进入 ACTIVE，C 输入起点为 3036097.684563519 s。监视器于 3036123.061070039 s 报 `Active native80 feedback stale`，保留失败记录并立即走异常 ABC 停止。原 .5 rad/s、.05 rad 和 .8 Nm 观测门未触发；这不覆盖失鲜期间未知的设备状态，也不构成完整试次通过。producer 的 abort 来源撤回不能当作正常完成后的 100 ms 中性段。

独立保存审计的观测峰值如下，均为报告坐标／速度／力矩，不是物理真值或轴端力标定；与保存前缀诊断所得峰值一致：

| 轴 | 距入口最大报告位移 / mrad | 报告速度峰 / rad/s | 报告力矩峰 / Nm |
| --- | ---: | ---: | ---: |
| A | 4.959 | 0.085470 | 0.148962 |
| B | 0.381 | 0.085470 | 0.100122 |
| C | 12.589 | 0.231990 | 0.456654 |

按每个原始反馈包重建、在首次匹配禁能前的完整 P+D+FF 估计绝对峰为 A/B/C 0.144078／0.173382／0.454778 Nm。节点 timing trace 的 12691 对实际发送目标也逐对绑定 accepted feedback 与来源序号，发送前整对估计峰为 0.168498 Nm；这两种取样口径不同，都不是校准的轴端力矩。原始 FC 各轴 1 帧，MIT 为 12701／12703／12686 帧；异常停止产生的重复 FD 保留，没有当作正常单次 C 释放。

**B 的 3173 条有效 RID81 输出位置读数完全不变。** compact 坐标仅在入口附近 ±1 格变化，总跨度约 0.763 mrad；不能据此称 B 已真实移动或接触挡板。A/C 的变化说明有可见联动响应，但没有独立接触／脱离证据。禁能后的保存 native 位置约为 A=8.95723659、C=5.20847639 rad，已偏离旧入口约数 mrad，不能原样重绑下一次；两轴位置和近似保持也不能确定联轴器间隙相位。

![实际 002 的部分加载响应与停止](assets/ac-reconnected-20261117/ordinary-k20-actual002-response.png)

上图来自保存的实际 002 数据，与前面的模型图分开。竖线标出提前停止；图中的两种 B 位置通道不能互相代替。ROOT 已查看原图；可下载 [SVG](assets/ac-reconnected-20261117/ordinary-k20-actual002-response.svg) 或 [PDF](assets/ac-reconnected-20261117/ordinary-k20-actual002-response.pdf)。没有平移、补齐或缩短原五秒窗口来生成分数。

在线 parent／monitor 的禁能尾分别为 2.000192234／2.000002025 s，独立 raw／typed 审计分别复核通过，三轴各 1000／1001／1000 个尾窗样本，最大间隔约 3.890／3.999／4.950 ms，小于原 20 ms 界。末次 ROOT 另行确认 ABC 新鲜禁能，研究节点关闭后 timing trace 保存 38989 行、丢弃 0 行。

**首次独立保存审计仍保留为失败：** parent 在回收 recorder 后继续接收反馈，最后 A/B/C 收据约在 3036126.300 s，而 recorder 已于 3036126.104114398 s 结束。原两秒尾终点约 3036125.672 s，在捕获内。v2 只把这三条更晚收据明确标为 `outside_capture_unverified`，不用于证明尾窗终点；各自原始首次禁能匹配、完整 raw／typed 两秒括点、≤20 ms 间隔及捕获内无晚到 MIT 均重新独立检查通过。`completed`、`audit_passed`、`ABC_stop_tail_qualified` 为 true，`finite_protocol_qualified` 为 false，检查失败集合为空。

按实际停止时刻截取的观测前缀含 A80／B81／C80 有效样本 3171／3173／3163 条，最大 RX 间隔约 12.590／14.015／13.955 ms，满足原 125 Hz、95% 和 20 ms 的前缀质量条件。固定七阶段中的前六段均满足覆盖，第七段 21–26 s 因提前停止而不完整，保持不合格；前缀质量不能替代完整阶段。A80 的一条 STOP-retired 事务保留原始生命周期，不计入有效覆盖。C80 在 recorder 中有四条回调年龄超过 20 ms 的记录，峰值 22.261 ms，但这不是 monitor 在触发时的回调证据。

保存 recorder 的 native80 收到时间不能重建 monitor 当时已安装的最新消息。当前记录不足以唯一判定失鲜来自采样、传输、回调调度还是校验安装路径；不把 recorder 看见更新消息当作 monitor 必然也看见。缺少完整 26 s／100 ms／5 s 协议，固定六指标保持空值，不使用较短前缀替代。

## 证据入口

- [002 实际 parent 结果](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-ordinaryK20-C26-002/result.json)，SHA256 `e4eb38d17db1023ae786f943e4b62a2936a17a5eb627b623b9bedf53ef0ec265`；partial／native80 stale。
- [002 保存响应与 native 诊断](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-c26-partial-diagnostic002/DIAGNOSTIC.json)，SHA256 `dfe4716011f79c52d5304a1b7c047b5f828aa884bd5e304f62b675d088596903`；仅诊断，不是完整协议或失鲜唯一原因证明。
- [002 首次独立审计失败](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-c26-actual-audit002/AUDIT.json)，SHA256 `ee83a52aaed64388b904252442e55b9d066c0da190bf5c12e77e1aec23155cee`；三个 recorder 范围外的 parent latest 未匹配，未检查完后续项目。
- [002 捕获边界修正版独立审计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-c26-actual-audit003/AUDIT.json)，SHA256 `a38ce3522b17f7d07355a072ddfd18391e6b72d4c2f1c03ec4ba54b2f0db847b`；保存证据与双两秒尾通过，完整协议 false、六指标空值。
- [002 捕获边界修正版方法](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-c26-actual-audit-preparation-v2/METHOD.md)，SHA256 `d8eb5ac382e129c2fc7ebf8ea13c69226083daada4cff0e897389c36f0dc2770`；仅捕获范围修正，原时长／门限不变。
- [002 ROOT 最终新鲜禁能记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/local-inputs/AB-ordinaryK20-C26-002/AFTER-ACTUAL.json)，SHA256 `81a56ef2e185698cd732800288cad423c3510f6a17a72e99667016856c95d5bc`。

- [001 启动前无驱动独立审计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-c26-prestart-audit001/AUDIT.json)，SHA256 `706b0b79bf83f6a368a9d24bd56683c982ecebeb7a9100a92619d848a31ab041`；诊断通过，完整试次及两秒尾窗未通过。
- [ROOT 最终新鲜禁能记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/local-inputs/AB-ordinaryK20-C26-001/AFTER-ACTUAL.json)，SHA256 `58880a8d16d6e6d02852d4b8fce35f8ee540d1051d5952edc7de7e830d263c80`。
- [隔离 domain 209 通信检查](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-c26-transport-private001/DIAGNOSTIC.json)，SHA256 `fd0e0c5e02fd645ad6b00db2dc9aaba41b4e1856cd8e5bd80ec83fc33b294f99`；未复现实际多进程及负载。
- [固定模型选择](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-ORDINARY-K20-C-P82D32-26-MODEL-SELECTION002.json)，SHA256 `e250307480d64e3645a1f9e9b75c1e0a4e380542f9a85bdbfe56cee01abca2e4`。
- [模型最终结果](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/native-ordinary-k20-cp82d32-26-results001/FINAL.json)，SHA256 `04c3f05984ef389f53796bc526255613e15bd6af91a089d9c54a09fb00b5c979`。
- [完整独立数据核验和评分](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-c26-saved-check-results001/CHECK.json)，SHA256 `6002366da0d6cf0d073c32a5865d5b5b4110c787adc8c91d3d56a9a1975de6be`。
- [ROOT 模型评审](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-ORDINARY-K20-C26-MODEL-REVIEW001.json)，SHA256 `ffe9dd8ccc12714bf2beb4240026e3a602884e3eafba712f9dc25057e635b274`。
- [节点软件检查](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-research-node-build001/RESULT.json)，SHA256 `22f3a8ca3987828a134363013fc2b8856dce56efc65df526a0f8889fb2e46641`。
- [图表来源](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ordinary-k20-c26-figures002/SOURCES.json)，SHA256 `d207d8e155f25b5741d9cbc1f3965001c40418cd9eb4bd4d3c7cfb2d26c7e6ad`。
