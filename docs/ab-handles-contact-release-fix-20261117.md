# A/B 手柄硬接触减力振荡：仿真复现与修复方案验证

2026-11-17。

**当前工装已更新：A/C 重新机械连接，B 新增双面挡板，一面刚性、一面厚硅胶，可转动近一圈。** 用户已清空现场并授权在该设置下持续分阶段全自动测试，见[新工装与授权记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/USER-GEOMETRY-AND-AUTOMATIC-AUTHORIZATION-001.json)。精确止挡角度、两面方向对应及硅胶特性尚未测定。旧 AC 断开的 manual60 准备已被取代，下面的 trial007 与其他旧结果保留为历史，不能视为新工装资格。

**新工装已完成 B-local001 上端重复加载及 C-lowd001 低D小扰动，两次均为4s有限实测，记录、停止检查及独立三轴禁能复核通过。** B前两轮净31格探边不确定，随后净51格得到下／上端加载平台候选，跨度 **5.687419rad**；本次两档平台可重复，但分辨率不足以拟合材料刚度。C只读核对40Hz，实际ARM等待约 **2.189ms**、host观测约 **2.570ms**，A/C位移读数各仅一个compact编码格；只支持该小输入路径，不构成新联轴器辨识。累计 **115次采集启动、106份完成计划或有限记录、123次使能尝试**。生产仍为 **K500-only、Maxwell T=.04**，K1000正在隔离研究模型中验证；旧模型失败及有限动作结果均保留，真实硬接触仍未验收。完整收据和范围见[AC重连与B双面止挡报告](ac-reconnected-two-face-tests-20261117.md)。

**仿真能在“仍握柄、只减小施力”的假设工况下复现约 5 Hz 回摆。K500 慢整形加 Maxwell60/T.02、local D.2 和 nearest FF 的候选已通过真机有限自由脉冲，但接触仿真曾在 64 kHz 与负四分之一编码格相位下未达到释放振幅减半。随后只将 Maxwell 时间常数增至 .04 s，固定的 10 个接触案例和 8 个自由协议案例均通过原条件，两个边界案例的释放峰峰值从约 65 mrad 降至约 47 mrad。T.04 的第七次有限自由脉冲现已完成，在线及完整记录审计通过；真实硬接触仍未验收，旧手柄模型的定量适用性仍有限，不能宣称真实振荡已修复。**

**新工装的进一步模型检查未通过，不能据旧工装结果直接开启较大输入。** K范围实际源码的软件检查通过；9个K点接触模型35/36完成，当前初值24例敏感性17/24完成，失败分别发生在加载增长和卸载瞬态。四组因果对照均未完成协议；降低native D至0.5仍留下约59Hz加载振动。固定滤波主机阻尼候选随后在加载前0.342s触发保护，已关闭；C单80ms模型12/12、监督程序55项检查及唯一一次真机动作均完成，但A/C仍只有一格位移，辨识不足；继续精确采样分析，三轴禁能。见[新工装失败证据与后续设计](ac-reconnected-two-face-tests-20261117.md)。

新C禁能、AC保持连接、单B+.3Nm/20ms的模型已完成24/24及一例64kHz复核，真实监督流程正在准备。两档积分均通过这次有限协议，但部分滑行轨迹对步长敏感，不能据此宣称真实振荡已修复；[完整范围与图](ac-reconnected-two-face-tests-20261117.md#c禁能ac保持连接的b单脉冲)已记录。

本文保留加载同步、减力瞬态、余振和力矩约束的对照，以及失败方案和文献适用边界。原始人工记录、模型输入、实际源码与完整失败前缀均可回查。

**旧 AC 断开工装的 trial007 状态：T.04 四脉冲与五秒 ACTIVE 观察完整完成，A/B/C 已确认禁能，当时尚未开启人工接触会话。** 当时 PID1287927/start296370034，source `bilateral_b38c17e24969a0fc`，K500/r.025/τ.5、Maxwell60/T.04、Dc.65/local D.2、nearest FF 开启。与此前完整配置相比，唯一参数变化为 Maxwell T .02→.04；broker、A/B/C 驱动和连续坐标保留，C 不驱动，A/C 机械连接当时断开。见[第七次完成结论](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-TRIAL007-COMPLETED-CONCLUSION.json)及[本次结果与图](#t004-trial007)。该次后累计 **107 次采集启动、98 次完成计划或记录、115 次使能尝试**。`USER-CLEARANCE-002` 的有限范围已完成；新工装采用开头所列的新授权。

工装改变前，B 侧障碍摆位所需的接触／自由方向未能确定。旧人工 60 s 软件准备的 134 项纯检查通过，但首轮私域流程在约 9.940 s 正确触发质量保护并停止，未完成 60 s，也未进行机械接触试验；[方向观察与软件失败记录](#manual60-preparation)保留，该阶段真机仍禁能、计数不变。

此前 T.02 的第六次 A/B 双边自由脉冲已完整完成，在线监测和完整记录审计均通过；该结果仍只属于 T.02，见[旧部署收据](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/deployment-v1/runs/deploy001/result.json)及[第六次后的独立禁能复核](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-AFTER-REAL-006.json)。C 不参与该动作的驱动或控制计算，只作状态观察及终止禁能；trial007 使用独立的新现场确认，没有复用第六次的授权。

此前有限测试前用户已确认清空现场；[第一次有限测试尝试](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-TRIAL001-ABORT-CONCLUSION.json)在 READY/ARM/START 前因 C 反馈过期终止，四次扰动未发出，记录内 ENABLE 请求和 CAN ENABLE 均为零。原监视器未保留触发包，随后[独立只读诊断](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/readonly-monitor-startup001/RESULT.json)复现 C 新订阅首包年龄 1.046 s，506 条过期积压包后追平，A/B 最大年龄小于 4 ms；另一记录通道各轴反馈年龄均小于 20 ms。这支持订阅启动积压的解释，不能当作真实 CAN 传输或执行器延迟。

监视器 v4 仅在每轴首次新鲜反馈前丢弃合法过期包，READY 后原门限不变；39 项纯检查和只读入场检查通过。新组合的私域第 008 次预演遇到合成反馈间隔 21.718 ms，触发控制器原 20 ms 质量门并成功停止，保留为失败。此前第 005–007 次完整流程与这次异常停止的组合证据经明确复核后用于第二次有限尝试，不把 008 记作完整通过。

[第二次尝试](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-TRIAL002-ABORT-CONCLUSION.json)已到 START，但在正常读取 A/B 的 V_BW（RID32）时，监视器将总线维护占用判为故障而中止。保存数据确认只有两次只读查询，无寄存器写入、CAN ENABLE、MIT 目标或扰动；两级 STOP 和独立禁能复核均通过。第二次结束时累计 **102 次采集启动、96 次完成计划或记录、112 次使能尝试**；此次另有 1 次控制器 START 请求，但未观察到任何设备使能请求。随后监视器 v5 的 60 项纯检查、父程序 19 项纯检查、包含正常维护占用与释放的私域完整流程 009，以及真实只读 READY 检查均通过。私域确认维护释放早于 A/B ENABLE，C 无运动目标；它使用合成反馈，不是实体运动。

[第三次尝试](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-TRIAL003-ABORT-CONCLUSION.json)在 READY 后的 ARM 复查被拒绝，仍未提交 START。完整离线审计确认无 ENABLE/MIT/扰动，双层 STOP 及独立禁能复核通过，累计 **103 次采集启动、96 次完成计划或记录、112 次使能尝试**。B 的首次新鲜包年龄为 99.843 ms，READY 后约 0.301 ms 即进入 ARM 复查；这支持贴近原 100 ms 门限的时序竞争解释。但旧版未保存 ARM 精确缓存，不能唯一断言失败分支。v6 仅将 READY 加严为三轴紧凑反馈年龄均小于 20 ms，并补充拒绝时的缓存诊断；原 ARM、运动、停止与 100 ms 过期保护保留。68 项纯检查、父程序 19 项检查及真实只读反馈追平检查通过。

[第四次尝试](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-TRIAL004-ABORT-CONCLUSION.json)通过 READY、ARM 并接受 START，但在正常 V_BW100 只读结果返回时中止。驱动的 OPERATION_RESULT 默认 `operation_id=0`，监视器和旧假端点错误地假定它回显操作编号；正确关联是同源、同轴、同请求编号的 poll 指向原 READ。该次无 ENABLE/MIT/扰动，双层 STOP 通过。v7 修正后，76 项监视器纯检查、19 项父程序检查及修正假端点的[完整隔离流程 010](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-ZERO-OP-RESULT-VALIDATION-001.json)通过；旧私域通过不覆盖这处真实回复字段差异。

[第五次尝试](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-TRIAL005-ABORT-CONCLUSION.json)已发出 A/B 各一个 ENABLE，随后在正常的 B 输出编码器 RID81 只读观测帧上触发监视器停止。记录含七条启动零请求 MIT 帧，没有四个扰动，没有完整 ACTIVE 窗口；C 无 ENABLE/MIT/目标。独立[完整记录审计](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/hardware/trial005/OFFLINE-AUDIT-001.json)、双层 STOP 及三轴禁能复核通过，不能算运动或接触修复通过。驱动已有的位置观测需与 RID32 维护读取区分；同时，记录器收齐的请求/回复链未完整进入监视器证据，尚不能唯一归因于 DDS 发现、排队或调度。第五次结束时累计 **105 次采集启动、96 次完成计划或记录、113 次使能尝试**，第五次计一次 A/B 耦合使能尝试（两个轴各一帧）。下一步先补只读启动观察与协议分类验证。

[第六次测试完成](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-TRIAL006-COMPLETED-CONCLUSION.json)：先通过真实候选的被动 CAPABILITIES 请求/回复检查，正确区分 RID32 维护与 A80/B81 位置观测，然后执行四个 ±0.3 Nm、20 ms 扰动请求。完整 ACTIVE 为 7.080720 s，最后一次扰动服务回复＋20 ms 后保持 ACTIVE 观察 5 s；随后双层 STOP、独立三轴禁能复核通过。完整审计确认原运动边界、反馈覆盖、控制质量、目标来源和 CAN 字节兼容均通过，C 无 ENABLE/MIT/目标；详细幅值及图见[第10节](#10-候选双边自由脉冲已完成)。累计 **106 次采集启动、97 次完成计划或记录、114 次使能尝试**。这是小幅自由运动通过，硬接触与全 K 范围仍未验收。

## 1. 用户实际做了什么，记录证明了什么

用户已拆除 A/C 机械连接，恢复 A/B 手柄，要求亲自体验 K500 双边力控。随后报告：两侧分别硬接触后减力，均出现振荡；顺序是先 A、再 B。最新确认是 **“仍握着手柄，只减小施力”**，不是完全松手。此确认覆盖此前“卸载后手部阻抗为零”的假设，但没有给出握持阻抗或剩余施力的数值。后续文字中的“释放”应理解为减力过程，不能默认自由手柄、零人手力。

用户进一步确认两侧转轴均竖直，手柄在水平面内转动。理想安装下，重力对该竖直转轴不产生驱动力矩，因此不能用水平转轴的重力摆模型解释独立脉冲响应差异；装配倾斜、摩擦与历史状态仍未分离辨识。

实际设置为 S19 名义 K500、r=0.025、τ=0.5 s，即高频名义刚度 12.5 Nm/rad；Dc=0.65、本地 D=0.005，MIT P0/D1.305。摩擦补偿比例为零，实际补偿不执行，额外 B 黏性项未参与输出。它不是全频 K500，也不是独立测得的接触端刚度 500。

[原始人工报告](ab-handles-k500-contact-release-20261117.md) 保存了 144.159 s 连续记录，数据流完整性合格。选取的 48–52、59–62、82–87 s 窗口分别有 4.00、5.00、4.80 Hz 描述谱峰；后期所选相邻峰谷差总体由约 44.22 增至 246.05 mrad，但不是每个周期都严格增大。早期还存在其他频率成分，末段也有安静窗口，因此不能写成“全程固定 5 Hz 自激振荡”。

六次早期角差过零后，实际 CAN 前馈命令仍保留原方向约 57–86 ms，才首次改变符号；50 Hz 双边状态中的弹簧请求快照给出的相应时间是约 59–103 ms。前者是实际发送的 FF，后者是较低频快照，两者不能混用。这些时间均以离线重建角差过零为基准，**不是用户准确减力时刻、执行器延迟或真实轴力矩反向时间**。FF 不包含本地 D，报告力矩也不是独立机械力矩真值。

没有精确接触/减力/换侧标签，没有测得双手外力。某侧近静止只能提示可能受约束，不能作为接触真值。现有记录确认了振动和继续发送同向请求，不能独自分离人手激励、接触约束、执行动态与控制器供能各自的份额。

## 2. 原模型为何不足，新基线补了什么

原三电机场景保留 A/C 连接、C 驱动轨迹及相应机械参数，没有本轮双手柄的硬墙、施力后减力和持续握持条件。直接用其既有稳定/失败组合解释本次体感，会把不同机械场景混为一谈。新基线增加了 A/B 接触场景：C 不配置、不使能、不发送 MIT 目标，A/C 物理耦合关闭；一个轴接触单侧墙，另一个轴承受规定外力，随后减力。控制器仍只读其正常传感反馈，不读墙、施力曲线或模型真值来识别接触。

主基线保留 K500/r0.025/τ0.5、Dc0.65、本地 D0.005、摩擦补偿零和原执行/反馈动态。具体环境是假设，而非测量：墙刚度 20000、墙阻尼 2；手部驱动力幅值 3 或 6 Nm，0.5 s 开始、0.5 s 上升，3.0 s 开始用 20 ms 减力；手部阻尼取 0.15，减力后继续存在。主基线的剩余驱动力取零，只表示一个可复核的完全卸除主动驱动力端点，**不等于用户已证实剩余力为零**。后续敏感性条件应保留非零余力以及不同握持阻尼。

J1 沿用原有效 A/B 惯量；J4 将该惯量乘四，只是敏感性分支。新手柄的惯量尚未独立测得，J1 不是“已准确建模”，J4 也不是根据 5 Hz 反推出的拟合参数。握持目前只用黏性项近似，没有真实人的刚度、主动调整、神经反馈或随接触变化的阻抗。

[旧场景回归收据](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/regression001/ROOT-EQUALITY-001.json) 记录了指定旧场景的原版/扩展版四份输出逐字相同。这支持新增场景没有改变该条旧运行路径，不代表所有历史工况均已回归，更不验证新接触模型的物理准确性。

## 3. 已执行基线的结果与正确读法

以下只引用修正后的 [baseline001/analysis002/SUMMARY.json](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/baseline001/analysis002/SUMMARY.json)。13 个有限离线工况全部运行到 10 s；这只说明在该批描述性离线位置/速度边界内完成，不是原硬件风险门、同步或平顺性 PASS。包括 J1 在内的这些运动超过历史 0.8 rad/s 速度阈值，不能直接转成真机动作。

“墙 1/2”是模拟中被墙约束的 A/B 轴；它们不对应人工记录中的某个具体时间片段。表中的角差是模型真值、固定物理原点下的相对角差。

| 原整形、J1 工况 | 2–3 s 加载角差 RMS（mrad） | 3.02–4.02 s 角差峰峰值（mrad） | 该 1 s 窗描述峰（Hz） | 4.02–8.02 s 角差峰峰值（mrad） |
| --- | ---: | ---: | ---: | ---: |
| 墙 1，3 Nm | 6.10 | 134.78 | 5 | 6.11 |
| 墙 1，6 Nm | 14.72 | 278.54 | 5 | 6.78 |
| 墙 2，3 Nm | 5.60 | 125.44 | 5 | 8.03 |
| 墙 2，6 Nm | 12.33 | 269.57 | 5 | 8.45 |

这四例支持 **在所选墙、握持、惯量和减力时间假设下，约 5 Hz 回摆可以定性出现**。该谱峰来自只有 1 s 的瞬态窗，频点间距为 1 Hz；不是精确辨识的模态，也不是已证明持续存在的 5 Hz 极限环。J1 后段波动明显减小，不能说它已经解释了实测后期振幅增长。

这四例没有保存到 headroom/protocol 饱和行，仍出现明显回摆，说明在此模型中限幅不是产生回摆的必要条件。修正后的首个实际过零发生在约 3.012–3.013 s，仍处于规定的 20 ms 减力过渡内；过零前的名义已应用弹簧约为 3/6 Nm，之后约 42–44 ms 才首次反向。此处比较的是物理模型误差与采样的名义弹簧分量，不能与人工实际 FF 的 57–86 ms 合并，更不能把二者之差解释成执行器延迟。

较早 `analysis001` 的交叉时刻选择已由 ROOT 纠正。这里使用 `analysis002` 的“减力开始后的实际符号跨越”，不再引用旧交叉时间。谱峰和幅值也统一引用此版本，避免一份报告混用两个摘要。

| 对照 | 已保存的主要现象 | 对修复的含义 |
| --- | --- | --- |
| J4，原整形 | 减力窗描述峰分布 3–6 Hz；后续 4.02–8.02 s 峰峰值约 305–1617 mrad；native 总力矩估计峰值约 15.55–29.94 Nm | 对惯量假设敏感，且超出 10 Nm 原估计边界。不能为靠近某个实测波形而宣布 J4 是真实惯量。 |
| 直接 K500，墙 1/2，3 Nm | 后续峰峰值约 240.53/242.34 mrad，速度峰值约 14.40/14.98 rad/s，native 估计峰值约 26.43/25.64 Nm，并有大量限幅行 | **直接 K500 在这两个对照中失败。** 虽未中途退出，删除慢整形并没有得到平顺、预算内的修复；不能据此作真机替换。 |
| 直接 K12.5，墙 1/2，3 Nm | 加载角差 RMS 约 232.60/228.23 mrad；后续安静尾段仍有约 7.57/11.99 mrad 静态误差 | 安静以明显加载同步损失为代价；不能把高频刚度永久降到 12.5 当作实现 K500。 |

直接 K500 的若干窗最大谱峰落在搜索上界 30 Hz，应写成“2–30 Hz 搜索内峰值在上界”，不能认定真实振荡频率就是 30 Hz。直接 K12.5 的静止尾段峰峰值及速度为零，频谱程序返回的某个频点标签也没有振荡意义；减力初段仍有运动，不能称全轨迹无回摆。

J1/墙 1/3 Nm 另有一对 32/64 kHz 积分检查：减力窗峰峰值为 134.776/134.802 mrad，描述峰均为 5 Hz，速度峰值 2.60924/2.60826 rad/s。保存的全程逐点角差最大差为 0.00267449 rad。它支持该例主要回摆幅度不是只在一个积分步长下出现，但不是全部工况的收敛证明；这个逐点差对尾段小幅变化仍有意义，不能忽略或擅自归为某种已测相位误差。

## 4. 资料如何帮助解释原因和选择修复

资料的实际作用是给内部状态、可输出力矩和端口功建立共同约束，不是给本机借一个“被动”名称。原 S19 的慢态在误差反向、接触或减力时并不自动重置，且先更新状态、后缩放弹簧输出，没有按缩放回算。它可以保留同向余力，但这不是无界积分器，不能简单归结为传统积分饱和。

更深的一层来自当前结构本身。理想固定原点、无执行延迟/量化/限幅时，令 `e=(qA-oA)-(qB-oB)`、`u=FA=-FB`，原式为

`τ zdot+z=e`，`u=-K[r e+(1-r)z]`。

该支路向机构输出的机械功率为 `u edot`，不另乘二；流入控制器的功率为 `-u edot`。对应的速度阻抗 `Z(s)=-U(s)/(sE(s))` 满足

`Re Z(jω)=-K(1-r)τ/[1+(ωτ)²] < 0`。

它允许周期差模运动中该理想支路净供能；这不是负静态刚度，也不是整机必然失稳的证明。人手、摩擦、本地 D、时序及执行动态的实际净作用没有被这个式子测量。原样低通慢态即使处理了饱和回算，也未因此消除负实部。已有人工命令记录和新 J1 未限幅回摆，使这条结构性问题值得优先处理，而非只追查力矩顶格。

已实际读取正文的文献给出以下具体帮助；全文、页码、访问成功/失败记录见 [文献核验报告](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/research/CONTACT-RELEASE-LITERATURE-REVIEW-001.md)。

| 原始来源 | 对本轮的具体帮助 | 不能直接外推的部分 |
| --- | --- | --- |
| Hannaford、Ryu（2002），[Time-Domain Passivity Control](https://doi.org/10.1109/70.988969)，[公开全文](https://cim.mcgill.ca/~hayward/Teach/papers/Part-II/Hannaford-Ryu-02.pdf) | 按端口功累计能量，负余额时增加耗散；原文明确近零速所需耗散力可能超限，未偿能量必须保留。其装置的高刚度虚拟墙实验，以及底层 1 kHz、虚拟环境每 15 拍（15 ms）更新并保持力输出的实验，说明此思路有实际用途。 | 不能以 FF×报告速度冒充本机真实机械功；不能直接除以接近零的速度平方、清掉欠账，或承诺限幅后已完全耗散。 |
| Adams、Hannaford（1999），[Stable Haptic Interaction](https://doi.org/10.1109/70.768179)，[公开全文](https://cim.mcgill.ca/~hayward/Teach/papers/Part-II/Adams-Hannaford-99.pdf) | Virtual coupling 用有储能含义的弹簧/阻尼两端口隔开设备与虚拟环境；呈现刚度受 coupling 限制，柔顺性和稳定余量有真实交换。 | 单独把原低通状态命名为 proxy 不构成该结构；论文基准省略估速/柔性等因素，不能凭正 K/D 宣称本机稳定。 |
| Colgate、Schenkel（1994），[采样被动性原文](https://cim.mcgill.ca/~hayward/Teach/papers/Part-II/Colgate-Schenkel-94.pdf)；Roberts、Moore、Colgate（2024），[DOI](https://doi.org/10.1109/TRO.2024.3433869)、[公开全文](https://par.nsf.gov/servlets/purl/10533850) | 将实际采样、保持和离散差分纳入条件。特定虚拟墙的 `b>KT/2+B` 显示连续“被动弹簧”不自动等于采样实现被动。 | b 是真实黏性阻尼，不是 MIT 请求 D；这里不据该特例计算整机 K 上限，Tustin 也不是稳定性证书。 |
| Almasalmah 等（2025），[Passivity Filters](https://doi.org/10.1109/ICRA55743.2025.11128576)、[HAL 作者稿](https://hal.science/hal-05156618v1/file/ICRA25_3300_MS.pdf) | 500 Hz 双边实验在接触区域/阻抗变化中同时约束刚度变化率、参考运动和附加阻尼。说明不能只管 D 的耗散而忽略状态、参考改变带来的能量。 | 使用已知区域和独立测力，leader 期望刚度为零，非本机对称高 K。论文也报告阻尼脉冲/抖振和跟踪降级。 |
| Piccinelli、Muradore（2025），[Linearized Virtual Energy Tank](https://doi.org/10.1109/TRO.2025.3554447)、[公开全文](https://events.infovaya.com/uploads/documents/e3/06/206477-4844.pdf) | 有限初始能量、能量底限与禁止继续取能给出了清楚的耗尽行为；储能、tank 与通道须统一记账，线性近似也不得高估可用能量。 | 两台 Franka、专用内环和 MPC 的成功不能直接移植；200 J 等参数不是本机预算。tank 耗尽后必须改变性能，不能继续无条件承诺 DC500、HF12.5 和原同步。 |

CHAI3D 的[官方触觉渲染说明](https://www.chai3d.org/download/doc/html/chapter17-haptics.html)补充了可实现的 proxy 结构和设备最大呈现刚度限制，但其碰撞事件来自已知虚拟几何。它不能替本机生成真实接触标签。

这些原文支持两条明确约束：一是候选状态须有可说明的储能/耗散关系，二是有限力矩和能量不足时须报告刚度、余力或参考跟踪的降级。不能承诺任意工况同时保 DC500、HF12.5、零初始能量且不增加耗能；也不应为回避这个取舍而无限扩展参数扫描。

## 5. 候选评估应保持的边界

当前候选源包括用于机制对照的卸载状态跟踪，以及带有限预算的可变刚度弹簧。状态裁剪/回算自身不构成被动性证明。预算候选显式保留负余额并失败锁存，reset 不补能，完整 core 与双轴编码检查后才提交实际耦合缩放；其传感输入不含释放时刻、人手外力或模型真值。这些是已静审的实现性质，不能代替候选运行结果。

该预算目前定义在 **共同采集时刻的虚拟标量端口**，不是对异步实际 CAN 保持、完整电机 P/D/FF 和机械功率的保证。实际每轴保持功、编码 FF 功和模型电机功是分开的诊断；不能用未知 native D 耗散充值，也不能把同一能量同时算入弹簧储能与 tank。真实接触力未知仍允许改进软件账本，但机械端口资格必须另有证据。

候选是否值得继续，应同时看加载同步、减力后余力、未限幅回摆、低速纹波、有效刚度与预算变化；仅有低峰值、安静尾段或某项能量变量非负都不够。有限环境假设的成功也不等同于 K20–1000 全范围、双侧任意硬接触已解决。实际结果及结论见下节。

## 6. 实际修复对照：固定 Maxwell 并联方案最接近预定目标

每种策略都用同一组 J1/J4 × A/B 墙 × 3/6 Nm 输入，共八例。运行前保存了比较条件：加载 RMS 不超过相应基线的 1.2 倍或增加 1 mrad（二者取宽者），首秒角差峰峰值至少减半，峰速不恶化，后续 4.02–8.02 s 峰峰值不超过 3 mrad、每轴速度 RMS 不超过 0.05 rad/s，native 总力矩估计不超过 10 Nm，且无输出余量/协议饱和。它们是本轮离线比较条件，不能代替真机准入；尤其 J4 原基线已振荡，优于它并不证明实现 K500 同步。

| 策略 | 实际结果 | 是否解决问题 |
| --- | --- | --- |
| 连续卸载跟随 `unload_tracking` | 八例完成，后段峰峰值几乎为零；但 A 墙/J1/3 Nm 的加载 RMS 从 6.10 增至 57.57 mrad，并在加载期明显摆动。B 墙/J1/3 Nm 则局部改善，加载 6.04 mrad、首秒峰峰值 9.62 mrad。高力部分有余量耗尽。 | 没有。不能用单侧局部改善或安静尾段掩盖另一侧的加载失效。 |
| 有限能量可变刚度 `energy_limited_stiffness` | 修正纯算术问题后，八例全部因真实负预算退出；七例在减力附近，一例 J4/A 墙/6 Nm 在加载期 0.845 s 退出。负余额约 0.000200–0.055807 J。 | 没有。此实现只在下一观测到来时发现上一输出做功，当前储能约束不足以保障下一步；没有扩大初始预算、清债或重启伪造通过。 |
| 增加原生阻尼，Dc 0.65→1.2 | 保留原棚架 K500/r.025/τ.5，MIT D 请求变为 2.405。八例完成，但后段峰峰值约 10.84–46.32 mrad；J1 速度峰值约 5.00–7.21 rad/s，比原约 2.34–5.55 更差。 | 没有。理想低频耗散增加不等于带内部延迟的本地速度闭环改善，共同速度参考路径也同时受影响。 |
| 事件式卸载保护 `unload_guard` | 固定“过零或当前误差不足新慢态一半”才重置，未扫描触发阈值。八例完成；A 墙/J1/3 Nm 加载 RMS 46.60 mrad、峰速 10.75 rad/s、native 估计峰值 17.40 Nm；B 墙/J1/6 Nm 后段仍有 229.00 mrad 波动。 | 没有。减少裁态次数仍未兼顾两侧加载与减载，重置存在明显力跳变。 |

![同一输入下的加载与减力对照](assets/ab-handles-contact-fix-20261117/loading-and-unloading.png)

图上排比较施力保持期，下排比较减力；左为 A 接触墙、右为 B 接触墙，另一手柄施加 3 Nm。各子图纵轴范围不同。蓝色原棚架减力回摆明显；橙色连续裁态与红色事件保护虽能缩短部分尾振，却已使左侧加载失效。绿色增阻尼带来了额外纹波。曲线来自模型物理角差，不是经过平滑后展示的控制器误差。

逐例布尔比较中，连续跟随有三个工况通过所列相对条件，事件保护有一个；这些局部结果不构成八例整组通过。J4 的这几个局部结果加载误差仍约 45–57 mrad，不能按“优于振荡基线”认证 K500。八例预算实现全部拒绝，增阻尼无一通过整套相对条件。完整逐例条件、失败原因与指标见[比较摘要](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/comparison001/SUMMARY.json)。

预算实现还有一个已单独修复的数值缺陷：update 使用 `.5*kappa*(e*e)`，commit 原先使用 `(.5*kappa*e)*e`，在边界处可产生约 1e-17 J 的假超限。修复仅统一乘法分组，没有给预算加容差或改变输出；32,295 项有限纯检查通过，随后原八例复测均留下真实负余额。因此不能将全部失败归咎于浮点误差，也不能将这次失败推广成所有 TDPC/能量罐方法无效。事件分支加入后，32,317 项纯检查通过；纯检查并不是动力学通过。

随后测试了直接 K500 加 Maxwell 支路的两组固定方案：`T xdot=e-x`、`u=-500e-K1(e-x)`，T 固定 2 ms，K1=1500 为主组、K1=500 为对照，原执行/反馈动态及原生阻尼保持。每组仍为同一八例，没有运行中调参。[实际摘要](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/maxwell001/analysis001/SUMMARY.json)记录 **15/16 例完成到 10 s，1 例提前退出；16/16 均未通过全部比较条件**。提前退出的是 K1=500、J1、B 墙、3 Nm 工况，A 轴越过离线描述性 12 rad 位置边界；这不是允许真机运动到 12 rad。完整逐例判定见[更新比较摘要](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/comparison002/SUMMARY.json)与[固定两组结论](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-MAXWELL-CONCLUSION-001.json)。

主组 K1=1500 的 J1/A 墙/3 Nm 工况，加载角差 RMS 为 **103.24 mrad**、后段峰峰值 **235.31 mrad**、native 总力矩估计峰值 **26.87 Nm**，加载同步、余振和力矩约束均未保持。理想连续虚拟端口的阻抗 `Z(s)=500/s+K1*T/(1+T*s)` 具有正实性质，但这不等于经过采样保持、双轴异步发送、原执行滞后和限幅后仍稳定。两组实际失败说明本次直接 K500 加有限超前仍不可用，不能把理想储能关系当作硬件修复通过，也不能据此否定所有正实阻抗或虚拟耦合实现。

最新的[固定选择](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-SHELF-MAXWELL-SELECTION-001.json)保留原棚架 K500/r0.025/τ0.5 和 native D1.305，只并联独立 Maxwell 支路：`0.02 xdot=e-x`、`u=-500[0.025e+0.975z]-60(e-x)`。这里 K1=60 Nm/rad、T=0.02 s，低频名义静态刚度仍为 **500 Nm/rad**，高频名义刚度为 **72.5 Nm/rad**，不是全频 K500。原慢态仍按同一规则更新，无接触标签、减力时刻或模型真值输入，也没有依结果扫描 K1/T/D。

[八例实际摘要](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/shelf-maxwell001/analysis001/SUMMARY.json)与[逐例比较](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/comparison003/SUMMARY.json)记录：**8/8 完成到 10 s，均无输出余量/协议饱和，native 总力矩估计峰值不超过约 6.22 Nm；7/8 通过全部预定条件。** 加载角差 RMS 为 **5.67–12.30 mrad**，4.02–8.02 s 峰峰值为 **0.66–2.37 mrad**，包括原先敏感的 J4 分支。这是在保持 local D0.005 的对照中，兼顾加载与减力表现最好的一组固定离线结果。

唯一未通过的是 **J1/B 墙/3 Nm**：首秒角差峰峰值 **62.929805543 mrad**，未达到原基线 **125.439743 mrad 的一半**，其余条件通过。没有把“接近一半”改判为通过。对此边界另用 64 kHz 积分复核，原基线/候选分别为 **125.4137/62.9281 mrad**，仍未达到至少减半；它支持保留该失败结论，不构成全场景数值收敛证明。

![原慢整形与固定 Maxwell 并联方案的加载和减力对照](assets/ab-handles-contact-fix-20261117/shelf-maxwell-loading-and-unloading.png)

此图只比较原棚架与固定并联方案的 J1、3 Nm 双侧墙工况：上排 2–3 s 加载，下排 3–4.5 s 减力过程；纵轴为模型物理角差，各子图范围不同。图有独立的[来源清单](assets/ab-handles-contact-fix-20261117/shelf-maxwell-loading-and-unloading.sources.json)，保留前述失败策略图及其来源不变。J4 和其余工况的判定来自完整摘要，不能仅凭这两侧曲线概括全部结果。

改善不能解释成“清掉慢弹簧余力”或“更早换向”。J1 四例在误差首个过零后，采样的名义弹簧请求约 **46–51 ms** 才首次反向，原 J1 对照约 **42–44 ms**；这个诊断并未提前。新支路提供频率相关的额外耗散，而非重置原慢态。理想差模阻抗为 `Z(s)=12.5/s+487.5/[s(1+0.5s)]+1.2/(1+0.02s)`；即使再计入理想 native D 的贡献，3 Hz 附近仍有负实部，不能称为全频被动或全局稳定。这里仍忽略了实际执行滞后、异步发送及量化对端口性质的影响。

这八例的模型速度仍全部超过历史 **0.8 rad/s** 硬件边界。没有在真机运行该候选，也不能按“7/8”比例放行硬接触复现；下一项是独立的小幅双边闭环准入准备，仍须保留固定输入、运动守卫和真实停止证据。

随后只选择一次固定阻尼取舍：local D 从 **0.005 增至 0.2**，Dc0.65、原棚架及 Maxwell60/T0.02 不变，native D 请求从 1.305 变为 **1.5**。同一[24 例预选计划](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-LOCAL-DAMPING-020-SELECTION-001.json)包括 16 个接触对照（原棚架/候选各八例）和 8 个自由小扰动对照。[完整分析](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/local-damping020-analysis001/SUMMARY.json)保留原比较门及原 D0.005 基线：**候选接触 8/8 通过全部条件，单独增 local D 的原棚架为 0/8。** 此前卡在半幅边界的 J1/B 墙/3 Nm，候选首秒峰峰值变为 61.4292 mrad，低于原门 62.7199 mrad；这是控制参数改变后的新对照，没有重判此前 D0.005 的 7/8 或放宽条件。

这项取舍增加了相对固定环境的拖动阻尼。令 `vc=(vA+vB)/2`，理想原生共同速度参考下的平均阻尼力矩为 `-Dl*vc`；在共同速度 0.5 rad/s 时，单轴该项从约 **0.0025 Nm 增至 0.1 Nm**，尚未计入物理摩擦。理想差模端口阻尼也由 0.6525 增至 0.75。它可能改善耗散，但会降低自由拖动的轻便程度，不能称为“手感不变”。执行滞后、量化和内部测速仍存在，STOP 又会撤去原生阻尼；接触 8/8 只是这组旧有效模型与环境假设的有限结果，不是新手柄已验证模型、全局被动性或硬件准入。

## 7. 持续握持与剩余施力的敏感性

在原 J1/3 Nm 双侧基线上，分别检查手部阻尼 0.05、0.4，保留 20% 主动施力，以及反向接触，共八例。全部完成，但不能据此辨识真实人手参数。

保留 20% 主动施力时，A/B 墙后段角差峰峰值约为 **77.48/20.59 mrad**，高于零剩余驱动力端点的 **6.11/8.03 mrad**。握持阻尼两端点的后段峰峰值约 5.20–8.53 mrad；反向接触约 6.18/7.89 mrad。用户“仍握着、只减力”的确认因此直接影响结论：不能用彻底卸除主动驱动力后的短尾作为接触释放已平顺的证据。这里仍没有模拟人的主动反馈和真实手部刚度。

固定棚架加 Maxwell60/T0.02 方案随后接受了同样八个预选敏感性工况：J1/3 Nm 的两侧分别取手部阻尼 0.05、0.4，保留 20% 驱动力或反向接触。[保存结果](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/shelf-robustness001/analysis001/SUMMARY.json)均完成到 10 s、无输出余量/协议饱和，后段峰峰值约 **0.68–1.35 mrad**。这些固定扰动下仍有改善，但不是任意人手阻抗、余力或接触方向的保证；也没有把这一批完成记录另立为全面动力学通过。

最新的 nearest FF＋local D0.2 版本又接受了这八个握持敏感性工况及一例 64 kHz 边界复核。[敏感性结论](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-NEAREST-FF-SENSITIVITIES-CONCLUSION-001.json)保存：九例均完成，后段角差、速度 RMS、native 估计及无饱和条件均通过；但 **64 kHz、J1/B 墙/3 Nm 的首秒峰峰值为 65.289674 mrad，超过该分辨率原基线 125.413655 mrad 的一半 62.706828 mrad，严格减半条件失败**。该例加载与峰速比较仍通过。32 kHz 的八例通过不能覆盖这一失败，也不能据八个握持点概括所有人手阻抗；没有重定门槛或宣布全分辨率鲁棒修复。

对这两条保存轨迹的[进一步核对](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-CONTACT-RESOLUTION-PRELOAD-001.json)发现，减力前 3.0 s 的 A 报告位置已经相差一个编码格（0.381476 mrad）；慢支路名义力分别为 2.882803/3.060230 Nm，相差约 6.15%，随后释放峰峰值相差约 5.94%。这提示量化反馈和静摩擦平衡会放大较早的细小差异，不能把差异仅归于峰值采样。归一化比较只帮助解释，不改变原验收门，也不证明唯一因果。两种步长尚不足以证明数值收敛；接触、摩擦与原生环节的积分敏感性仍待分离，见[源码与轨迹静审](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/research/NEAREST-CONTACT-TIMESTEP-STATIC-001.md)。

随后固定 32 kHz、J1/B 墙/3 Nm 和全部控制参数，将 A/B 初始位置、墙与固定原点共同平移 ±四分之一位置编码格，MIT 编码格保持原位。[三个工况](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-POSITION-PHASE-CONCLUSION-001.json)均完整结束，零平移的四份输出与原例逐字节相同。零、负、正平移的释放峰峰值分别为 **61.630、65.240、61.672 mrad**；负平移超过原参考基线的一半，其他原比较项通过，后段峰峰值均小于 0.84 mrad。这说明同一积分步长下的位置量化相位也能使该边界比较失败。该轮尚无各相位匹配的旧控制器基线，因此当时不能报告配对减振率；随后补充的结果如下。

[相同相位的旧控制器基线](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-POSITION-PHASE-PAIRED-CONCLUSION-001.json)现已补齐；零相位四份输出与原基线逐字节一致。三对模型文件完全相同，每对只改变固定候选包的 Maxwell 支路、local D 与 FF 舍入。

| 共同位置相位 | 旧基线释放 PP（mrad） | 候选释放 PP（mrad） | 配对减幅 | 至少减半 |
| --- | ---: | ---: | ---: | --- |
| 0 | 125.440 | 61.630 | 50.869% | 通过 |
| −1/4 格 | 125.222 | 65.240 | 47.900% | **失败** |
| ＋1/4 格 | 125.209 | 61.672 | 50.745% | 通过 |

其他原离线比较条件通过；负相位失败并非只因使用了不匹配的零相位分母。结论属于整个候选包，不能把减幅单独归因 Maxwell 或 nearest FF，也不取代原 64 kHz 失败、真实手柄辨识或硬接触验收。

## 8. 已落实的工程修改与下一项缺口

新增场景已进入[离线 fixture](../src/dm_motor_bilateral_control/test/three_motor_rig/README.md)：可明确断开 A/C、保持 C 禁能、选择两侧硬墙、施力后减力及持续握持，保留生产模型、MIT 量化和时序，并记录慢态、实际保持功和候选事件。固定棚架加 Maxwell 方案现已整合到仓库的共享 [SpringResponse](../src/dm_motor_bilateral_control/include/dm_motor_bilateral_control/spring_response.hpp) 及真实节点路径；其他研究候选仍在测试目录。新支路默认关闭，最初仅接受固定 K500/r0.025/τ0.5 加 K1=60/T0.02 的启用域；该阶段只做源码整合，后续 nearest 及 T.04 的禁能部署分别保留收据，T.04 当前状态见第11节。完整接口见[教程第3.7节](bilateral-control-tutorial.md#parallel-maxwell-research)。

仓库整合后重新编译 32/64 kHz 两个版本，历史场景、32/64 kHz 接触基线和事件候选各一例的四份输出均与冻结研究版本逐字节一致。原离线 fixture 的 5 个 pytest 检查全部通过；原 SpringResponse 和候选纯检查两项 CTest 全部通过。见[整合验证收据](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-REPO-VERIFICATION-001.json)。这些检查验证实现与回归，不把失败的动力学方案变成通过。

共享实现随后完成独立[节点与核心编译](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/production-build001/ROOT-BUILD.json)，`test_spring_response`、`test_bilateral` [两项 CTest 均通过](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/production-build001/ROOT-CTEST.json)。私有 ROS 域使用真实节点和假轴消息完成[生命周期检查 1 项](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/production-private001/ROOT-RUN.json)，以及[停机后 K500 固定域、参数只读和非法启动拒绝检查 2 项](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/production-private002/ROOT-RUN.json)；没有设备、真实驱动或 CAN。原八个接触案例改为调用同一共享实现后，trace、命令事件、接收记录及控制记录共 **8×4 份文件全部逐字节一致**，见[逐例等价收据](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/shared-contact-equivalence001/ROOT-EQUALITY.json)。测试适配器仅保留旧 trace 的初始缩放展示约定，不复制递推算法。仓库 header/node 与已测隔离源码相同，测试引用路径的迁移见[源码整合收据](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-SHARED-REPO-INTEGRATION-001.json)。这没有改变接触比较 **7/8** 的结果，也不是实机闭环验收。

nearest FF 的共享 [production-source-v2](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/production-source-v2/METHOD.md) 已独立构建，[四项 CTest 全部通过](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/production-build002/ROOT-CTEST.json)，包括新舍入规则、默认关闭的原核心位级回归及已有控制检查；[三项私域节点检查通过](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/production-private003/ROOT-RUN.json)，覆盖实际目标半 bin 偏移、生命周期、只读参数及固定域拒绝。共享核心运行八个自由运动和八个接触诊断，**16×4 份输出全部逐字节一致**；另两例关闭选项回归的八份文件也一致，见[等价记录](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/shared-nearest-equivalence001/ROOT-EQUALITY.json)。代码已[默认关闭地整合仓库](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-NEAREST-REPO-INTEGRATION-001.json)，随后已完成禁能的软件部署，当前现场状态见本文开头。`nearest_feedforward` 默认 false、只读，仅允许本轮固定 K500/r.025/τ.5、Maxwell60/T.02、Dc.65/Dl.2、max_torque0、双向差模及 common ratio1；关闭保持原算序。

双闭环小扰动准备另作了固定 80 ms、单端 ±0.3 Nm 的离线预演：legacy/候选各与 J1/J4、原摩擦/显式零摩擦组合，只有 **3/8** 完整通过原 `.5 rad/s、.05 rad、.8 Nm` 门，其余均因已交付速度超门停止；停止均得到确认，见[保存结果](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-model001/RESULTS.json)。零摩擦压力点也保留了禁能后的滑行，不能把 STOP 确认当作立即静止或位移已受限。该预演额外包含发送前名义力矩检查，不能代替真机独立监测器的实际响应时延。

固定的[20 ms 相邻正负脉冲修订](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-BILATERAL-PROBE-BIPHASIC-SELECTION-001.json)保持 local D0.005 和原守卫：A 在 1.00/1.06 s、B 在 2.00/2.06 s 分别接受正/负请求，各 20 ms，计划最后 2.08→7.08 s 为零扰动请求，之后另观察禁能尾段。结果仍只有 **4/8 完整**，四个显式零摩擦压力点均因位移越界退出，见[两批结论](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-FREE-BILATERAL-PROBE-CONCLUSION-001.json)。请求冲量正负相抵不证明实际机械净冲量为零，也不保证共同位置回到原点。

在上述唯一 local D0.2 修订后，同样八个自由运动对照达到 **6/8 完整**；仍失败的是 **候选的 J1/零摩擦和 J4/零摩擦**，均触发原 0.05 rad 行程门。原摩擦下候选两例完成，原棚架四例完成，但不能用这些完成记录抵消候选两例失败。共模漂移和禁能后的滑行仍需保留，故[分析明确 `hardware_admitted=false`](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/local-damping020-analysis001/SUMMARY.json)。这批没有新增真机动作，不能用接触 8/8 取代自由运动准入，更不能将零摩擦敏感性分支当成实测手柄摩擦模型。

![固定 local D0.2 下零摩擦自由运动的共模漂移](assets/ab-handles-contact-fix-20261117/local-damping020-free-common-drift.png)

图为保存模型曲线，按 ACTIVE 锚点计时、截到 STOP 请求：左 J1、右 J4；依次为共同位置、A−B 角差和共同速度。共同位置可以持续偏移，而差模角差已经很小；这两种表现不能互相替代。叉号标记停止前缀的终点，图不展示其后的禁能滑行；虚线 −0.05 rad 仅作单轴行程门的参考，实际守卫检查各轴相对固定原点的位移。采用 ROOT 固定配色的 v2 图，独立[来源清单](assets/ab-handles-contact-fix-20261117/local-damping020-free-common-drift.sources.json)保留其数据与作图源。

[固定对照结论](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-LOCAL-DAMPING-020-CONCLUSION-001.json)还保留了首个脉冲前已出现的模型共模漂移。随后[逐帧编码审计](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/FF-QUANTIZATION-AUDIT-001.json)确认：这批两轴方向均为 +1，native FF 的向下取整误差落在 **−4.884 mNm 至 0** 的一格范围内。它是保存的名义请求到实际线码之间的确切偏差，不是实际轴力矩或真实手柄因果证明；异步保持、内部速度与执行动态仍影响机械结果，不能据此把所有漂移或高频小纹波唯一归因于量化。

据此只作一项独立诊断：最终 FF 完成原整对缩放后，在原 floor codec 前加 **native 半个力矩 bin**；转换到 joint 请求为 `axis_direction × TMAX/4095`。未改 K、D、Maxwell 参数、输入时序、模型或任何运动门。[固定诊断结论](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-NEAREST-FF-CONCLUSION-001.json)记录，32 kHz 下 **8/8 自由运动对照完整通过原 `.5 rad/s、.05 rad、.8 Nm` 门并确认 STOP，C 全程禁能且无命令；8/8 候选接触工况通过原完整比较条件**。此前失败的候选零摩擦 J1/J4 最大已交付位移分别为 **0.008392/0.008774 rad**。此前 3/8、4/8、6/8 的失败批次均保留；新结果只支持这项量化改变显著影响该有限模型的共模漂移。

[精确 codec 审计](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/NEAREST-FF-QUANTIZATION-AUDIT-001.json)逐帧核对八个自由运动对照各 7080 条 ACTIVE MIT 命令：V、D 均与对应请求及解码值相符，解码 FF 相对**未加半 bin 的原名义请求**的残差，在数值精度内均落在 **±2.442 mNm**。这不同于相对已移位输入的编码误差；残差均值并不因此为零，MIT 仍无精确零力矩码，真实轴力矩也未被校准。该对照不是实际手柄振荡唯一成因、机械被动性或停后不滑行的证明。第7节的 64 kHz 接触严格减半失败继续有效。另用共享实现重跑 J1/J4 零摩擦自由运动的 [64 kHz 检查](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/shared-nearest-equivalence001/FREE64-RESULTS.json)，两例均完成原运动门和停止尾段，最大已交付位移分别为 0.007248/0.005722 rad；这与接触释放比较是不同的检查。完整实验父程序的 [19 项纯检查通过](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-AB-PARENT-PURE-001.json)，真实候选节点、父程序、停止监视器和录制器的全流程私域验证已通过：见[原运行库环境](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-PRIVATE-PROTOCOL-CONCLUSION-001.json)和[实际部署运行库环境](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-PRIVATE-HENV-CONCLUSION-001.json)。四次合成脉冲、完整 7.08 s ACTIVE、5 s 零扰动观察及禁能尾段均完成，C 无合成使能/目标、无寄存器写入，全部子进程退出。先前失败保留：一次日志参数名冲突，随后假状态发布队列深度 32 造成旧消息约 0.6 s 延迟；只把发布队列改成真实驱动的深度 1，未放宽 8 s 启动期限或保护门。这是合成端点的协议验证，不是实体运动、驱动停机时延或接触验收。

![候选的接触释放和编码偏置对照](assets/ab-handles-contact-fix-20261117/nearest-ff-contact-and-drift.png)

上排比较原 S19 与最新候选的 3 Nm 接触释放，右图另列 64 kHz 结果；下排固定 local D0.2，仅比较 FF 舍入规则改变前后的零摩擦共模位置。图均使用保存的模型轨迹，没有对实测人手力拟合或事后对齐。下排叉号是各自 STOP 请求时刻，未绘出禁能尾段。完整数值判定仍以上述原门和失败记录为准；[来源清单](assets/ab-handles-contact-fix-20261117/nearest-ff-contact-and-drift.sources.json)绑定每条曲线及作图代码。

独立停止监视器的 [v1 纯检查](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-AB-STOP-MONITOR-V1-FAKE-001.json)实际为 **26/27 通过**，失败保留：fake 的纳秒转浮点时间使 FD 看似略在回调未来，提前触发了时间门。v2 修正 fake 因果时刻，同时补齐 session、原点时间/计数绑定和终止后不得发 READY/ARMED 的检查；[实际 31/31 纯检查通过](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-AB-STOP-MONITOR-V2-FAKE-001.json)。这只验证软件合同，没有真实 ROS/设备停机时延资格。其 native 估计按 host TX/RX 配对，较新 TX 回调尚未到达时可能使用旧 tuple 并低估；不能把它称为 `.8 Nm` 内置硬限幅或逐帧精确机械力矩保护。

随后检查了恢复 A/B 手柄后，原低速有效模型是否仍与设备相容。独立单轴、低力矩、短时输入先经过模型预演与守卫审查。用户随后明确[松开手柄并清空运动范围，授权原定单轴脉冲方案](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/hardware-preparation/USER-CLEARANCE-001.json)：每轴 4 s、请求前馈不超过 0.3 Nm。此时的清空确认与前述振荡发生时“仍握柄”的澄清属于不同阶段。短脉冲最多约束当前装配的相对响应，不能从未校准力矩和短脉冲唯一分离真实惯量、力矩增益及所有内部延迟。

原手动 S19 K500 会话已 [STOP，并独立确认三轴禁能](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/hardware-preparation/ROOT-MANUAL-STOP-001.json)。预定逐轴执行一次 4 s 的已冻结输入，C 和非试验轴保持禁能。原 D0.5/±0.3 Nm 输入在零摩擦压力点超出预选门，未准入。随后只作一项固定输入修正：D1、按原协议选择 GO 静息 FF 码2050及对称码差脉冲，前馈请求峰值约0.293 Nm。这修正的是模型零内部速度时的名义编码偏置，不能保证真实零力矩；ARM和末端中性命令的原偏置仍保留。

修正输入的两轴 J1/J4 × 原摩擦/显式零摩擦八例都在原 `.5 rad/s、.05 rad、.8 Nm` 比较门内，包含0.5 s模型ARM、0.1 s禁能请求延迟假设及停后尾段。最大模型速度约0.414 rad/s、位移约0.0481 rad；后者距0.05门余量有限。J1/J4不是已证明的实际惯量上下界，0.1 s也不是硬件停止时延上界，因此这些结果不构成连续运动安全保证。停止程序的22个假对象检查和两个实际输入文件绑定检查通过，但不能替代每次真实身份、归属、新鲜反馈和停止状态核查。完整[输入、预演及执行准备](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/hardware-preparation/ROOT-READY-001.json)可复核。

首次 A001 仅进入启能后的 ARM 准备阶段，发生一次使能。[producer 收据](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/hardware-preparation/hardware/A001/producer-summary.json)记录准备约 0.5005 s、本地发布 251 条准备目标；但[采集与驱动收据](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/hardware-preparation/hardware/A001/result.json)中 targets 为 0、applied target sequence 为 0。未进入 GO，plan commands 为 0，未执行脉冲；本地发布次数不代表目标已交付。准备超时后自动请求禁能，停止已确认，随后[独立只读复核](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/hardware-preparation/ROOT-AFTER-A001-READONLY-002.json)确认三轴均禁能、新鲜反馈且无主机/设备故障。A 的精确标记 `Source requested neutral output` 来自清理请求，本身不是新主机故障，也不证明准备目标已成功交付。

随后两次尝试都在禁能阶段被通信门挡住，没有 ENABLE 或 GO。[A002](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/hardware-preparation/hardware/A002/result.json) 的原始采集包含 seq1 目标和驱动的精确禁能拒绝，但 supervisor 的证明超时；当时未保存其内部 target/reply 槽，不能断言究竟缺哪一项。[A003](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/hardware-preparation/hardware/A003/result.json) 已保存完整诊断：采集器即刻记录首包，驱动约在该目标时间戳 1.072 s 后生成 `stale, replayed or future target timestamp/sequence/validity` 拒绝。它表明首次目标未及时处理，不能唯一归因于 DDS 发现，更不是测得的电机力矩延迟。

最终 v6 在同一 producer 进程中固定发送两包禁能探针：seq1 只证明通路已处理并拒绝目标，允许精确的禁能或 stale 拒绝；seq2 必须带更新的时间戳，并获得精确禁能拒绝，才作为新鲜送达证明。每包都匹配实际 source、序号、目标内容及 producer 元数据；两者都不计为 ARM 回执。第二包后保持禁能至少 100 ms，超过原 50 ms 有效期，再进入 ENABLE 和原有 **0.5 s ARM 上限**。没有延长目标有效期、增加连续预热流或自动重试。采集器的首次 TARGETS_READY 不是第二包专用实时确认，全部实发目标仍须通过事后完整序号审核。

[A004](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/hardware-preparation/hardware/A004/result.json) 与 [B001](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/hardware-preparation/hardware/B001/result.json) 随后分别完成计划 4 s 的独立单轴脉冲，`completed`、`recording_qualified`、`stop_confirmed` 均为 true，记录问题列表为空，原运动守卫无违规。运行中 C 和非试验轴保持禁能，结束后各有独立禁能复核。以下直接引用守卫对已交付反馈样本的峰值；位移相对启能前固定原点。

| 实际记录 | 速度峰值（rad/s） | 最大位移（rad） | 上报力矩峰值（Nm） | native 总力矩估计峰值（Nm） |
| --- | ---: | ---: | ---: | ---: |
| A004，A 单轴 | 0.305250 | 0.008392 | 0.285714 | 0.315018 |
| B001，B 单轴 | 0.329670 | 0.012207 | 0.207570 | 0.315018 |

这些值低于本次固定 `.5 rad/s、.05 rad、.8 Nm` 守卫限值。native 估计基于实际解码 P/D/FF 与上报反馈，仍不是独立机械力矩测量；离散样本守卫也不保证连续物理峰值。本次按清空确认执行 P0/D1 小幅短脉冲，未安排硬接触、人手施力或双边 K500 操作，**不能由此证明 K500 双边接触释放已平顺、识别出唯一惯量/执行参数，或获得完整物理安全保证**。两段记录的实际模型比较见下一节，没有部署任何高 K 修复控制律。

[两轴完成汇总](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/hardware-preparation/ROOT-AB-PULSES-COMPLETED-001.json) 绑定上述两份实际结果与[最后独立状态复核](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/hardware-preparation/ROOT-AFTER-B001.json)：三轴 phase/status 均为 0、反馈新鲜、无活动源/任务/控制归属、无主机或设备故障。本分支 A001–A004 加 B001 共 **5 次采集启动、2 次完整计划记录、3 次使能尝试**，没有寄存器写入；A002/A003 未使能，不能把采集启动数当成运动次数。累计为 **100 次采集启动、96 次完整计划记录、112 次使能尝试**，见持续更新的[累计交接记录](/home/robot/.ros/dm_motor_optimization/20261116-resume/ROOT-HANDOFF.json)中 `contact_release_fix.aggregate_counts`；它是历史累计索引，各次事实由各自原始收据支撑，单次脉冲收据不包含全部历史记录。

本节独立脉冲完成时 S19 保持原配置；后续已由 ROOT 在三轴禁能时替换为本文开头的共享候选，最新第六次已完整执行 A/B 四个短脉冲及后续观察，停止后恢复 Idle、三轴禁能，详情见开头。离线、私域及禁能部署本身不增加真机采集或使能计数。**振荡已得到条件性仿真复现和有证据的机制解释，但稳定、高同步的双侧 K500 修复尚未完成；K20–1000 总目标也未完成。**

第六次实体测试使用[固定方案](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-CANDIDATE-FREE-PROBE-PLAN-001.json)：A/B 双边闭合，四个 ±0.3 Nm、20 ms 的扰动，完整 ACTIVE 7.08 s，最后至少 5 s 不再施加测试扰动，C 始终禁能。守卫保持已交付速度 0.5 rad/s、固定原点位移 0.05 rad、上报及 host native 估计 0.8 Nm，任一失败即请求 STOP/禁能；0.8 Nm 是观测守卫，不能当作执行器硬限幅。用户已对本次同时使能 A/B 的固定方案再次确认“已清空，可以执行这次测试”。前四次尝试均在设备使能前中止；第五次短暂使能后中止，第六次在协议修正并验证后完成。修正须先审查并验证，不作无诊断的自动重复。

与真实端点 QoS 对齐后的[第三次完整私域流程](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-PRIVATE-QOS-CONCLUSION-001.json)也已通过。模拟接收端采用实际驱动的 best-effort 深度 1 和严格递增序号规则，观察到 40 次回调序号跳过；这是该合成接收端消费最新目标的现象，不能当作每条出版指令已被电机执行的证明。父程序的发布记录覆盖检查和后续真实 CAN 交付审计仍是不同事项。

## 9. 短脉冲与原条件模型的实际比较

对 A004/B001 的保存数据执行了固定描述分析，来源/输入一致性检查均通过，见[实际与模型比较](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/hardware-preparation/ACTUAL-MODEL-COMPARISON-001.json)及[结论收据](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/hardware-preparation/ROOT-ACTUAL-MODEL-CONCLUSION-001.json)。这里的 `signed_delta_v` 是：先减去脉冲前 80 ms 的上报速度均值，再按该脉冲方向统一符号，在 80 ms 脉冲及其后 80 ms 内取最大速度增量。它是固定窗口的描述量，不是加速度、真实力矩增益或已辨识惯量。

| 对象（单位 rad/s） | 第 1 次，正向 | 第 2 次，反向 | 第 3 次，正向 | 第 4 次，反向 |
| --- | ---: | ---: | ---: | ---: |
| A004 实际上报 | 0.0482 | 0.2650 | 0.1966 | 0.2913 |
| A，原摩擦 J1 模型 | 0.1709 | 0.1709 | 0.1709 | 0.1709 |
| B001 实际上报 | 0.2949 | 0.3156 | 0.3443 | 0.3187 |
| B，原摩擦 J1 模型 | 0.2442 | 0.2442 | 0.2442 | 0.2442 |

A 的第一次响应明显小于后三次，不能把第一次或后三次中的某一次当作整组统一响应；次数和方向在这一固定序列中也没有被独立分离。B 的四次速度增量均高于所列原 J1 预测。它们说明旧条件模型尚不能定量代表恢复手柄后的全部低速响应，但不能据此唯一决定应修改惯量、静摩擦、力矩增益或执行时间常数。P0/D1 输入仍含原生速度反馈，报告速度与力矩不是独立机械真值；本次没有拟合新参数，也没有以这些短脉冲验证高 K 接触稳定性。

用户另已[确认两轴方向](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/hardware-preparation/USER-AXIS-ORIENTATION-001.json)：**两侧轴线竖直，手柄在水平面内转动**。在这一理想几何下，重力不产生绕该竖直转轴的驱动力矩，因此不能用重力作为 A 各次响应差异的主要驱动力矩解释。轴承摩擦、运动历史及其他非理想因素仍未被分离，这一方向确认不等于已经辨识出摩擦。

![恢复手柄后的独立单轴脉冲：上报位移与速度对照](assets/ab-handles-contact-fix-20261117/reported-pulse-comparison.png)

图的左右列分别为 A、B，上排是上报位移，下排是上报速度，阴影为四个规定脉冲区间。硬件位移使用启能前固定 guard 原点，模型曲线使用各自首个上报位置作固定参考；未做事后平移拟合、时间扭曲或波形对齐。模型保留 0.5 s ARM 假设，实际 ARM 时长不同，因此起始状态差异仍是比较边界。该图有独立的[来源清单](assets/ab-handles-contact-fix-20261117/reported-pulse-comparison.sources.json)，与前述加载/减力图的来源文件分开。

A、B 实际各发布 **1999 条 GO 计划目标**，而 4 s、500 Hz 的理想槽位为 2000。全部已发布目标均被完整记录；这证明采集覆盖了实际发送内容，**不等于严格无抖动的 500 Hz 执行**。保存的计划采样时刻最大间隔分别约 4.251/4.362 ms，实际发送与保持时序须随记录保留，不能用理想等间隔输入替换。当前结果提供模型相容性证据及后续辨识边界，没有产生新的高 K 通过结论或设备动作。

## 10. 候选双边自由脉冲已完成

第六次使用当时的 K500、Maxwell60/T.02、local D.2、nearest FF 固定候选。四个请求分别为 A 正/负、B 正/负，每个 ±0.3 Nm、20 ms；对应服务及低频状态的轴、符号与扰动 ID 均核实。最后一次服务回复＋20 ms 至 STOP 前有完整 5 s ACTIVE 记录；它不等于已测得轴端附加扰动力精确消失的时刻。

| 全记录观测峰值 | A | B | 本次守卫 |
| --- | ---: | ---: | ---: |
| 上报速度（rad/s） | 0.109890 | 0.158730 | 0.5 |
| 距固定 guard 原点位移（mrad） | 1.144427 | 1.907378 | 50 |
| 上报力矩（Nm） | 0.251526 | 0.202686 | 0.8 |
| host native 力矩估计（Nm） | 0.351633 | 0.329670 | 0.8 |

[完整审计](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/hardware/trial006/OFFLINE-AUDIT-001.json)的 `audit_checks_passed` 与 `complete_motion_evidence` 均为 true。A/B 各记录 3546 条连续发布目标，ACTIVE 原生 P 码0、D 码1228；ACTIVE 内 MIT 均与近期完整目标字节兼容。四条无匹配目标的零请求 MIT 在 ACTIVE 前；多条目标编码相同会形成多候选兼容，驱动采纳序号跳过 448/353 次，不能称每条发布都得到逐包执行 ACK 或没有任何丢包。所有记录的 C 目标、ENABLE 和 MIT 均为零。

[固定窗口描述分析](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/hardware/trial006/DESCRIPTION-001.json)中，五秒观察的位置峰峰值 A/B 为 0.381476/1.144427 mrad；最后一秒为 0.381476/0 mrad，上报速度 RMS 为 0.021650/0.019989 rad/s。A 的末段跳动为一个紧凑位置编码格，B 末段位置读数不变；这不能分离小于编码格的物理运动、测速噪声与量化。50 Hz 控制器相对误差末秒 RMS 为 0.120633 mrad，但采样频率较低，不能据此排除所有高频振动。小脉冲位移只有几个编码格，未辨识新手柄完整动力学，也未施加真实硬接触负载。

![候选第六次自由脉冲的实测位移、速度与报告力矩](assets/ab-handles-contact-fix-20261117/candidate-free-trial006.png)

图未平滑或拟合对齐；阴影表示扰动请求发送至回复＋规定持续时间，非执行器精确应用窗，虚线为 STOP 请求。图和来源文件均保存。现三轴禁能，未开启新的手动体验会话。T.02 的实际自由运动证据与下节 T.04 的离线证据分别保留。

## 11. 固定 T.04 方案通过既定离线矩阵

依据[运行前固定选择](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-MAXWELL-T004-SELECTION-001.json)，本轮只将并联 Maxwell60 的时间常数从 .02 s 改为 .04 s。K500/r.025/τ.5、Dc.65/local D.2、nearest FF、模型、手部和墙面参数、通信时序与比较门均保留。先完成旧 9 项与新增 7 项纯测试，再让六组旧配置的 trace、events、RX、control 四类文件逐字复现，才运行新的 18 个案例。64k 旧诊断输入增加 `nearest_feedforward:true` 只是迁移到共享实现所需的语义显式化，其 T.02 输出已逐字证明等价。

结果为 **10/10 接触案例通过原比较门，8/8 自由协议案例通过原守卫**；8 个自由案例中，4 个是采用 T.04 的 Maxwell，4 个是未改的无 Maxwell 对照，后者四类输出仍逐字一致。所有接触案例还满足加载误差不明显变差、全程峰速不高于匹配基线、晚期误差峰峰值 ≤3 mrad、晚期最大轴速度 RMS ≤.05 rad/s、无饱和和 native 估计 ≤10 Nm。C 全程禁能且无 MIT，AC 断开。详见[完整比较](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/maxwell-t004-models001/comparison001/SUMMARY.json)和[ROOT 结论](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-MAXWELL-T004-CONCLUSION-001.json)。

| J1、B 侧墙面、对侧 3 Nm 工况 | T.02 释放 PP（mrad） | T.04 释放 PP（mrad） | 匹配基线的一半（mrad） |
| --- | ---: | ---: | ---: |
| 32 kHz，零相位 | 61.630 | 46.340 | 62.720 |
| 64 kHz，零相位 | 65.290，原失败 | 47.184 | 62.707 |
| 32 kHz，负四分之一格 | 65.240，原失败 | 47.174 | 62.611 |

![固定时间常数调整的加载与释放比较](assets/ab-handles-contact-fix-20261117/maxwell-t004-contact-comparison.png)

T.04 的静态名义刚度仍是 500 Nm/rad，高频极限仍是 72.5 Nm/rad。它增加约 5.63 Hz 以下的 Maxwell 耗散，同时改变中频弹性与记忆，并减少更高频段的该分支耗散；总计算端口在低频仍不保证被动。图中原 shelf 与新方案之间的整体改善含 local D 和量化修正，只有橙色 T.02 与蓝色 T.04 之间才是本轮时间常数的增量效果。

这些只是固定有限矩阵的通过结果，不代表全部编码格相位或积分步长收敛，也不继承 T.02 的其他握持敏感性或真机 trial006 资格。接触模型峰速约 1.65–4.33 rad/s，超过真实有限自由协议的 .5 rad/s 门，因此模型接触输入不能直接照搬到现场。

T.04 节点现已完成软件验证并整合源码，默认关闭和 T.02 原参数域保留。T.04 仅允许所选 nearest K500/.65/.2/.025/.5 配置，摩擦补偿开关、比例和两轴额外黏性均须为零；不支持运行中切换 T。独立构建及仓库构建各五项 CTest 通过，旧三项/新九项节点私测已覆盖，parent-v7 的 19 项纯检查和完整私域流程012通过。私测004中有一项因测试代码把整数类型与 Enum 直接比较而失败；独立副本仅补 `.value` 后，005从头完成该项的读回、拒绝及 START/STOP，其余11个已过测试未重跑。原失败完整保留，控制器二进制没有因此更改。见[软件验证收据](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-MAXWELL-T004-SOFTWARE-VALIDATION-001.json)。所有私域电机均为假端点，不构成 T.04 真机运动结果。

<a id="t004-disabled-deployment"></a>
### 11.1 T.04 先完成禁能部署

在部署器的 12 项文件合同检查和一次 PLAN 通过后，`replace001` 一次完成旧 T.02 候选停止、build003 替换和完整参数回读。当前二进制 SHA 为 `25c29d88…`，PID1287927/start296370034，source `bilateral_b38c17e24969a0fc`。37 项参数只有 `spring_parallel_maxwell_transition_time` 从 .02 改为 .04；nearest=true、摩擦开关=false、比例与 extra A/B=0、500 Hz、required V_BW100 等保持。实际替换只更换 controller，broker 和 A/B/C 进程条目不变，没有坐标 reset/zero。

依据为[替换结论](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-T004-REPLACEMENT-CONCLUSION-001.json)（SHA `35344e10…`）及[执行结果](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/deployment-v2/runs/replace001/result.json)（SHA `451ac7d0…`）。新进程的[实际加载库记录](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-T004-LOADED-TRANSPORT-001.json)确认仍使用 H_ENV 的 `install-output81/can_bus/lib/libcan_bus_transport.so`，SHA `fd2b05c6a456d12ed3b5b7ed9d60f8728cf573ce75f0ab9b374705af68137fa4`；该结论来自实际进程映射，不仅是 ELF RUNPATH。

[替换后的独立复核](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-T004-AFTER-REPLACEMENT-DISABLED-001.json)当时确认三轴禁能。C 不驱动，A/C 保持机械断开；部署阶段累计计数为 **106/97/114**。这一步只完成停止态软件替换，没有 T.04 运动，也不继承 T.02 trial006 的物理资格；后续单独授权的 trial007 见[第13节](#t004-trial007)。部署过程未另录 raw CAN，不能从部署收据宣称独立核出的零帧计数。

## 12. 真机尾段的原始角度寄存器补查

在 trial006 已有记录中，A 的 RID80（转子角折算到输出端，rad）和 B 的 RID81（输出侧编码器，rad）各有 887 对精确格式的只读 TX/RX。A 的 887 条有效 typed 观测全部与原始 TX/RX 时间和原始位型一致；B 未采集 typed 输出观测，只保留唯一相容的原始帧配对口径。没有重采集或使能电机，两个不同传感器的角度也没有跨轴相减。

| 固定窗口 | A80 PP（mrad） | B81 PP（mrad） | 每轴样本数 |
| --- | ---: | ---: | ---: |
| 最后一次扰动后的 5 s ACTIVE 观察 | 0.230789 | 3.082275 | 625 |
| 上述窗口的最后 1 s | 0.192642 | 1.525879 | 125 |

末秒 A 有 6 个原始码值、B 有 2 个，B 首末读数相同。五秒窗口的最大 RX 间隔 A/B 约 11.00/13.08 ms；按原窗口补查，所有选中 RX 的 TX 也都在同一窗口内，没有跨窗样本。见[完整描述与原始 CSV](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/hardware/trial006/NATIVE-TAIL-001.json)及[窗口边界补查](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/hardware/trial006/NATIVE-TAIL-BOUNDARY-SUPPLEMENT-001.json)。

![固定五秒窗口内的原始角度与紧凑位置反馈](assets/ab-handles-contact-fix-20261117/candidate-free-native-tail006-v2.png)

因此不能把“B 的末秒紧凑位置未变”解释为已证明机械静止。上述数值是传感器读数变化，不是已校准的机械振幅：float32 的可表示间隔不等于编码器有效分辨率，变化可能含微动、传感器噪声或内部估计误差。设备采样时刻未知，图使用 host RX 时刻；没有求导、频谱拟合或滤波。STOP 后此可选读通道退休，缺少后续原生角度样本不能补成静止证据。

<a id="t004-trial007"></a>

## 13. T.04 第七次有限自由脉冲完成，硬接触仍未验收

trial007 使用已部署的 K500/r.025/τ.5、Maxwell60/T.04、Dc.65/local D.2、nearest FF 固定配置，摩擦辅助仍关闭。[本次完成结论](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-TRIAL007-COMPLETED-CONCLUSION.json)（SHA `de5e6adf…`）和[完整记录审计](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/hardware/trial007/OFFLINE-AUDIT-001.json)确认：A正、A负、B正、B负四个 ±0.3 Nm、20 ms 请求均获接受，观测 ACTIVE 持续 7.081746 s，最后一次服务回复＋20 ms 后保留完整 5 s ACTIVE 窗口。在线守卫、来源、控制质量、目标及 CAN 字节兼容检查通过；这些仍不是每条目标的设备执行 ACK，也不把请求的 .3 Nm 当成总轴端力矩。

| 全记录观测峰值 | A | B | 原观测门 |
| --- | ---: | ---: | ---: |
| 上报速度（rad/s） | 0.109890 | 0.158730 | 0.5 |
| 距固定 guard 原点位移（mrad） | 1.144427 | 1.907378 | 50 |
| 上报力矩（Nm） | 0.261294 | 0.207570 | 0.8 |
| host native 力矩估计（Nm） | 0.346749 | 0.398017 | 0.8 |

上表的 .8 Nm 是观测门，不能称为生产控制器内置的执行器硬限幅或机械力矩真值。双层 STOP 均获确认，子进程已回收，[独立事后复核](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-AFTER-REAL-007.json)确认三轴禁能。记录中 C 的 ENABLE、MIT 和目标均为零，A/C 保持机械断开。

![T.04 第七次自由脉冲的位置反馈、上报速度与力矩](assets/ab-handles-contact-fix-20261117/candidate-free-trial007.png)

[固定窗口描述](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/hardware/trial007/DESCRIPTION-001.json)沿用 trial006 的指标与窗口。末秒 A/B 紧凑位置峰峰值均约 0.381476 mrad，上报速度 RMS 为 0.020750/0.020285 rad/s；它们不证明机械静止。阴影仍表示请求至回复＋规定持续时间，非执行器精确应用窗；没有平滑、拟合对齐或新阈值。

[原始角度分析](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/hardware/trial007/NATIVE-TAIL-001.json)中，A80 的 886 条有效 typed 观测全部与原始 TX/RX 精确匹配，B81 的 887 对为原始帧相容配对，未采集 typed 输出观测。两次试验的固定窗口读数如下：

| 原始角度读数 PP（mrad） | T.02 trial006 | T.04 trial007 |
| --- | ---: | ---: |
| A80，整个 5 s | 0.230789 | 0.230789 |
| B81，整个 5 s | 3.082275 | 6.134033 |
| A80，最后 1 s | 0.192642 | 0.192642 |
| B81，最后 1 s | 1.525879 | 1.525879 |

**B81 五秒读数峰峰值更大，末秒 A80/B81 峰峰值相同，不能只报告改善。** 这是两次有限记录的描述，并非配对因果试验；早期脉冲瞬态、传感器噪声、量化与机械微动尚未分离。不同角度通道不跨轴相减，跳码幅度也不等于已校准的机械振幅。[本次独立窗口边界补查](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/hardware/trial007/NATIVE-TAIL-BOUNDARY-SUPPLEMENT-001.json)确认 ACTIVE、5 s、末1 s 三窗选中配对均无 TX/RX 跨界，也无跨 STOP 配对；STOP 后没有原始角度配对，不能补成静止证据。

![T.04 第七次固定五秒窗口内的原始角度与紧凑位置反馈](assets/ab-handles-contact-fix-20261117/candidate-free-native-tail007.png)

本次后累计 **107 次采集启动、98 次完成计划或记录、115 次使能尝试**。`USER-CLEARANCE-002` 对应的有限动作已完成；当前未开启人工接触会话，后续接触面摆位及人工体验仍须单独确认。本次通过不构成真实硬接触修复、全 K20–K1000 范围验收或新的运动授权。

<a id="manual60-preparation"></a>

## 14. 旧工装准备记录：方向未确定，人工 60 秒软件流程未完成

为确认 B 侧障碍摆位与接触／自由方向，在禁能状态下做了一次只读方向观察。[保存结论](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-DISABLED-B-DIRECTION-CONCLUSION-001.json)记录约 **50.86 s、1266 个新鲜样本**，反馈计数持续增加，但 B 的所记录角度完全不变。用户报告已完成“移开、停住、返回”动作；这与记录不足以建立方向对应，既不能推断正负接触方向，也不能断言机构没有移动。该记录是 dashboard 只读观察，A/C 禁能另由前后复核确认，没有新增带电试验。

固定人工 60 s 协议的[监视器 108 项](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-MANUAL-MONITOR-PURE-001.json)及[父程序 26 项](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-MANUAL-PARENT-PURE-001.json)纯检查全部通过。随后 `manual-private001` 在隔离软件端点中运行，ACTIVE 约 **9.940 s** 后，合成反馈出现 **20.72497 ms** 的采集间隔，且伴有交付延迟；控制器原 **20 ms** 质量保护触发，监视器正确 STOP。双层停止确认、合成端点禁能和子进程清理均完成，见[失败结论](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-MANUAL-PRIVATE-001-FAILURE-CONCLUSION.json)。这是保留的未完成流程，不是 60 s 通过或机械接触试验，具体调度／交付根因尚未唯一确定，门限没有放宽。[真机独立复核](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/bilateral-probe-preparation/ROOT-AFTER-MANUAL-PRIVATE-001-DISABLED.json)仍为禁能；累计 **107/98/115** 不变，尚未开启人工接触会话。

## 可复核依据

- [最新握持确认](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/USER-GRIP-AND-PLAN-UPDATE-001.json)，SHA256 `7ee2ac173d9c765a3a4f6195e910258abf5194108442a9891d119fe71c62d431`。
- [13 例实际运行清单](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/baseline001/RESULTS.json)，SHA256 `5ba38a8fb423533832dfdedd4e55066d215f5acfaeba8765ac40c8c827b0ab11`。
- [修正后基线摘要](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/baseline001/analysis002/SUMMARY.json)，SHA256 `4ecedafe3d6fe4076f6ede653fa0a371148cd5af2c665b3347cff49ef9b1bd3c`；[纠正记录](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/ROOT-BASELINE-ANALYSIS-CORRECTION-001.json)。
- [S19 真实源码机制说明](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-manual-k500/contact-release-recording001/analysis001/SPRING-RELEASE-SOURCE-NOTE-001.md)，SHA256 `e34a7bb4166dbd216dedeed4657541303922aac9a6e769e7116a1d13b2c6800b`；[人工记录完整报告](/home/robot/Documents/dm_motors/docs/ab-handles-k500-contact-release-20261117.md)。
- [全文文献核验与访问记录](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/research/CONTACT-RELEASE-LITERATURE-REVIEW-001.md)，SHA256 `6a80e38564a94991d619552df38c1ed7ebd1ad366807b4c8413039c9d7f42848`。成功获取的正文与摘要、失败访问已分列，不把标题或 HTTP200 当作读过原文。另有[量化与采样被动性原文补查](/home/robot/.ros/dm_motor_optimization/20261117-ab-handles-contact-fix/research/QUANTIZATION-PASSIVITY-LITERATURE-001.md)，区分 FF 编码偏置、位置量化触感和真实手柄因果；Abbott–Okamura 2005 及 Xu 等 2020 已读全文，Diolaiti 2006 仅元数据/摘要。
