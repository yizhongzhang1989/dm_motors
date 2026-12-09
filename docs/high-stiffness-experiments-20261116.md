# K200–K1000：第二轮文献后的实验推进

更新：2026-11-17。接续[文献复核](high-stiffness-research-20261116.md)与[当前结论](k20-k1000-current-summary.md)。K20–K1000平顺性目标仍未完成。

最新6码负向真机记录的完整来源、五秒释放及短／长工作点通过，五项平顺性仍失败：相对位置3–80 Hz RMS .843298 mrad、峰峰值6.869252 mrad，平台固定原点同步RMS1.025618 mrad。原S19与C周期反馈已恢复，三轴禁能；累计86次采集、99次使能尝试。完整指标、时序及边界见第53节。该记录随后通过原CT48四项有限检查：留出MSE改善36.142%，训练分半响应差.426885，见第54节；这不代表减振通过。

本次两模型此前通过来源、风险、五秒及连续20 s释放检查，old四项平顺性仍失败、AF六项通过；平台同步RMS .695700／.542526 mrad。测量节点构建、11209项有限检查、10801对编译输入核验及正常／C反馈故障隔离检查均完成，见第51–52节。

第50节处理的是此前第85次正向4码记录：原CT48留出预测MSE改善26.237%，但前后半段响应差.962477超过原.75门，有限证据检查失败。这是输入响应的预测证据，不是减振成绩，不能移用于最新负向6码记录。

本地P50、HF75及C内部反馈模型敏感性试验见第46–49节；取消主机差模滤波的失败对照见第45节。此前τ2模型／真机与同步代价见第41–44节，原生观测、慢态冻结和旧记录辨识限制保留于第26–40节。

## 1. 固定幅相邻频泄漏解释不了主要块间变化

处理对象是已完成来源与完整释放核验的两条 PHASEID 记录：K1000/HF25/τ=.5，native D请求 .805，host差模D=.25；反对称附加码上限每轴6码，三频5.5/12.5/34.5 Hz。输入是控制求值时的每轴名义命令量 `e=n·20/4095`，输出是同tick实际消费的滤波速度差 `w=fA−fB`。它不是独立测得的机械力矩到真实输出速度。

保留原始非均匀时刻、时间单元权重、12 s整窗和六个2 s块。旧投影含常数、线性趋势及三频正余弦，共8列；新诊断一次性加入全部12个预定邻频（各主频±0.5、±1 Hz），共32列。用实际时刻计算邻频到主频的投影，并进行已知系数的合成重建校验，然后处理真实记录。

ROOT实际执行一次，rc0；14个窗口全部完成，28个合成检查通过，原E/W系数复现差小于10⁻¹⁰。新方法是在已有资料后提出的描述性诊断，不是原试验的前瞻验收规则。

| 频率 | r0原块相对半径→联合拟合 | r1原块相对半径→联合拟合 | 任一窗口T的最大相对变化 |
| --- | ---: | ---: | ---: |
| 5.5 Hz | .331992→.325382 | .443515→.449007 | 2.045% |
| 12.5 Hz | .208634→.206232 | .237482→.234887 | 0.367% |
| 34.5 Hz | 4.770837→4.771722 | 4.318984→4.319151 | 0.130% |

这里的半径是六块复响应相对各自整窗中心的最大距离尺度，不是统计置信区间。加入邻频后，34.5 Hz原本很大的块间变化几乎原样保留。**在固定频率、固定幅相的邻频情景下，投影泄漏不足以解释该变化。** 频率漂移、同频背景、随时间变化的响应、输入锁相以及测量误差仍可能存在。

记录：[方法与程序](/home/robot/.ros/dm_motor_optimization/20261116-resume/leakage-diagnostic/SPEC.md)、[一次执行回执](/home/robot/.ros/dm_motor_optimization/20261116-resume/leakage-diagnostic/ROOT-EXECUTION-001.json)、[完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/leakage-diagnostic/RESULT001.json)（SHA256 `d1a8d0a448ecf82339d02ff094172c824330b7293e7d9510baf564df8971a85e`）。

## 2. 两条相位记录仍混淆背景与受迫响应

第二项诊断仅使用上述记录保存的12个块复系数，不重新处理原时序数据。比较四种限制假说：全程固定T/B；固定T但每块背景B可变；固定B但每块T可变；每块T/B都可变。两种中间假说中“共同”是指分别采集的两条记录具有相同相对时间标签的块，不表示它们同时发生。

下表是复系数残差RMS，单位rad/s，不是时域振动RMS。两种中间假说参数数相同（7个复参数、5个复残差自由度）。

| 频率 | 固定T、固定B | 固定T、块间B可变 | 固定B、块间T可变 |
| --- | ---: | ---: | ---: |
| 5.5 Hz | .002376 | .001723 | .001628 |
| 12.5 Hz | .004429 | .002396 | .003231 |
| 34.5 Hz | .049784 | .007376 | .035515 |

34.5 Hz的数据与“共同响应、背景随块变化”更相容，但残差仍非零，也没有独立噪声或背景界来作物理模型选择。不能据残差较小认定真实成因。逐块T/B均可变时恰好零残差，只是两方程解两个未知数。

更直接的限制是，对任意假定T*，都能定义 `B*=W−T*E` 重建相同观测。若保留旧整窗contrast值，34.5 Hz需要的两记录背景差最大幅度约 .023463 rad/s；这个数是所需解释量，不是已证明的背景上界。没有另外成立的背景约束，就不能把经验散度当成物理传递率的可信误差盘。

ROOT实际执行一次，rc0；4项固定纯代数检查、各模型精确正规方程及重建关系通过。精确算术基于JSON所存binary64系数；显示模长最后转换为浮点数。

记录：[方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/frf-design/METHOD.md)、[执行回执](/home/robot/.ros/dm_motor_optimization/20261116-resume/frf-design/ROOT-EXECUTION-001.json)、[完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/frf-design/RESULT001.json)（SHA256 `d3426f6ac0d8ca25169488ca40232a6d6ccc3c762974bed72b44d0dd3dacc90c`）。

两项诊断共同支持：下一步应增加可检验的相位与重复结构，检验背景漂移及幅值依赖；继续增加静止正弦基函数或只加大原两条波形，不能补足这个缺口。原25%门、三线未解析标签和未获物理LFT支持的结论全部保留。

## 3. 旧数据中仍有可用的有限频响证据

最新三频未解析不等于历史上没有可用频响。[本轮数据审计](/home/robot/.ros/dm_motor_optimization/20261116-resume/data-audit/FRF-DATA-AUDIT-zh.md)发现：

- 31 Hz、37.5 Hz的B单轴附加码长窗实验，各三个4 s窗口的输入与A/B/C/相对/共同位置通道都通过原有限响应检查。原控制律为K1000/HF25/τ=.5、native D请求1.305、原8 ms共同速度滤波，没有新增host差模D=.25；实际滑动速度约 .3 rad/s。
- 原短窗检查仍有失败，整项研究结论仍失败；这不抹去长窗测得的有限命令响应。优先复用31 Hz作为其原工作点的响应锚点。
- stage18还保留12条独立B多正弦正式分析记录和6条A驱动/C响应记录，包含训练与不同频点的验证。它们属于其他控制结构，不能拼接成当前A/B双输入plant。

旧输入归属盘只覆盖实际命令如何归属于生产tick的不确定性，不包括输出背景、块间响应变化或未来对象变化。只有几个合格频点仍不足以宣称全频稳定裕度。

这给Automatica 2024的实测频响设计路线保留了实际入口：可以直接研究“保留原闭环、附加命令→测得输出”的响应，不必先唯一解释全部机械参数；仍须补充相应频带、实现时序和重复工况证据。

## 4. DM内部路径：已知名义结构，未知实际估速节点

[本轮官方来源审计](/home/robot/.ros/dm_motor_optimization/20261116-resume/dm-path/SOURCE-AUDIT.md)确认：厂家MIT说明给出输出轴坐标速度，以及 `Tref=Kp·位置误差+Kd·速度误差+FF`、`iqref=Tref/KT_OUT`。因此D与FF的名义汇合点有原文依据。

尚未公开的是内部速度来自哪只编码器、估速算法/周期/滤波节点，及其与CAN上报VEL和V_BW的对应关系。V_BW明确是速度信号滤波带宽，单位Hz；不能由此推定其覆盖MIT D支路。相关公开仓库版本本轮没有变化。

主机普通反馈的 `native_position` 是compact POS；附加 `MotorPositionObservation.native_position` 才是RID80电机侧折算位置。RID81另为输出编码器位置。选择附加读通道不会切换固件速度来源。现有接口没有新发现可直接读取“MIT内部速度”或“D/FF分项电流”的寄存器。

这项审计收窄了建模假说，不能单独认定固件或机械振动根因。公开的双编码器方案具有设计参考价值，直接套用其他品牌参数没有依据。

## 5. 多相位方法已完成合成检验，低档由3码改为4码

选定每个方向4个前瞻随机相位、两个幅档、两次重访，共16条记录。每条保持原12 s六周期，不在周期之间切相，避免把切换瞬态混入原稳态估计。一个完整相位组的24个块仅用于预测检验，另外72块训练；独立相位簇只有4个，不能把96块当96次独立实验。固定顺序平衡相位、幅档与时间，实际采集仍须使用真实时间。

ROOT已执行一次[合成原型](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-design-a/RESULT001.json)（SHA `6d9daf86d1f109661e5dc3e9f61e683ab7ba0e6e03107b66bcdb069cb9c605f6`），覆盖固定背景、线性漂移、独立记录/块噪声、幅值相关响应、线性锁相响应和二次漂移。27项适用的已知有效响应恢复与完整相位留出检查通过。

这些是**系数层合成情景，不是机器人物理仿真**。它们给出具体方法边界：线性背景可由预定时间项处理；把不同幅档强行合并会引入误差；线性锁相作用只能识别为有效闭环响应的一部分；噪声及未建模二次漂移仍可造成很大的T误差。例如所选34.5 Hz二次漂移情景中，线性背景模型的留出复残差RMS为 .02833 rad/s，已知T误差为3.94，不能把“程序恢复了理想例子”当成现场辨识一定成功。

输入能力另有一项真实失败和后续修订：

| 低/高幅档 | 固定输入检查 | 处理 |
| --- | --- | --- |
| 3/6码 | 低3共63个主线-窗口项低于Q，最差 .979715Q；高6全部通过，最差1.958623Q | 保留低3失败，不用于采集 |
| 4/6码 | 同相位新检查低4全部28窗通过，主线1.313941–1.359941Q；高6直接复用已保存结果 | 进入隔离C++核心准备 |

修订没有重抽相位、降低原Q门或扩大6码上限；没有重跑合成输出情景。[4码输入结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-design-a/INPUT4-RESULT001.json)（SHA `d12c9e8c028759f0543a3765bc1ee68f25fb765ca123b3724b776998e99af420`）中，固定/线性背景设计矩阵均满秩，条件数约1.23–1.43。它检查nominal时间与实际整数输入，尚不覆盖真实CAN字节、真实采样时序或机械响应。

## 6. 当前设备与下一项执行

本轮开始时的只读快照确认三轴禁能、无所有者/租约、原S19控制源保持；该次快照没有修改寄存器、使能或发送运动命令。当时累计78次有限真机采集、91次使能尝试。[快照回执](/home/robot/.ros/dm_motor_optimization/20261116-resume/ROOT-READONLY-001.json)。新增真机采集后的当前状态见下节。

4相位、4/6码的[隔离C++波形核心](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-core/include/dm_motor_bilateral_control/phase_ensemble_profile.hpp)已实现，并实际完成一次独立构建、一次纯检查。8个profile的完整21.6 s生命周期、172,828次编码检查、64项拒绝调用通过；相位/幅档在ARM后固定，原6 ms间隙门、永久取消及零overlay尾段保持。[纯检查结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-core/ROOT-PURE-CONCLUSION-001.json) SHA `0e0dd805cc81ab2a062b944b9fd0025689bf8bf94b3a31a4027a0a31fab2b391`。

同次纯检查输出的48,000个稳态整数码与Python已检查输入逐组哈希完全一致，没有为凑一致性修改C++时间算序，也没有重投影。[整数码对照](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-core/ROOT-INPUT-PARITY-001.json) SHA `cc3494d5b55a4faa5c710e4d0b00da3dc5918e19bdac78122369ea5d962a6519`。这证明所选nominal输入已被C++核心准确实现；仍不等于机器人模型、真实发送或机械响应通过。

机器人模型的有限筛选也已实际完成：4相位×4/6码×old/AF两种已有结构×C正反0.3 rad/s，共32例，每例21.6 s，不重复确定性visit。一次批次全部完成，32例来源核验和原11项风险检查通过，31例完整释放通过；没有重新评分平顺性或声称减振。[完整结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-model/ROOT-CONCLUSION-001.json) SHA `b12f8f86b80d2e152f337204bf9ae4594823295b5eefc15c920f7b73d89678a5`。

| C方向 | 模型结构 | 来源/风险通过 | 完整释放通过 | A/B/C全程真速度最大值，rad/s |
| --- | --- | --- | --- | --- |
| 负向 | old | 8/8 | 7/8 | .719 / .417 / .738 |
| 负向 | AF | 8/8 | 8/8 | .367 / .375 / .362 |
| 正向 | old | 8/8 | 8/8 | .714 / .421 / .739 |
| 正向 | AF | 8/8 | 8/8 | .371 / .375 / .361 |

这里的速度上限沿原筛选为0.8 rad/s，不能把通过写成恒定0.3 rad/s或平顺性通过。两模型仍没有得到当前真实振动对象的验证。

唯一释放失败为 `minus-old-p3-m6`：B已到速、无持续增长，但最终半秒上报速度P95=.061050 rad/s，超过原 .05；5 s内未确认停稳。其末OLS=.001036 rad/s、位置范围=.001526 rad以及最大上报速度小于.1，都不能抵消P95失败。这个组合暂不选真机；负向完整4/6矩阵没有通过。

正向完整相位矩阵在两模型下均通过，负向p0/4码也通过，因而可继续准备限定正向的诊断及有界搬移。但另一次有限末行核对发现：四个正反p0/4码模型的停姿与对侧名义起点相差A/B约 .056–.095 rad、C约 .059–.078 rad，均在原起点框（A/B±.02、C±.01）之外。[末姿态核对](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-model/ROOT-ENDPOINTS-001.json)。**释放后停稳不等于准确回到下一起点。** 因此尚未选择按这两个理想端点自动连续往返，不能用模型通过伪造实到位置。

8个phase/幅档的隔离节点已完成实际构建和5组纯接口检查，全部通过且无编译警告；随后实际启动私域节点，normal p0/m4 的运行、来源与生产编码核验通过。原 C-fault p1/m6 虽完成取消和STOP，但故障前最后一次dispatch的overlay为0，未通过非零输入撤除覆盖门，原失败保留。另选 p0/m4、保持同一 `tC+3.05 s` 故障时刻的 active-fault 检查通过，没有降低原覆盖或STOP门。[节点构建结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-node/ROOT-NODE-CONCLUSION-001.json)、[纯接口结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-node/ROOT-PURE-CONCLUSION-001.json)、[原私域失败](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-node/private-preparation/ROOT-QUALIFICATION-001.json)及[补充故障结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-node/private-active-fault/ROOT-QUALIFICATION-001.json)均保留。[当前控制器资格](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-node/ROOT-CONTROLLER-QUALIFIED-001.json) SHA `911a51c9c5a1fd2900f546da5c19c805449024772387dc864153063c8d7a9155`，范围是8变体纯接口及实际私域p0/m4正常/故障检查，没有CAN、真实driver、plant或物理准入。

相位manifest只绑定波形；方向、visit、真实起点、绝对C计划及单次所有权仍由外部记录链独立绑定。若一个方向采16条，反向搬移另计且不混入该方向响应；完整双向相位矩阵则需要32条辨识记录。这些数量不构成连续执行或自动下一条的资格。

旧31/37.5 Hz资料的[追加B反馈推导](/home/robot/.ros/dm_motor_optimization/20261116-resume/data-audit/LONG-CLOSED-LOOP-DESIGN-NOTE.md)也已完成：保留原闭环时，可直接使用B附加输入到各轴位置的单列响应研究标量外环，无须先获得完整双输入矩阵或反演裸plant；两个频点仍不支持全频稳定或3–80 Hz总振动改善的结论。

四个p0/m4模型的连续追加C原生PD50定位已实际完成：原21.6 s的六类CSV前缀逐字一致，之后保留同一物理对象和AB H/filter/spring/origins，追加21.6 s定位与完整卸载。四例来源、风险和辅助停稳均通过，最终原三轴盒仅正向两例通过；负向两例A/B仍落后约26 mrad，C约高于逻辑目标3 mrad。[四例结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-position-feasibility/ROOT-CONCLUSION-001.json) SHA `d0e83e562a797bc74c9a3a0b55b06a13e9e62d2cdaa30cc678ffc8f5b4cb6070`。辅助停稳不要求原0.3 rad/s释放前到速，不能称正式full-release通过。

随后前瞻固定一个数据知情的新候选：仅负向old/AF两例，将C五次计划的命令终点设为原逻辑C目标减0.010 rad，逻辑ABC目标和原容差 `[.02,.02,.01] rad` 保持。两例来源、风险、辅助停稳和逻辑到站盒全部通过，原零偏置负向失败未改写。下表直接转录保存的最终reported位置减逻辑目标，单位rad。

| 新负向偏置候选 | A差值 | B差值 | C差值 | 原三轴盒 |
| --- | ---: | ---: | ---: | --- |
| old | −.0160307337638 | −.01639885779394 | −.00723987552279 | PASS |
| AF | −.01717516040605 | −.01716180888673 | −.00609544888053 | PASS |

[偏置两例完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-position-bias-feasibility/model-run001/RESULTS.json) SHA `b24e5d8d3cfe01e54df67ab409d96e81d081587245ff1bd3c9f731d245bd0fe0`；这是固定两模型下的连续控制可行性结果，不是独立重启、真实到站或重复定位资格。内部未限幅C总PD请求仍不可通过冻结私有估速接口取得，模型限幅后的扭矩不替代该证据。

## 7. 首条负向来源通过，六项平顺性和完整释放未通过

`ENSEMBLE-minus-p0-m4-transfer-001` 已实际完成21.6 s：runtime success/completed、STOP确认、记录完成均为true。ROOT随后恢复原S19控制器及C反馈false，三轴禁能，恢复义务闭合。累计更新为**79次有限真机采集、92次使能尝试**，不是性能通过次数。[采集结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-executor/first-negative-root/ROOT-ACQUISITION-CONCLUSION-001.json) SHA `9ef3a7cd33fff48c489594f6f1a4dae85c02ded536559bdf64b87a6e33c778dd`；[最终恢复记录](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-executor/first-negative-root/FINAL-RESTORED-001.json)。

保存的STOP后reported位置与下一逻辑起点差值如下，单位rad；这是上报坐标及保存差值，不是独立输出侧测量。

| 轴 | STOP后reported位置 | 下一逻辑起点 | 差值 | 原容差 |
| --- | ---: | ---: | ---: | ---: |
| A | 10.655427 | 10.750804 | −.095377 | ±.02 |
| B | −333.494585 | −333.401496 | −.093089 | ±.02 |
| C | 5.604466 | 5.527140 | +.077326 | ±.01 |

三轴均未进入下一起点框，`next_entry_established=false`。显示值作六位小数舍入，完整值保留在链接JSON。采集时的结论把来源/性能资格保留为null；随后独立审计得到以下实际结果，未授予后续正向记录的起点资格。

首次分析因负向释放模块缺少原`ZERO`接口，使C来源、C撤除和完整零尾三个相关门失败；[原结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-executor/first-negative-root/analysis001/RESULT.json)保留。修复只保全原模块接口并选择既有负向`score_motion`，没有修改记录或数值门。ROOT实际重跑一次审计后，**完整来源、21.6 s覆盖、短/长工作点及停机闭合通过；六项平顺性全部失败，完整释放失败**。[修复后结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-executor/first-negative-root/analysis-repaired001/RESULT.json) SHA `3f10cbffd3e64d39b5416f4fbbc04169a72abe9b713e09ff6310b934b03e6087`。来源通过不等于性能通过，旧结果没有被覆盖。

原0.8—5.3 s运动窗口的A/B/相对位置3–80 Hz RMS分别为0.524／0.927／1.077 mrad；相对25–38 Hz RMS为0.565 mrad、最差4 Hz频带为0.744 mrad、峰峰值8.391 mrad，均超对应原门。该窗口相对谱峰为11.5 Hz，不能代表后续释放尾段。

完整释放具备正式评分资格，三轴释放前均到速、均无持续增长；A/C在0.55 s确认停稳，B在5 s内未确认停稳。B原最后半秒的上报速度P95为0.158730 rad/s、最大值0.256410 rad/s，分别超过原0.05／0.1门；位置范围0.004578 rad、OLS速度0.00005117 rad/s未抵消速度失败。接近零的OLS只表示净漂移小，不能解释为没有振动。

随后只用这条记录做一次预定四窗口尾段诊断，四窗覆盖均可用，没有重新评分或改阈值。下表转录500 Hz共同时间网格中去均值相对位置的RMS，单位mrad；2 s窗使用去趋势Hann谱，两个0.5 s窗不做FFT。

| 固定窗口 | 相对位置RMS | 相对位置3–80 Hz谱峰 |
| --- | ---: | ---: |
| C实际全零后0.5—2.5 s | 1.559 | 4.5 Hz |
| C实际全零后2.5—4.5 s | 1.527 | 4.5 Hz |
| 原释放末0.5 s | 1.558 | 不计算 |
| 最后实际DISABLE TX后0.05—0.55 s | 0.129 | 不计算 |

两个2 s窗中，B上报速度与位置导数在4.5 Hz的幅值比分别为1.019／1.013、相位差−3.291°／−3.008°；位置变化跨越多个编码码级。这支持同一编码器/固件通道内存在一致的周期变化，仍不是独立机械真值。STOP后变化减小支持与主动闭环状态有关，但STOP同时改变多个环节，不能据此唯一归因主机、内环估速或机械结构。尾段4.5 Hz也不能套用此前运动中的11.5／34 Hz解释。

尾诊断原始样本窗口的B速度P95为0.170940 rad/s，与原释放评分的0.158730使用不同端点/采样方法；**原验收仍使用0.158730及其原评分结果，不以诊断值替换**。分项和只重建`D_wire·v_wire+FF_wire`，不包含不可观测的`−D_wire·v_internal`；协方差占比不是因果贡献或能量，峰值比较不是FRF。[尾段完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-executor/first-negative-tail-diagnostic/analysis001/RESULT.json) SHA `cf70b57b0938d8d61a295a6d9c533e29726af26d2fd35ae1aa152c8838acb903`。随后完成的有限代数检查见第9节。

## 8. 原H加PD50实际定位、辅助停稳和到站通过，正式释放和平顺性仍未通过

用实际STOP后的fresh q0初始化独立Z零注入H控制器与C PD50，两点old/AF模型均已完成，来源、风险、辅助停稳和原逻辑ABC到站盒全部通过。[模型结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/standalone-position-model-preparation/ROOT-CONCLUSION-001.json)。它们采用新控制器和默认hidden state，不模拟真实STOP/restart后的全部内部状态；辅助停稳不是要求0.3 rad/s到速的正式完整释放资格。新绝对PD50计划的10801行生产五字段/八字节编码及完整零尾检查也通过，[编码结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/standalone-position-root/ROOT-C-CODEC-001.json) SHA `72af7966609bbd05799bdeeb08634f3feefe201786e045315b820c48ead527e5`。这些结果不能当作真机到站。

首次真实外层定位尝试在原2 s就绪窗口超时：compact pair已合格，`driver_configuration_known_b`持续false。没有进入START/ARM/ENABLE或定位运动；保存的控制请求只有CAP，targets文件为空，控制器保持IDLE、command_count=0、反馈trace未ARM。[实际尝试结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/standalone-position-root/ROOT-ATTEMPT-CONCLUSION-001.json) SHA `5b4c10cf261181ddce129b43eb06cdd76f646d2146678e64a9385eaf5444e108`。该次采集和使能计数均不增加，仍为79／92，没有完成物理PD50定位。

ROOT已完成本次S19和C反馈false恢复，三轴禁能；[最终恢复记录](/home/robot/.ros/dm_motor_optimization/20261116-resume/standalone-position-root/FINAL-RESTORED-001.json) SHA `2c5ed98fa8943c64396fc369d0313971d6e4f2358d791273ae88c30468d970a1`。针对空闲CAP回复消费的有限候选已构建，它只在IDLE/FAULT的state回调中每轴至多主动取一条Reply，保留原配置就绪判据与外部2 s守卫。

该候选随后实际完成一次无运动私域检查：A/B均在2 s内known，子进程正常退出，无START/ARM、driver或CAN；但CAP全部由原callback消费，没有一条新增take成功，**特定消费路径覆盖失败，整体passed=false保留**。[私域结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/idle-reply-preparation/private001/RESULT.json) SHA `69a5ba4180b55ddd3ee6129aa3d851de21d265a6a67d15909cb2d9c315116a81`。这没有复现或证明修复原真实超时，也不是新运动部署。具体初始化边界见[独立定位说明](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-executor/STANDALONE-POSITIONING-NOTE.md)，候选范围见[空闲回复方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/idle-reply-preparation/METHOD.md)。

随后实际完成一次6 s严格CAP-only代理真实只读观察，`passed=true`：转发11条CAP、收到11条本client回复，targets/dropped/errors/cleanup_errors均为0，A/B在2 s内known；原五core不变，子进程rc0退出，代理守卫保留到确认退出。消费trace共608行、0丢弃，但`take_path_observed=false`。因此只证明该次空闲观察正常，原私域路径覆盖失败仍保留，**不能宣称原超时已修复或授予运动资格**；该阶段没有新增物理定位，79／92计数不变。[真实只读结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/idle-reply-preparation/real-observe001/RESULT.json) SHA `b859cc8aed5b1b5519ffe92f86efb4fe8a671dcef64d7f9bf2781291e995b680`。

新的6 s私域检查随后通过：在专用执行入口中人工使B回复callback不可被executor选择，保留原RMW订阅队列，生产Node源码不变。B由相同take源码实际消费6条回复、B callback为0；12条请求均为CAP、0 target，A/B在2 s内known，trace596行、0丢弃。27848次wait-set处理均恰好屏蔽一个B回复handle，子进程rc0退出，errors/cleanup_errors为空。[人工覆盖结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/idle-reply-preparation/masked-private-preparation/private001/RESULT.json) SHA `3a5172be77d2fe605748e61cc034fc474f4c9b64e24addfcdc6e5df9ef71e316`。私域入口二进制`f23de524`与真实只读使用的候选二进制`d31cf644`不同；这验证了**callback人工不可选时，同一take源码能消费原队列**，没有证明生产二进制在真机触发take。原私域覆盖失败和真实只读未触发take两项记录保持，自然超时根因仍未确定。该结果随后用于原PD50定位的窄适配准备，本身没有授予新高K运动资格。

该窄适配随后完成源码导入及7项负例守卫检查，准备文件生成；C反馈true设置成功，但运动前预检被独立B CAP读取工具链拦截。原读器在5 s内发起20次probe，记录16次timeout，stale/freshness/sequence拒绝均为0；C RAM读取未调用。随后本地准入脚本因缺少C-RAM文件退出，**没有生成selection/admission，也没有启动owner、START、ENABLE或新采集**。[预检结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/standalone-position-idle-reply-root/ROOT-PREFLIGHT-CONCLUSION-001.json) SHA `55dc7474c7d7231a6be6733ac0a4f1385feb3b865822a0d5e11082c497c6207a`。B辅助工具结果中的零ENABLE/写入字段是声明，不是wire计数；原冻结源码路径只发送CAP及只读RAM请求。此次是独立读取工具链失败，不能表述为`d31cf644`控制器再次失败或take修复已被否定。

该次预检后已恢复C反馈false，C进程1197607；S19控制器`bilateral_41598f40f8853602`未被替换，三轴禁能，该次恢复义务闭合，累计仍为79／92。[该次恢复](/home/robot/.ros/dm_motor_optimization/20261116-resume/standalone-position-idle-reply-root/FINAL-PREFLIGHT-RESTORED-001.json) SHA `102e1af47d97de7d11367bd8163e08a2f80bc9d2f6a6c0956f9a66089ca3d746`。

原helper加调用记录和被动reply观察的Cfalse诊断随后实际完成，`recording_complete=true`、`helper_passed=true`：13次send对应13条被动观察回复，均进入原`receive`并完成各自future，0 target、0记录丢弃、0错误，子进程rc0退出，五core不变。8项寄存器回读取得预期结果：CTRL_MODE=1、KP_APR=54、KI_APR=0、KP_ASR≈.00372、KI_ASR≈.002、TIMEOUT=4000、p_m≈−333.494904 rad、V_BW=100；这不增加V_BW作用于MIT内部速度的证据。[诊断摘要](/home/robot/.ros/dm_motor_optimization/20261116-resume/ram-reader-diagnostic-preparation/observe001/ROOT-SUMMARY-001.json)与[完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/ram-reader-diagnostic-preparation/observe001/RESULT.json)，后者SHA `9578e2e64a5c12341f7ecb4b5957216cb4cc41046367248e5de83974abc7aab4`。该次Cfalse与失败时Ctrue不同，profile会扰动时序，**没有复现原失败条件、证明修复或取得当前RAM运动准入**。

新的Ctrue批次以C进程1198712建立，重新取得本批次预检和准入证据后，`STANDALONE-Z-IDLE-REPLY-PD50-minus-position-001` **实际完整运行21.60004876 s**。外层rc0，completed、STOP确认及记录资格均通过；实际1次START和1次C ENABLE使累计更新为**80次有限真机采集、93次使能尝试**。[批次入口](/home/robot/.ros/dm_motor_optimization/20261116-resume/standalone-position-idle-reply-root/C-EVENT-CONTEXT-002.json)、[执行回执](/home/robot/.ros/dm_motor_optimization/20261116-resume/standalone-position-idle-reply-root/ROOT-MOTION-002.json)。本次使用原H，实际控制源为`bilateral_bbb30d7266a38adf`、C原生轨迹源为`identify_7f4b44c5deb04c48a07940df1b652c7e`。

ROOT独立审计随后一次完成：完整零注入来源、逐行请求、C绝对计划、生产帧、STOP、sidecar及5 s完整零尾均通过。预声明的辅助定位释放叶直接用于本次实际记录，三轴均在0.5 s确认停稳，末半秒上报速度P95均为0.036630 rad/s。最终fresh reported位置落入原逻辑ABC盒，未放宽容差，也未以模型终点代替实测。[实际审计结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/standalone-position-audit-preparation/ROOT-CONCLUSION-001.json) SHA `3f1868e9308258bc1d1abe9e669115536c9d638871a628260b569e2af2b5f1bd`；[完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/standalone-position-audit-preparation/analysis001/RESULT.json) SHA `06a029713e082bd964e53a244040fc53ac524df7c107af4e310ac82b05ca83f7`。

| 轴 | 最终reported位置，rad | 相对原逻辑目标误差，rad | 原盒半宽，rad | 到站 |
| --- | ---: | ---: | ---: | --- |
| A | 10.73401052236757 | −.01679350728618 | .02 | PASS |
| B | −333.4160009821189 | −.01450465393503 | .02 | PASS |
| C | 5.5228729248046875 | −.00426678074355 | .01 | PASS |

**这次通过的是辅助定位和停稳，不是正式0.3 rad/s完整释放或振动修复。** PD50在卸载前保持，原正式评分的到速项未通过；原固定0.8–5.3 s窗口六项描述中五项通过，相对峰峰值6.103835 mrad仍失败。不能将这次持位后的停稳与上一条运动探针的4.5 Hz释放尾振直接视为同条件改善。

当前已恢复原S19控制器，PID1199521、source`bilateral_b93e1c7bb0f96074`；C反馈false、PID1199777，三轴禁能，两项恢复义务均闭合。[最终恢复](/home/robot/.ros/dm_motor_optimization/20261116-resume/standalone-position-idle-reply-root/FINAL-RESTORED-002.json) SHA `5cf3c8d44cb8fdb74e609d339d15ec32ba8c1701cde37bd9ab706d7e7a8146bc`。

随后静态完整性复核确认原来源/辅助叶及阈值保留；新入口未显式重复的环境SHA与完成态prebinding等元数据比较，由ROOT另作一次有限JSON补证，13项全通过，没有重算raw评分或新增硬件动作。[静态复核](/home/robot/.ros/dm_motor_optimization/20261116-resume/standalone-position-audit-preparation/STATIC-COMPLETENESS-REVIEW-001.md)与[补证回执](/home/robot/.ros/dm_motor_optimization/20261116-resume/standalone-position-audit-preparation/ROOT-METADATA-SUPPLEMENT-001.json)，后者SHA `985e9037e42552f695ad64c047884eda64be4a82e2f3ce9a7d123f9d22c9c8a0`。该补证不改变原正式释放和平顺性失败。

## 9. 滞后弹簧的相对端口阻抗含负实部，直接K1000四组模型均提前失败

ROOT已实际完成一次纯代数检查，23项全部通过，没有运行控制器或plant。按冻结源码的连续设计近似，弹簧命令为`uA=−H·e, uB=+H·e`，其中`e=(qA−oA)−(qB−oB)`、`H(s)=K[r+(1−r)/(1+τs)]`，K=1000、r=.025、τ=.5 s。恢复力`F=H·e`对应功率`uA·vA+uB·vB=−F·ė`，故相对e端口阻抗为：

```text
Z_e(s) = H(s)/s = K/s − K(1−r)τ/(1+τs)
Re Z_e(jω) = −K(1−r)τ / [1+(τω)²]
```

在4.5 Hz，保存结果为**−2.427 N·m·s/rad**。该e端口没有额外的2；只有改用正交差模坐标`q_minus=e/√2`时，阻抗才相应成为`2Z_e`。在这一理想连续端口模型下，滞后恢复力可向正弦相对运动供能。这是控制律本身需要检查的因素，**不是已测真实阻尼，也不证明整机必然不稳定或唯一振动根因**。

同频理想速度支路的正实部为：纯反对称差模的e端口约+0.640；A持定近似下约+0.662 N·m·s/rad。两者分别使用不同运动约束，不能混成一个已识别机械参数。实际尾段接近A/C保持、B运动；未知native估速、命令保持/时延及A/C连接动力学仍未包括。实际机械/内环耗散也可能抵消弹簧负实部，不能仅凭这三个数作全机稳定性判定。[推导](/home/robot/.ros/dm_motor_optimization/20261116-resume/spring-passivity-diagnostic/DERIVATION.md)、[23项结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/spring-passivity-diagnostic/RESULT001.json) SHA `48455695c43e7b47e367b4b0275c75e9d44449cc6098f29ce6ef2d4476046368`。

![释放尾段位置变化与理想端口阻抗](assets/high-stiffness-20261116/release-tail-and-impedance.png)

图左是已保存尾段描述，前两窗各2 s，DISABLE后窗0.5 s，窗长不同且不是新验收。图右以相对e端口弹簧阻抗为参照，纯差模与A持定速度支路是两种理想假设，不是实测阻尼或整机稳定性证明。[SVG](assets/high-stiffness-20261116/release-tail-and-impedance.svg)与[图源数据](assets/high-stiffness-20261116/release-tail-and-impedance.sources.json)。

所选候选为**取消弹簧lag，直接K1000/HF1000**：把ratio从.025改为1，保原native D请求.805、host差模D=.25等其余参数。它恢复动态弹簧刚度，高频增益相对当前方案提高40倍；不是增加一个独立Maxwell改进，也不是已有被动性证书。离散保持、延迟和量化仍可能供能，消除这个连续lag项并不自动证明采样真机被动。

本节直接K1000的四组模型均使用主动C P50／D1及带宽40的PD50计划，属于该加载边界；它与后续C P5／D1滑动试验或C禁能的自由操作不同。失败不能推广到所有这些边界。

随后另完成两组有限对照，全部沿用同一保存PD50起点、绝对C计划、ratio1和old/AF模型。第二组把Dc .4改为.65、Dh .25改为0，Dl仍为.005，使native D请求变为1.305；名义DC共模/差模总阻尼与第一组相同，但分配到不同反馈路径，实际编码量化和动态响应不相同。第三组仅把Dc .65提高到2.4，使native D请求变为4.805，host D仍为0；名义DC共模阻尼仍为.005，差模阻尼增加。这些是控制律系数，不是标定后的真实机械阻尼。

第四组为已实际完成尝试的模型反事实：复用第三组native D=4.805的原二进制和控制器，仅将A/B模型内部`velocity_time_constant`、`velocity_delay`归零；其他动力学、主机时序、上报速度路径及C不变。它不代表真实DM固件具有零lag，也没有宣称存在对应硬件设置。

**四组共八个子进程均rc1提前退出，没有完成任一21.6 s模型**，均报`Low-frequency pre/post native estimated torque guard`。失败前缀保留，完整来源、七项风险、辅助释放和到站资格均为false。每组结果的`completed=true`仅表示两次尝试及归档流程结束，整体`passed=false`；原守卫、风险门和验收窗口均未放松。结果见[原分配](/home/robot/.ros/dm_motor_optimization/20261116-resume/direct-k1000-model-preparation/model-run001/RESULTS.json)、[等DC重新分配](/home/robot/.ros/dm_motor_optimization/20261116-resume/direct-k1000-native-allocation-preparation/model-run001/RESULTS.json)、[提高native D](/home/robot/.ros/dm_motor_optimization/20261116-resume/direct-k1000-high-native-preparation/model-run001/RESULTS.json)、[A/B内部零lag反事实](/home/robot/.ros/dm_motor_optimization/20261116-resume/direct-k1000-ab-internal-zero-preparation/model-run001/RESULTS.json)。

ROOT分别对已保存500 Hz前缀做一次描述，未重跑模型。下表速度来自模型truth字段，单位rad/s，是所存采样给出的绝对峰值下界，不是完整32 kHz极值或真机测量；数值显示舍入至六位小数，判断使用原值。

| native D请求／host D | 模型 | 最后保存时刻，s | A速度峰值下界 | B速度峰值下界 | A首次保存速度绝对值超0.8：时刻／有符号值 |
| --- | --- | ---: | ---: | ---: | ---: |
| .805／.25 | old | .594 | 5.067867 | 2.529105 | .590／1.222710 |
| .805／.25 | AF | .598 | 5.006738 | 2.924092 | .594／1.559139 |
| 1.305／0 | old | .596 | 4.279221 | 3.013069 | .592／1.670923 |
| 1.305／0 | AF | .598 | 2.665905 | 1.831033 | .594／.963734 |
| 4.805／0 | old | .606 | 4.227246 | 2.463711 | .598／−1.626332 |
| 4.805／0 | AF | .610 | 2.093754 | 3.576424 | .600／−.980760 |
| 4.805／0，A/B内部零lag | old | .652 | .698623 | 1.194583 | 未在保存前缀中出现 |
| 4.805／0，A/B内部零lag | AF | .656 | .707307 | 1.162240 | 未在保存前缀中出现 |

第四组C模型速度峰值下界另为old 1.130622、AF 1.015924 rad/s。因此八条前缀均出现轴速度超过原0.8 rad/s风险尺度；第四组A未在所存样本越门不等于全程通过。各组截断时刻不同，**不能把.698623相对4.227246称为完整运行峰值改善**。仅移除A/B内部估速lag，仍不足以让这一high-native控制器通过两个模型。

原七项风险是完整运行后的评分门，**不是运行期0.8速度硬停**；实际throw条件是估算值非有限或绝对值大于10。该值是原主机估计守卫量，不是实测力矩或完整native内环力矩；拒绝的估算值、准确throw tick与完整32 kHz极值没有保存，均保持null，不能声称已取得某个超过10 Nm的拒绝数值。前缀摘要见[原分配](/home/robot/.ros/dm_motor_optimization/20261116-resume/direct-k1000-model-preparation/ROOT-PREFIX-DIAGNOSTIC-001.json)、[等DC重新分配](/home/robot/.ros/dm_motor_optimization/20261116-resume/direct-k1000-native-allocation-preparation/ROOT-PREFIX-DIAGNOSTIC-001.json)、[提高native D](/home/robot/.ros/dm_motor_optimization/20261116-resume/direct-k1000-high-native-preparation/ROOT-PREFIX-DIAGNOSTIC-001.json)、[A/B内部零lag](/home/robot/.ros/dm_motor_optimization/20261116-resume/direct-k1000-ab-internal-zero-preparation/ROOT-PREFIX-DIAGNOSTIC-001.json)。接近协议Kd上限及内部零lag这两种尝试，仍只筛除了有限模型中的固定组合，**不证明真实硬件不可能达到K1000，也不是硬件能力上限证明**；没有新增硬件准入。

另一个已保存的纯代数尺度是：仅按名义A/B两自由惯量和直接弹簧，K20／200／500／1000的理想相对固有频率分别约17.44／55.15／87.20／123.32 Hz。这排除了C连接、接触、阻尼、内环与采样，只用于说明高刚度对时延敏感的尺度，不能当作真实rig模态、实测峰或稳定裕度。[理想尺度结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/direct-k1000-model-preparation/ROOT-IDEAL-SCALES-001.json)。

上述固定组合没有形成高K物理准入。其后保原H叠加有限谐振支路的实际模型结果见第11节，独立于原H加PD50辅助定位。

## 10. 既有PM32条件响应已处理，不能用于稳定性设计

ROOT复用已完成的32条phase-model记录，实际执行一次有限响应诊断，约8.05 s处理完全部32条，输入门全部通过，源码/方法/输入身份不变，没有重跑模型或新增运动。用实际配对整数FF命令`u=n_A·20/4095`和决策时刻控制器可见的同步相对误差e，按完整common-time历史重建原H递推；最大力矩请求重建误差为**5.496×10⁻¹¹ Nm**，没有operator失败。这是已知算子数值一致性，不是实际力矩测量或机械模型误差界。[保存摘要](/home/robot/.ros/dm_motor_optimization/20261116-resume/spring-passivity-diagnostic/pm32-response-preparation/analysis001/ROOT-SUMMARY-001.json)与[完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/spring-passivity-diagnostic/pm32-response-preparation/analysis001/RESULT.json)，后者SHA `2c19667c8470f767b97526e1173c28ac9555bdb5b0cef53de6845ca6a7bdab04`。

每个model/方向/频率/固定窗口用p0–p2与4/6码共6条训练观测拟合G4、G6和一个共享背景B，用p3的两条观测留出；幅度响应、model和方向分别保留。B是拟合假说，不是实际零输入基线。以下转录完整`[2.55,14.55)`窗口的留出复残差RMS相对拟合驱动响应RMS，显示为比例并舍入六位小数；原值见JSON。

| 模型／C方向 | 5.5 Hz | 12.5 Hz | 34.5 Hz |
| --- | ---: | ---: | ---: |
| old／负向 | .015158 | .050872 | .033215 |
| old／正向 | .014201 | .043851 | .018807 |
| AF／负向 | .014625 | .009716 | .022818 |
| AF／正向 | .018519 | .025654 | .024085 |

完整窗约为1%–5%；加入六个固定2 s子窗后，保存的全部窗口留出相对RMS范围为.009716–.143125，最大约14.31%。每个相位/幅档只有一次记录，重叠完整窗和子窗不是独立重复，未计算统计置信区间。原`minus-old-p3-m6`释放失败仍保留，诊断处理完成不将32条改写为全项通过。

频域`F−H_d e`及拟合后的`G_F−H_d G_e`另行记录，不套用递推数值容差作为物理通过门。条件代数`S=1−H_dG_e`、`1+L=1/S`依赖共享背景、近似线性及有限窗边界项可忽略等假设；结果明确`usable_for_stability_design=false`，没有线性、有限窗恒等式或硬件FRF证书。三条驱动频率不能给出Nyquist绕数、稳定裕度，也不能识别真机4.5 Hz尾振或理想自由AB约123 Hz尺度；本次未选择稳定控制器。

## 11. D3谐振支路纯检查通过，三例完整模型风险及释放均失败

这次固定候选保留原H0、native D=.805和host D=.25，在同一相对e端口叠加`Hb(s)=Dβs²/(s²+βs+ω0²)`，D=3、f0=4.5 Hz、ζ=.1、β=2ζω0。支路DC刚度为0，总高频刚度由25增至约42；不是已标定的机械刚度或阻尼。它与第8节实际通过辅助定位的原H加PD50是不同试次和控制器。

ROOT实际完成7组有限纯检查，**28870项全部通过**，涵盖独立双线性传递式、理想梯形能量恒等、DC/正负阶跃、平移、时钟拒绝原子性及生产codec的FF-only全tuple保持。[纯检查结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/resonant-damping-model-preparation/PURE-RESULT-001.json) SHA `cd0b714df322c40861cf37e354b9b8232b1745471cabf620103269d0ef50acf2`。这些检查只验证有限实现及理想端口性质，不授予采样机器人被动性或性能资格。

随后三例固定模型均完整运行21.6 s，来源核验全部通过，**原11项风险中的同四项失败，完整负向释放也全部失败**。三个原PM基线直接复用，没有重跑基线、删掉已知失败组合或改门。[模型结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/resonant-damping-model-preparation/ROOT-MODEL-CONCLUSION-001.json) SHA `6ab3861dad34f2138b83f2a448016535e9eecb71202e89c04de91699cd96cb17`；[批次完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/resonant-damping-model-preparation/model-run001/RESULTS.json) SHA `2e7095f1ce30c3bf9e5e03d1a0cb2ee32a0cb12fe35bc41983b85e7fa0058ec2`。

| 固定模型／相位／幅档 | A/B/C全32 kHz模型速度绝对峰，rad/s | B释放末半秒上报速度P95，rad/s | 原基线风险／释放 | 新候选风险／释放 |
| --- | --- | ---: | --- | --- |
| old／p0／m4 | 3.586190／3.970015／3.734584 | 3.724054 | PASS／PASS | FAIL／FAIL |
| AF／p0／m4 | 4.328966／4.765002／4.511982 | 4.432234 | PASS／PASS | FAIL／FAIL |
| old／p3／m6 | 3.310065／3.697618／3.655896 | 3.284493 | PASS／FAIL | FAIL／FAIL |

四个失败门分别是全轴32 kHz truth速度峰≤0.8、原500 Hz尾段RMS<0.05、原上报速度边界≤0.8及B巡航严格预期方向。三例的三轴释放均出现持续增长，5 s内未确认停稳。表中是模型保存量，没有用前缀估计替代完整峰，也不是新真机测量；原门保持。

连续支路`Re Zb≥0`仍不保证总控制器通过：中心以下`Re Hb`为负增量，低频等价正虚拟惯量；它会降低这一频带的动态实刚度，总阻抗在足够低频和高频处仍有负实部。固定周期双线性阻抗与按物理正弦速度写出的`Hd/(jω)`也需区分，两者均未纳入真实保持、时延和双轴应用相位。这些代数性质不能识别闭环新极点或证明本次退化的唯一根因。H0、Fb各自的分项请求峰不等于机械力矩，分别取峰也不能当作同一时刻的总请求。

**该固定D3候选已拒绝上机**，没有参数扫描或自动追加物理试次。原H加PD50辅助定位通过保持，K20–K1000振动目标仍未完成；累计仍为80／93，当前S19/Cfalse恢复状态不变。

## 12. 六条保存记录诊断：4 Hz响应扩大，释放后继续增长

ROOT对上述三个完整候选与其三个原PM基线执行一次只读诊断，约4.14 s完成，六条记录均可用、输入散列未变。没有重跑模型、重新评分原风险/释放门或新增硬件动作。[完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/resonant-damping-model-preparation/failure-diagnostic-preparation/analysis001/RESULT.json) SHA `699dd78125abe06b61467b49bb40a8b1494c85ca620d74b22311e6a449dbd0a2`；下表直接转录[已计算关键值](/home/robot/.ros/dm_motor_optimization/20261116-resume/resonant-damping-model-preparation/failure-diagnostic-preparation/analysis001/KEY-OBSERVATIONS.json)（SHA `226c5154…`），只作单位换算和显示舍入。

注入窗为`[2.55,14.55)` s；释放早/晚窗分别为`[17.051,19.051)`和`[19.051,21.051)` s，均由原C实际归零时刻16.551 s固定，无补点或缩窗。表中e为控制器可见的同步相对误差，带内RMS单位mrad；所有谱使用相同500 Hz采样、2 s periodic Hann段、线性去趋势和0.5 Hz频率格点，完整注入窗的11个重叠段不视为独立重复。

| 模型／相位／幅档 | 注入窗e主峰：基线→D3，Hz | 注入窗e的3–80 Hz RMS：基线→D3 | 原基线释放早→晚：e的3–80 Hz RMS | D3释放早→晚：e的3–80 Hz RMS |
| --- | ---: | ---: | ---: | ---: |
| old／p0／m4 | 65.5→4.0 | .531→6.164 | .263→.205 | 70.090→124.491 |
| AF／p0／m4 | 34.5→4.0 | .269→7.569 | .231→.225 | 85.663→151.090 |
| old／p3／m6 | 65.5→4.0 | .595→5.371 | .384→.153 | 61.838→110.249 |

![固定连续设计曲线与六条保存模型谱](assets/high-stiffness-20261116/resonant-damping-failure.png)

上排为固定连续设计H、Z的实部；下排为六条模型记录的完整注入窗和释放晚窗PSD。图由已计算曲线和PSD生成，不是硬件谱、FRF或新模型结果。[SVG](assets/high-stiffness-20261116/resonant-damping-failure.svg)与[绘图输入记录](assets/high-stiffness-20261116/resonant-damping-failure.sources.json)。

三候选的**完整注入窗**及两个释放窗都以4 Hz为e的带内最大谱点，并在释放后明显增长。原基线尾窗本来也可出现4／4.5 Hz最大bin，因此结论是**4 Hz响应被放大并占主导**，不能说出现了一个此前不存在的新频率。old/p0/m4从第二个2 s注入子窗已以4 Hz为峰，同步e标准差从该窗.834增长至最后子窗15.558 mrad，早于C归零；不能把释放开关视为首次触发。该例释放晚窗的模型真值相对位移标准差126.998 mrad与同步值126.976 mrad相当，模型中的增长并非仅见于reported通道。[已计算子窗结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/resonant-damping-model-preparation/failure-diagnostic-preparation/analysis001/minus-old-p0-m4-candidate/RESULT.json)。

三候选在保存的500 Hz模型真值中首次观测到`|v|>.8`，分别为old/p0/m4的C轴9.872 s、AF/p0/m4的B轴13.120 s、old/p3/m6的C轴10.376 s；这不是完整32 kHz首次越界时刻。三例均完整运行，不能把后验速度风险失败改称运行期速度保护停机。

同窗力分项也不能混为实际力矩。例如old/p0/m4释放晚窗的H0、Fb和总弹簧请求RMS分别为**10.087529、7.965360、2.305631 Nm**；总RMS与两分项RMS之和的比值为.127715，时域协方差及同设置CSD均记录了相消关系。该窗A/B模型`state.motor_torque`绝对峰为1.396881／.831358 Nm，原post-overlay reported-proxy估计绝对峰为1.831564／1.541935 Nm。这些量各有定义，大分项相消不代表小运动，也不能用不同时间的峰值相减或称为硬件实测力矩。

固定解析值与这一退化相容：新增低频正虚拟惯量`Mb=.02122066 N·m·s²/rad`，约为理想free-AB约化惯量的**12.7415倍**；4 Hz处连续总动态刚度实部为**−6.050275 Nm/rad**，总阻抗实部为**−1.814419 N·m·s/rad**。DC刚度仍为1000，不能称负DC刚度；free-AB尺度也不包含A/C连接或实际内环。该结果支持新增支路与原H共同改变并放大带内运动的解释，不能由有限窗PSD识别新闭环极点、唯一归因内估速/量化，或外推真机根因。名义双线性曲线与实际保持、时延、异步应用和机械功率仍有区别，详见[固定方法与边界](/home/robot/.ros/dm_motor_optimization/20261116-resume/resonant-damping-model-preparation/failure-diagnostic-preparation/METHOD.md)。

原三例风险/释放失败与old/p3/m6基线释放失败全部保留；固定D3仍拒绝上机。此次只有保存数据诊断，累计80／93及S19/Cfalse恢复状态不变。

## 13. 首条正向来源与正式释放通过，六项平顺性仍有五项失败

原H的`ENSEMBLE-plus-p0-m4-v1`已实际完成21.6 s运行、STOP及合格记录。ROOT随后各执行一次归档和完整评分，分别约0.327 s、12.112 s，均rc0；**完整来源、21.6 s覆盖、原正式0.3 rad/s释放、短/长工作点、禁能闭合及必需描述通过，六项平顺性整体失败**。评分没有分析异常，输入散列未变；使用原正向`score_release.py`（`3248cff9…`）完整模块和原工作点方向A/B负、C正，未更改窗口或阈值。[完整评分](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-executor/first-positive-root/analysis001/RESULT.json) SHA `9cd2743c19500de8ce54d74face95fbe6422793197c94e5b532946d77c95146f`。

下表转录原相对`tC`的0.8–5.3 s固定窗结果，单位mrad，仅作显示换算和舍入。A轴通过不能抵消另外五项失败，整体`performance_qualification=false`。

| 平顺性指标 | 本次正向 | 原上限 | 结果 |
| --- | ---: | ---: | --- |
| A轴3–80 Hz RMS | .365497 | .500 | PASS |
| B轴3–80 Hz RMS | .657757 | .500 | FAIL |
| 相对位置3–80 Hz RMS | .759596 | .500 | FAIL |
| 相对位置25–38 Hz RMS | .450897 | .400 | FAIL |
| 相对位置最差4 Hz频带RMS | .381837 | .300 | FAIL |
| 相对位置峰峰值 | 5.509324 | 3.000 | FAIL |

正式释放不是只核卸载后的停稳。A/B/C释放前有符号OLS速度分别为−.292470／−.297996／+.292948 rad/s，均满足原预期方向及0.3±5%到速条件；三轴均无持续增长，在释放后0.55 s确认停稳。末半秒上报速度P95为.036630／.036630／.012210 rad/s，最大值为.061050／.061050／.036630 rad/s，原完整5 s观察门通过。本次与首条负向的方向、运动历史及中间PD50定位不同，不能据两次结果宣称因果改善或此前B轴尾振已修复；运动段平顺性失败仍在。

最终恢复记录确认S19 source为`bilateral_e002b290bc6dc7cc`、PID1203014，C反馈false、PID1203227，三轴禁能，S19/Cfalse恢复义务均已闭合。[最终恢复](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-executor/first-positive-root/FINAL-RESTORED-001.json) SHA `fbaf91e8cf246b3fcbc208589c962df886d9e4225e9b708e052887ac712be090`。最终位置A/B/C为5.994176846／−338.155834659／10.280794144 rad；相对下一负向逻辑起点的保存误差为+.080872816／+.083161669／−.083845562 rad，分别超出原`.02／.02／.01 rad`容差，**下一入场盒三轴均未达，不自动进入下一例**。

累计为**81次有限真机采集、94次使能尝试**。计数与最终盒来自[采集结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-executor/first-positive-root/ROOT-ACQUISITION-CONCLUSION-001.json) SHA `61e9cd61f8aff6d6e903710dadf8bd9a5f627585b17176dad094f01b1cced559`；该文件的`scoring_pending=true`是评分前快照，性能结论采用上面的独立评分结果。来源与正式释放通过不构成全范围平顺性、FRF或K20–K1000验收。

## 14. 保存正向记录诊断：三条输入线、周期变化与FF编码偏置

ROOT对第13节同一条已通过完整来源核验的记录执行一次离线诊断，约1.348 s完成，10796行均保留，输入散列未变；没有重跑来源或性能评分。生产FF编解码器完成一次调用，原完整五字段/八字节检查保持。[保存结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-executor/positive-response-preparation/analysis001/RESULT.json)中的`available=true`只表示诊断完成，原五项平顺性失败不变。

窗口固定为相对`tC`的`[2.55,4.55)`至`[12.55,14.55)`六个连续2 s窗，只拟合5.5、12.5、34.5 Hz。沿用PMR的实际决策时刻权重，同时拟合常数、线性趋势与三组正余弦；下表是复系数模，即拟合正弦幅值，**不是RMS或PSD峰值**。注入端口`u=n_A·Q`，`n_B=−n_A`，`Q=20/4095 Nm`是命令映射步长；`W=host_fA−host_fB`是同次决策读到的两路原RX8ms滤波速度之差。

| 固定频率，Hz | 六窗u拟合幅值范围，命令Nm | 六窗W拟合幅值范围，rad/s |
| --- | ---: | ---: |
| 5.5 | .006436–.006530 | .004065–.006875 |
| 12.5 | .006458–.006487 | .012402–.022502 |
| 34.5 | .006477–.006535 | .016350–.029361 |

三条输入线的保存幅值约为1.318–1.338 Q，W的拟合幅值则有周期变化。这说明本次记录可描述这些固定频点的输入与输出分量，**不授予新的输入资格，也不能把W的全部分量归于该输入**。六个窗来自同一访问、同一相位，不能独立分离背景B与受迫响应G；未计算W/u、FRF、Nyquist或稳定裕度。

实际决策时钟也未替换成理想500 Hz：前四窗各1000行、后两窗各999行，保存的最大决策间隔为5.049071 ms，仍在原6 ms覆盖界内。另一个位置同步器时钟`common_time`在六窗分别重复22／32／62／36／31／14次，没有下降。它不是W的采样时刻；附加结果仅用它替换谐波相位参考，保持原决策权重和趋势列，不做重排、插值或延迟拟合。同步位置误差e未直接保存，本次不重建，`reconstructed_e=null`。

FF偏置比较的是**同一条命令**的生产解码值与原基线加理想整数注入：`epsilon=decode(applied)−(base_ff+nQ)`。A/B误差的半和为`epsilon_common`，半差为`epsilon_difference`。非零注入时用于选码的中点浮点请求另列，没有用它替代原基线来掩盖编码偏置。以下直接转录各窗的决策权重统计，单位Nm。

| 2 s窗序号 | 误差半和均值 | 误差半差均值 | 误差半差标准差 |
| --- | ---: | ---: | ---: |
| 1 | −.002416135 | −.000050546 | .000980960 |
| 2 | −.002465687 | +.000002784 | .000994553 |
| 3 | −.002390093 | +.000057467 | .001001846 |
| 4 | −.002475929 | +.000006490 | .001023592 |
| 5 | −.002477735 | +.000016963 | .001017721 |
| 6 | −.002447788 | +.000027072 | .001007360 |

误差半和的负均值与原单边截断编码方向相容；半差均值接近零，不表示其波动消失。生产解码的注入增量与nQ最大差为6.94×10⁻¹⁷ Nm，`epsilon_total−epsilon_base`最大差为8.33×10⁻¹⁷ Nm，说明追加整数码保留了原基线编码误差，只有浮点残差。这些量不是新增的实测共同力矩，也不证明编码偏置是振动根因。弹簧分项是主机请求，before/after估计是reported速度代理；实际native内部力矩和机械力矩仍为null。[固定方法与字段定义](/home/robot/.ros/dm_motor_optimization/20261116-resume/phase-executor/positive-response-preparation/METHOD.md)。

此次没有M0减振结论、参数调整或新运动。原正向来源与正式释放通过、五项平顺性失败、下一负向入场盒未达的结论保持；累计81／94，S19/Cfalse恢复状态不变。

## 15. 当前起点的H0/M0四模型完成，未显示一致平顺收益

以最新保存禁能位置`[5.9941768457,−338.1558346588,10.2807941437] rad`为共同起点，ROOT完成H0/M0各配old/AF的四例固定模型，C为−0.3 rad/s、总长21.6 s、无辨识注入。原H的K1000/HF25、τ=.5、native D=.805及host D=.25保持；M0仅改变FF线码选择，完整位置/速度/Kp/Kd字段保持。四个新模型均用相同q0、零初速度及原默认隐藏状态，不是对真实STOP后内部状态的重建，也不替代下一次实际入场核验。

四例一次运行约19.766 s完成，**完整来源、原11项风险和正式0.3 rad/s反向释放全部通过**；随后一次保存记录行为评分约3.608 s完成。old下H0、M0均未过A轴3–80 Hz及相对最差4 Hz频带两项平顺性；AF下四舍五入前的六项绝对门均通过。[本次模型结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/m0-current030-model-preparation/ROOT-CONCLUSION-001.json)、[四例模型结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/m0-current030-model-preparation/model-run001/RESULTS.json)及[独立行为评分](/home/robot/.ros/dm_motor_optimization/20261116-resume/m0-current030-model-preparation/behavior001/RESULT.json)。

下表是模型上报反馈按原0.8–5.3 s固定窗评分的结果，单位mrad；没有用模型truth替代反馈，也没有套用第14节的复系数投影方法。显示舍入到六位小数，原绝对门与严格数值比较均保留。

| 原平顺性指标 | old H0 | old M0 | AF H0 | AF M0 | 原上限 |
| --- | ---: | ---: | ---: | ---: | ---: |
| A轴3–80 Hz RMS | .535903 | .533969 | .067753 | .074837 | .500 |
| B轴3–80 Hz RMS | .107856 | .108112 | .070493 | .076262 | .500 |
| 相对位置3–80 Hz RMS | .476529 | .470867 | .077894 | .084660 | .500 |
| 相对位置25–38 Hz RMS | .058800 | .047377 | .040439 | .051106 | .400 |
| 相对位置最差4 Hz频带RMS | .461697 | .459772 | .029907 | .040012 | .300 |
| 相对位置峰峰值 | 2.050744 | 2.053277 | .762955 | .762956 | 3.000 |

old下相对3–80 Hz RMS数值由.476529变为.470867 mrad，最差4 Hz带由.461697变为.459772 mrad，但后者仍超门，B轴RMS和相对峰峰值数值更高。AF下M0的六项数值均高于H0，虽然仍在各绝对门内；其中峰峰值差仅为保存的5.58×10⁻¹⁰ rad，属于零比较容差下的数值方向，不是统计显著性结论。**这组结果没有显示跨两个内环模型的一致平顺收益，不能称M0减振通过。**

完整释放通过也不表示过程完全相同。B轴确认停稳时间在old下为H0 1.2 s、M0 1.3 s，在AF下为H0 0.9 s、M0 2.0 s；均处原5 s观察窗内，A/C均为0.55 s。所有原释放与平顺性叶分开保留，不用某一指标数值较低抵消失败或更长的停稳时间。

这是新起点、0.3 rad/s条件下的独立有限对照；旧EF的0.20场景M0/PDM1关闭结论及失败记录均未改写，见[历史§143](k20-k1000-control-20261110.md#143-仅ff码六模型完成两个固定候选按双内环判据关闭2026-11-14)。该模型阶段只进入M0节点的静态准备，**当时尚未选择新的硬件试次，也没有模型到硬件的性能资格**；当时累计81／94。后续节点和单条真机结果分别见第16、17节，不反写本组模型的判定。

## 16. M0节点构建及两例私域验证通过，首轮配置失败保留

ROOT完成一次依赖扫描和一次M0节点构建，约30.82 s、rc0、无stderr；新二进制为`f4aa9975…`，原H控制核心、FF适配器和编码器保持。此后未重建节点，也未重复既有14,408,878项纯检查。[实际构建](/home/robot/.ros/dm_motor_optimization/20261116-resume/m0-node-preparation/ROOT-BUILD-RESULT-001.json)与[控制器资格及范围](/home/robot/.ros/dm_motor_optimization/20261116-resume/m0-node-preparation/ROOT-CONTROLLER-QUALIFIED-001.json)均已保存；后者的`physical_admission=false`保持。

首轮正常和C故障私域例都在ARM前失败，尚未发布M0命令。继承参数为`friction_compensation_enabled=true`、比例0，而冻结适配器要求启用标志false且比例0，因此首次拒绝为固定H域不支持。每例记录START=1、模拟ENABLE=2、ARM=0、STOP=0；所属进程最终退出，模拟A/B禁能且释放租约，**不能称为成功STOP或来源验证**。原分析器随后因缺少ARM记录报`KeyError`，这两份失败及分析异常完整保留，见[首轮失败结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/m0-node-preparation/private-preparation/ROOT-FAILURE-CONCLUSION-001.json)。

ROOT另行选择新v2目录的两例；运行源码仅显式设置`friction_compensation_enabled=False`，原比例、夹具轨迹、时钟、超时和适配器拒绝条件均不变。分析入口另加ARM缺失时的明确不可用结果，不进入数值评分。修正后的两例均通过独立审计，输入未变、全部所属进程退出，模拟A/B最终禁能且无租约；每例均只有一次START、一次ARM、一次STOP和两轴模拟ENABLE。

| v2有限私域例 | 通过检查数 | 全部普通ACTIVE pair行 | 至少一轴实际改码的dispatch行 | 原生命周期结果 |
| --- | ---: | ---: | ---: | --- |
| normal | 58 | 11052 | 10988 | 完整21.6 s终点、C归零尾段及STOP通过 |
| C-compact-fault | 67 | 1784 | 1737 | 原C反馈年龄拒绝、永久撤除及独立STOP通过 |

Pair行包含ARM前的普通ACTIVE发布，因此不是单独21.6 s研究窗的行数。两例均完整写读146列，零丢行、零部分发布；基线/最终五字段、八字节及独立FF选码核验通过，最终ROS命令按各轴真实序号和同一控制tick连接，报告速度也与该tick保存的决策输入逐项相符。研究overlay始终为0，**M0改码是独立的FF编码变化**，不能据零overlay称M0未作用。[正常审计](/home/robot/.ros/dm_motor_optimization/20261116-resume/m0-node-preparation/private-preparation-v2/normal-M0-001/analysis001/RESULT.json)与[故障审计](/home/robot/.ros/dm_motor_optimization/20261116-resume/m0-node-preparation/private-preparation-v2/c-fault-M0-001/analysis001/RESULT.json)。

故障例在固定`tC+3.05 s`停止C紧凑反馈发布，故障前已观测2004条发生M0改码的轴发布记录。首次守卫仍为kind3／axis3／mask8，C反馈年龄为0.010917621 s，超过原10 ms门；随后保持取消、无恢复发布，A/B STOP确认与独立C夹具恢复按原流程完成。这个结果验证指定故障下的撤除路径，没有寻找更晚的期望失败或延长守卫。

两例的`gain_zero_rows`均为0，**未覆盖零增益旁路**；发布调用返回也不等于电机ACK。该环境为ROS域199的脚本夹具，没有CAN或机械对象，不给出M0真实力矩、平顺性、稳定性或相对H0改善结论。该私域阶段尚无M0真机试次，当时累计仍为**81次有限真机采集／94次使能尝试**，S19 source `bilateral_e002b290bc6dc7cc`、PID1203014和C反馈false、PID1203227保持，三轴禁能；后续实际结果见第17节。

## 17. M0单条真机来源与正式释放通过，五项平顺性仍失败

`M0-current-minus030-engineering-001`完成一次21.6 s真机运行，C为−0.3 rad/s、无辨识注入，原H的K1000/HF25、τ=.5、native D=.805、host D=.25保持；M0只改变FF线码选择。本次使用独立选择的入场盒和原有限STOP流程。保存生命周期为START=1、ARM=1、控制器STOP请求=1，A/B/C各有一次ENABLE请求；生产轨迹完整结束、记录合格、STOP确认，owner rc0且所属执行进程退出。三轴ENABLE属于**一次真实使能试次**，因此新增一次完整采集和一次使能尝试，累计为**82／95**。[原始运行结果](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/hardware/M0-current-minus030-engineering-001/result.json)中的评分待定字段是运行结束时快照，后验结论采用[独立完整审计](/home/robot/.ros/dm_motor_optimization/20261116-resume/m0-engineering-root/analysis001/RESULT.json)。

**完整来源、21.6 s覆盖、原正式0.3 rad/s负向释放、短/长工作点、禁能闭合及必需描述均通过，整体性能不通过。** 审计执行一次完整来源核验，输入未变、没有分析异常；研究轨迹10797行，M0最终命令证据与独立FF选码核验各10832个pair，ARM前普通ACTIVE行也保留。原H基线与M0最终五字段/八字节分开核对，最终命令按实际双轴序号、同tick输入及原有界CAN匹配方法闭合。研究overlay为0不代表M0未作用；该来源通过也不宣称CAN逐帧分配唯一、设备应用ACK或机械力矩已重建。

下表直接转录原相对`tC`的0.8–5.3 s窗，单位mrad，仅作显示换算和舍入；窗口和六项原阈值均未改。A轴通过不能抵消其余五项失败。

| 平顺性指标 | 本次M0 | 原上限 | 结果 |
| --- | ---: | ---: | --- |
| A轴3–80 Hz RMS | .474936 | .500 | PASS |
| B轴3–80 Hz RMS | .831988 | .500 | FAIL |
| 相对位置3–80 Hz RMS | .873802 | .500 | FAIL |
| 相对位置25–38 Hz RMS | .420374 | .400 | FAIL |
| 相对位置最差4 Hz频带RMS | .634386 | .300 | FAIL |
| 相对位置峰峰值 | 6.795845 | 3.000 | FAIL |

![M0单条真机六项原平顺性指标](assets/high-stiffness-20261116/m0-current030-smoothness.png)

图由同一份已审计JSON生成，没有重算原始数据；[SVG](assets/high-stiffness-20261116/m0-current030-smoothness.svg)。相对位置最差4 Hz带从10 Hz开始，3–80 Hz内最大谱点为11.5 Hz；这些有限窗谱描述不能识别新的闭环极点或证明振动根因。

正式释放的到速和停稳两部分都通过。释放前A/B/C有符号OLS速度分别为+.311215／+.303218／−.307800 rad/s，满足原方向与0.3±5%条件；三轴均无持续增长，分别在释放后0.55／0.60／0.55 s确认停稳。末半秒上报速度P95为.036630／.036630／.012210 rad/s，最大值为.061050／.061050／.036630 rad/s，原完整5 s观察门通过。停稳不抵消此前运动段的平顺性失败。

固定原点描述另行保留，不作去均值或逐窗重设原点：A/B的ACTIVE捕获原点为5.994176846／−338.155834659 rad，C计划原点为10.280794144 rad。在相对`tC`的2.55–14.55 s长窗中，固定原点相对误差`e_AB=(pA−originA)−(pB−originB)`均值为+.124105 mrad，未去趋势RMS为.799819 mrad，绝对P95为1.566812 mrad、最大绝对值2.860784 mrad。该窗A/C、B/C反向位移和的均值为−18.848879／−18.972984 mrad；这些是M坐标的运动学描述，未拟合时延或原点，不是标定后的机械Q、额外验收门或表中带通RMS。

最终独立恢复确认S19 source为`bilateral_5e8ca63effa7aba`、PID1208205，C反馈false、PID1208774，三轴禁能，S19/Cfalse恢复义务均闭合。最终禁能位置A/B/C为10.734391998／−333.416000982／5.525729179 rad，属于Cfalse恢复后的新快照，不替换评分所绑定的owner恢复快照。[最终恢复](/home/robot/.ros/dm_motor_optimization/20261116-resume/m0-engineering-root/FINAL-RESTORED-001.json)与[本条结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/m0-engineering-root/ROOT-CONCLUSION-001.json)。本条未建立下一物理入场盒，也没有自动重复选择。

本次没有同起点、同方向和同运动历史的H0真机对照，不能把它与旧H0单条记录作因果改善比较，或据释放通过宣称B尾振、FF量化根因或K1000低速振动已解决。M0尚未获得平顺性、FRF或K20–K1000全范围资格；后续外生码/相位编码辨识仍处离线设计阶段，不构成新的运动准入。

## 18. 单记录随机输入的九场景合成检验完成，单种子背景混淆仍保留

为减少跨多次运动的起点和背景变化，本轮另选单记录内改变外生输入的方法。计划在原H0背景上向A/B叠加反号整数力矩码，首选种子固定为2026111601，每次决策增量最多±4码；满幅名义单轴增量RMS为19.536 mNm，相邻跳变可达8码。渐入、渐出与全部切换历史保留，15.8 s后增量为零。本阶段只执行合成数据计算，没有运行整机模型或真机，也没有修改K或原保护条件。

估计对象是名义外生增量`u=n_A·20/4095`到同次控制消费的滤波速度差`w=f_A−f_B`的有效闭环响应。48个固定Laguerre基从记录起点连续传播，首滞后至少一拍；固定前8 s训练、后4 s留出，没有用留出输出重设状态或重新拟合。该响应包含控制器、内环和反馈路径，不能当作机械端口阻抗或全频稳定性证明。

ROOT一次执行9个预定场景，5项总检查均通过。稳定正例含强11.5/34.5 Hz周期背景、另一个11.8 Hz有色随机过程及白噪声，生成系统独立于估计基。其固定频率网格上的真值响应相对L2误差为4.9602%；留出预测RMSE从仅背景模型的.028823降到.005147 rad/s，MSE下降96.8106%。首选输入经背景投影后秩为48、条件数2.714。这些是合成恢复指标，不是机器人的振动改善率。

| 预定反例 | 本轮结果及含义 |
| --- | --- |
| 零响应、弱响应、留出时增益翻号、同拍非因果作用、额外1.5 s记忆 | 均未过有限证据门；没有自动调阶数、频率或幅值 |
| 输入方向与背景近共线 | 留出预测虽改善，秩降至47、条件数约1.82×10⁹，仍被拒绝 |
| 零响应，但固定背景恰等于首个输入的受迫波形 | 与正例无法区分，仍被接受；明确保留为假阳性 |
| 同一固定背景换第二个事先指定种子 | 留出MSE仅改善1.33%，未达到原5%门，且分段一致性失败 |

第二种子只用于合成反例。单条拟合不能自行证明输入与所有未解释扰动独立；本次没有计算真实置信区间，也没有把若干时间块当作独立物理重复。

该合成阶段随后选择把首选输入和冻结估计器接入原H0的old/AF两种模型，各一次完整21.6 s；实际结果见第19节。原11项风险、完整0.3 rad/s释放与六项平顺性分别判断，合成通过本身不授予硬件资格。[方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/METHOD.md)、[合成结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/actual001/RESULT.json)和[ROOT结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/ROOT-CONCLUSION-001.json)保留全部数值及假阳性。真实计数仍为82／95，三轴禁能。

## 19. 单记录随机码两模型完成，有限响应门通过但AF释放失败

ROOT使用已保存的首个种子2026111601输入，实际执行原H0的old/AF模型各一次完整21.6 s，再各完成一次固定估计。沿用第15节MC数值场景的q0与C负向0.3 rad/s时间律、原H及全部模型参数；该q0不是当前真实入场状态。本次仅叠加每轴最多±4码的反对称外生输入，1.3–2.55 s渐入、2.55–14.55 s满幅、14.55–15.8 s随机渐出；C在16.551 s实际应用原canonical零，终点仍为21.6 s。没有重跑无输入H0、第二种子或其他幅档。

**两例完整来源与原11项风险均通过，原释放及六项平顺性均已完成评分且没有分析异常。** 每例保存10799个实际控制端口行，从0.004 s至21.6 s；同tick输入、可用滤波速度差、H0基线与外生最终完整帧、逐轴实际应用序号分别核验。首两计划输入为零且没有外生发布，其缺失输出未补造；终点尚未应用的候选也单独保留。H0基线FF没有冒充实际external命令，模型应用身份不构成真机ACK或机械力矩证明。[模型完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/model-preparation/model-run001/RESULTS.json)保留全部来源和独立评分。

原平顺窗口仍为相对`tC`的0.8–5.3 s，下表单位mrad，原上限不变。old的A轴、相对3–80 Hz RMS及相对最差4 Hz带失败，AF六项通过；两种模型之间的差异不代表控制器减振收益。

| 原平顺指标 | old | AF | 原上限 |
| --- | ---: | ---: | ---: |
| A轴3–80 Hz RMS | .546070（FAIL） | .144975 | .500 |
| B轴3–80 Hz RMS | .198774 | .165879 | .500 |
| 相对位置3–80 Hz RMS | .523950（FAIL） | .269118 | .500 |
| 相对位置25–38 Hz RMS | .128898 | .186650 | .400 |
| 相对位置最差4 Hz带RMS | .462997（FAIL） | .150913 | .300 |
| 相对位置峰峰值 | 2.481958 | 1.718111 | 3.000 |

两例A/B/C释放前到速均通过，释放后均没有持续增长。old完整释放通过，A/B/C分别在0.55／4.25／0.55 s确认停稳；B末半秒上报速度P95为.036630、最大值.061050 rad/s。**AF完整释放失败：B在原5 s内未确认停稳，末半秒P95为.061050 rad/s，超过原.05门；最大值同为.061050，虽低于.1门也不能抵消P95失败。** AF的A/C仍在0.55 s确认停稳。原500 Hz尾段RMS风险门通过不替代这些完整释放条件，因此模型批次总门为false、运行返回rc1；这是已保存的数值失败，没有提前终止或自动重试。

估计继续使用48个固定、首滞后为一拍的Laguerre基，以及常数、线性和11.5/34.5 Hz背景项；输入历史从t=0连续传播。训练为`[2.55,10.55)`的4000个实际输出，留出为`[10.55,14.55)`的2000个实际输出，不插值、不用留出输出重新拟合。两例投影后的输入秩均为48、条件数2.713880；固定有限证据四门均通过，留出MSE改善原门为至少5%，训练两半响应相对变化原门为不超过.75。

| 模型 | 留出仅背景RMSE，rad/s | 留出联合RMSE，rad/s | 留出MSE改善 | 训练两半响应相对变化 |
| --- | ---: | ---: | ---: | ---: |
| old | .053297 | .051637 | 6.1327% | .446240 |
| AF | .023538 | .006899 | 91.4078% | .126599 |

上述改善是固定输出的预测误差变化，不是振动降低比例。保存的T只描述名义外生请求`u=n_A·20/4095`到同次可用滤波速度差`w=f_A−f_B`的条件闭环响应，包含原命令保持、错相、延迟和滤波路径；不是实际机械力矩到速度的裸对象FRF。本次没有独立的真增量响应、置信区间或单记录外生性证明，第18节种子锁定背景的假阳性仍成立。**有限响应门不覆盖完整释放、平顺性、稳定性或硬件准入，尤其不能覆盖AF的B轴释放失败。** [估计结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/model-preparation/estimation001/RESULT.json)、[冻结方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/model-preparation/ESTIMATION-METHOD.md)及[ROOT结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/model-preparation/ROOT-CONCLUSION-001.json)均保留这些范围。

随后只选择一个提前结束外生输入的变体：首个种子的14.55 s前缀保持，从14.55 s起令附加码与包络为零，去掉原末1.25 s随机渐出；原H、C归零和21.6 s终点保持。这不是令最终FF为零或提前STOP，其独立实际结果见第20节。此次离线工作没有新增真机动作，累计仍为82次完整采集、95次使能尝试，三轴禁能；第17节M0真机的五项平顺性失败保持。

## 20. 14.55 s提前结束附加码：两模型完整释放通过，原平顺失败保留

ROOT完成一次独立构建及old/AF两例21.6 s模型，批次rc0。唯一输入变更是首种子计划index 7275起（14.55 s）令包络和A/B附加码归零；此前7275行及完整10801行时钟保持，原q0、H0、模型状态初始化、C负向0.3 rad/s轨迹、在途命令和16.551 s实际C归零时刻均不改。C++只更换固定输入散列，没有修改控制器或编码算法。每例完整来源、原11项风险及原正式释放均通过，原六项评分也已完成，无分析异常。[实际完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/early-zero-model-preparation/model-run001/RESULTS.json)与[本次ROOT结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/early-zero-model-preparation/ROOT-CONCLUSION-001.json)保留原失败和本次独立身份。

两例三轴释放前均满足原方向与0.3±5%到速要求，释放后均无持续增长，A/C均在0.55 s确认停稳。B轴的结果如下，完整5 s观察及原P95≤.05、最大值≤.1 rad/s门保持。

| 数值场景 | 原随机渐出：B确认停稳 | 提前结束：B确认停稳 | 提前结束：B末半秒P95／最大值，rad/s | 本次完整释放 |
| --- | ---: | ---: | ---: | --- |
| old | 4.25 s | 1.25 s | .036630／.061050 | PASS |
| AF | 5 s内未确认 | 1.60 s | .036630／.061050 | PASS |

原0.8–5.3 s平顺窗口位于保留的输入前缀内，本次保存六项数值与第19节一致：old仍有A轴3–80 Hz RMS .546070 mrad、相对3–80 Hz RMS .523950 mrad、相对最差4 Hz带 .462997 mrad三项失败，AF六项通过。提前结束随机尾输入后，这两个固定模型的B释放达到原门；这不代表运动段振动修复、模型参数优化或真机收益，也不覆盖第17节M0真机的五项失败。

本次没有重做合成或响应估计。ROOT随后完成一次独立[前缀比较](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/early-zero-model-preparation/prefix-comparison001/RESULT.json)，两组全部通过：各7273行实际决策端口、H0基线和控制行，7275行状态，以及切界前21824行RX和21824个实际应用事件均逐字段相同；每组另有一个跨切界的旧在途命令，其命令归属和应用身份相同，没有要求后续反馈相同。保存的六项评分也完全相同。因此可引用第19节旧T在同一训练/留出前缀的条件结果，**这不是新估计或独立重复证据**。此前单种子背景假阳性、非机械力矩端口和无稳定性证明的范围保持。没有新增真机采集或使能，累计仍为82／95。

## 21. 非均匀决策时钟：六例连续时间辨识合成验证通过

真机决策周期并非恒为2 ms，不能直接压缩漏周期或把不均匀输出当成等间隔记录。本轮采用48维连续Laguerre基，衰减率固定为100/s：在每个实际决策时刻，先按上一个实际请求的保持时间传播状态，再记录本次输出与基状态，最后更新输入。基状态只从记录起点初始化一次，没有同拍直通、输出插值或训练/留出边界重置。该定义是软件请求端口，不声称两轴物理接收或力矩保持同步。

ROOT一次执行三种预定时钟，各含独立稳定真响应与零响应反例，共六例；另作四个固定间隔的矩阵指数核对及一次均匀时钟预测比较。总计算约1.56 s，五项总检查全部通过。输入仍为第20节同一提前结束表，背景包含固定周期项、有色随机过程及白噪声；连续真值由独立二阶系统产生，未用估计基生成正例。

| 合成时钟 | 实际决策行数 | 训练／留出行数 | 输入条件数 | 正例响应相对误差 | 正例留出MSE改善 | 零响应反例 |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| 固定2 ms | 10801 | 4000／2000 | 275.31 | 2.75% | 99.00% | 拒绝 |
| 1.7–2.3 ms循环抖动 | 10801 | 4000／2000 | 55.51 | 1.91% | 99.24% | 拒绝 |
| 三处间隔增至10 ms | 10789 | 3996／1996 | 276.38 | 2.83% | 99.01% | 拒绝 |

三种输入的投影后秩均为48，原条件数、留出改善和训练两半一致性门保持。抖动例含2700次重复表槽和2700个跳过表槽；漏周期例没有补造缺失输出，其中14.548–14.558 s的间隔跨过计划退出点，旧请求一直保留到下一实际决策才归零。该处理保留实际保持历史，不把14.55 s表归零当作在途命令已撤销。

四个间隔的状态转移与独立矩阵指数最大绝对差不超过1.58×10⁻¹⁵。均匀时钟下，新连续基与原离散基各自拟合后的留出预测差，仅为真增量RMS的6.71×10⁻⁵；这核对的是预测，没有搬用旧系数，也没有把连续频响与采样频响混同。表中的响应误差和预测改善都是合成指标，不是机器人的减振率。

[冻结方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/clock-aware-preparation/METHOD.md)、[六例完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/clock-aware-preparation/actual001/RESULT.json)和[ROOT执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/clock-aware-preparation/ROOT-CONCLUSION-001.json)保留全部数值。本轮未读取真实时钟或运行新硬件；真实控制器在变周期下可能呈时变，连续LTI模型仍需实际记录检验。单记录外生性、真实不确定性范围、闭环稳定性及减振收益均未因此证明，计数仍为82／95。

## 22. 当前起点正向两模型完整释放通过，old响应分段一致性未通过

为避免增加一次回位动作，ROOT另选当前禁能位置`[10.734391997914987,−333.4160009821199,5.525729179382324] rad`作为模型起点，以C正向0.3 rad/s运行。位置来自一次只读快照，未使能或移动电机。新场景保留原H0、K1000/HF25、固定提前结束输入表及全部模型参数，只改变起点与C方向；零初速度和默认内部状态仍是模型假说。C完整五字段计划逐行生成、编码并核对实际应用事件，16.551 s归零、21.6 s终点及5 s释放标准不变。

一次构建后，old/AF两例均完整运行，**来源、原11项风险和正向正式释放全部通过**，无评分异常。每例有10799行实际决策端口，6481对非零外生候选；A/B巡航严格负向、C正向，三轴释放前到速通过，释放后均无持续增长。A/C在0.55 s确认停稳，B在old／AF下分别为2.05／1.50 s；B末半秒上报速度P95均为.036630、最大值.061050 rad/s。不能把此前负向场景的响应直接搬到这个起点和方向。

原0.8–5.3 s窗的六项评分如下，单位mrad。old仍有三项失败，AF六项通过；模型完整释放通过不等于运动段振动解决。

| 原平顺性指标 | old | AF | 原上限 |
| --- | ---: | ---: | ---: |
| A轴3–80 Hz RMS | .551869（FAIL） | .145634 | .500 |
| B轴3–80 Hz RMS | .207253 | .166715 | .500 |
| 相对位置3–80 Hz RMS | .531538（FAIL） | .271982 | .500 |
| 相对位置25–38 Hz RMS | .128762 | .194124 | .400 |
| 相对位置最差4 Hz带RMS | .466128（FAIL） | .155152 | .300 |
| 相对位置峰峰值 | 2.806058 | 1.887710 | 3.000 |

随后仅对这两条已审计记录执行一次第21节连续时间方法的未知响应拟合，没有重跑模型、重用负向T或加入合成真值。实际整数模型时钟转换为时间，前两项只有已证明的零输入而没有补造输出；训练/留出均为原4000／2000行，48维、固定背景、原四项有限门保持。

| 模型 | 留出仅背景／联合RMSE，rad/s | 留出MSE改善 | 训练两半响应相对变化（上限.75） | 有限响应门 |
| --- | ---: | ---: | ---: | --- |
| old | .053469／.050335 | 11.3811% | .991698 | FAIL |
| AF | .023517／.006851 | 91.5134% | .107324 | PASS |

两例输入秩均为48、条件数275.31。old的留出预测虽然改善，分段一致性未通过，**该响应不能用作已合格的阻尼设计依据**。原来源、风险和释放通过不覆盖这项失败；估计执行rc0仅表示两例拟合均已完成。AF通过也只限本次条件模型，不提供实际力矩响应、置信区间、外生性或全带稳定性证明。没有因结果改窗、改频率、改阶数或放宽门。

[完整模型结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/current-positive-model-preparation/model-run001/RESULTS.json)、[模型执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/current-positive-model-preparation/ROOT-CONCLUSION-001.json)、[连续时间拟合结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/current-positive-model-preparation/ct-estimation001/RESULT.json)及[估计执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/current-positive-model-preparation/ROOT-ESTIMATION-CONCLUSION-001.json)分别保留这些判断。后续固定表研究节点的软件验证见第23节；没有由模型或拟合结果直接授予真机准入。真实计数保持82／95。

## 23. 固定表测量节点构建及两例私域验证通过

沿用原H0控制核心、K1000/HF25/τ=.5、native D=.805、host D=.25及全部来源、时效、完整命令和停机保护。节点在原H0完整命令上加入第22节选定表中的反对称整数码，每轴绝对值不超过4，14.55 s起归零；输入用于测量响应，没有增加反馈阻尼。全部10801个A轴码编译进固定表，B轴取其负值，不在运行时生成随机数或读取CSV。

ROOT完成一次节点构建；实际编译依赖与完整扫描一致，原H核心对象未变。随后一次有限纯检查通过11108项，独立比较全部10801对编译码与归档CSV精确一致。检查覆盖零输入整帧保留、完整五字段编码、时钟边界、重复与跳槽、低于完整增益时拒绝非零输入，以及第二轴计算失败时拒绝整对候选。纯检查构建有一条输出逗号分支的缩进提示，实际语义和24项边界记录通过；节点构建无警告，没有为消除样式提示重跑检查。

私域使用原隔离ROS域199与脚本反馈，执行两例，结果如下。这里的命令对是实际ROS发布及接收记录，未接入真实CAN或机械模型。

| 工况 | 原及新增检查 | 实际命令对 | 附加码非零的命令对 | 实际重复槽／跳过槽 |
| --- | ---: | ---: | ---: | ---: |
| 正常完整21.6 s | 63项通过 | 11050 | 6479 | 793／797 |
| tC+3.05 s中断C反馈 | 71项通过 | 1785 | 736 | 32／32 |

每例START、ARM和控制器STOP请求各一次，脚本A/B各一次ENABLE；所属进程全部退出，没有错误、漏行、部分发布或来源/编码核验失败。正常例完整覆盖14.55 s后附加码归零至21.6 s。故障例在中断前确有非零输入发布，首个故障是原C反馈年龄门，实际年龄11.7079 ms超过原10 ms阈值；输入撤除、不自动恢复、A/B独立STOP和脚本C恢复均通过。两例实际零增益行数均为0，不由此声称已覆盖该运行阶段。

原146列记录描述H0基线，新增126列记录描述附加码后的实际完整命令；同tick、输入来源、滤波值、目标序号及完整8字节逐行连接。时间以17位有效数字保存实际binary64值，槽选择按原浮点减法回放；重复槽保留、跳槽不补发，不能将其改写成理想等间隔输入。发布返回也不代表设备ACK或实际机械应用时间。

[构建结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/ROOT-BUILD-RESULT-001.json)、[有限检查及表一致性](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/ROOT-PURE-QUALIFICATION-001.json)、[两例私域结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/private-preparation/ROOT-PRIVATE-RESULT-001.json)和[软件资格](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/ROOT-CONTROLLER-QUALIFIED-001.json)已闭合。本节软件阶段未增加真实使能或采集次数；随后单次真机结果见第24节。

## 24. 固定附加码真机来源和释放通过，五项平顺性仍失败

`H0-current-plus030-code-001` 在原H0、K1000/HF25/τ=.5、native D=.805、host D=.25下完成21.6 s。C按+0.3 rad/s轨迹驱动，A/B约−0.3 rad/s；每轴最多±4个FF附加码，14.55 s起归零，C计划在16.55 s切换原完整五字段零命令；核验的实际零命令时刻为16.550852 s，保留完整5 s释放观察。这是响应测量试验，未增加反馈阻尼。

完整来源审计只执行一次并通过：10837对实际目标与146列H0基线、126列最终命令逐行连接；6481对的附加码非零。实际重复输入槽6次、跳过名义槽7个，均按原时刻保留；实际零增益行数为0。原反馈来源、完整编码、CAN因果候选、时效保护、C归零窗口与STOP均通过，输入文件未变。软件发布与CAN候选核验没有提供唯一设备应用应答或实测机械力矩。

原固定窗口为`tC+[0.8,5.3) s`，原门限不变，单位mrad：

| 平顺性指标 | 本次实测 | 原上限 | 结果 |
| --- | ---: | ---: | --- |
| A轴3–80 Hz RMS | .378736 | .500 | PASS |
| B轴3–80 Hz RMS | .675008 | .500 | FAIL |
| 相对位置3–80 Hz RMS | .822550 | .500 | FAIL |
| 相对位置25–38 Hz RMS | .591830 | .400 | FAIL |
| 相对位置最差4 Hz频带RMS | .505280 | .300 | FAIL |
| 相对位置峰峰值 | 5.071965 | 3.000 | FAIL |

相对位置主峰34 Hz，最差4 Hz频带从32 Hz开始；A/B各自主峰11.5 Hz。单次测量的起点、方向、历史和附加输入不同于此前M0及其他记录，不能把表中差值解释为减振收益。

正式释放通过。释放前A/B/C的有符号位置斜率为−.299875／−.300838／+.300255 rad/s，均达到规定速度；分别在.55／.60／.55 s确认停稳，无持续增长。A/B末半秒上报速度P95为.036630、最大值.061050 rad/s，C为.012210／.036630 rad/s。短、长工作点均通过，释放通过不覆盖运动段五项失败。

另保留固定原点同步误差，未在每窗重新归零：长窗`tC+[2.55,14.55) s`的`e_AB`有符号均值−.097236 mrad、未去趋势RMS .784855 mrad、绝对P95 1.530034 mrad、最大绝对值3.306718 mrad。这些是运动学描述，不是已标定机械刚度或独立输出侧精度。

本次一次START、一次ARM、一次控制器STOP，A/B/C各一次ENABLE，计为一个使能试次；累计83次有限采集、96次使能尝试。S19恢复为`bilateral_e5bb948defa5a1bf`、PID1214919，C恢复周期反馈、PID1215115；三轴禁能，两项恢复义务关闭。最终保存位置A/B/C为5.996847175／−338.153164330／10.277822495 rad，未据此自动选择下一物理试验。

[完整审计](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/engineering-root/analysis001/RESULT.json)（SHA256 `81ecf6b3e229fed111684588a63ce307fce396a5a332a289812d47cfc0b19e37`）、[结论与原指标](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/engineering-root/ROOT-CONCLUSION-001.json)、[次数依据](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/engineering-root/ROOT-ACQUISITION-CONCLUSION-001.json)、[最终恢复](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/engineering-root/FINAL-RESTORED-001.json)。

## 25. 真实记录的条件响应拟合通过四项有限检查

只处理第24节已通过来源审计的实际输入输出，没有重跑来源、性能评分、模型或合成试验。输入直接取实际每行的`n_A`，名义端口`u=n_A·20/4095`；输出取同tick、追加命令前已消费的滤波速度差`w=f_A−f_B`。沿用48阶、λ=100 s⁻¹连续时间基与原背景、正则化和四项门限，按相邻原始binary64控制时刻之差推进上一行输入保持的状态，不重选输入表、不重采样、不补造输出。

全部10837行保留，实际控制间隔最小.344354 ms、最大4.134187 ms。训练窗`tC+[2.55,10.55) s`有4000行，留出窗`[10.55,14.55) s`有2000行；行数是实际结果，未强制补齐。窗口间不清状态，分段点仍为6.55 s。

| 固定检查或描述 | 本次结果 | 原要求 |
| --- | ---: | ---: |
| 去除背景后的输入秩 | 48 | 48 |
| 输入条件数 | 60.728420 | ≤1000000 |
| 留出MSE相对改善 | 28.4785% | ≥5% |
| 两半训练响应相对差 | .702124 | ≤.750000 |
| 留出背景模型／联合模型RMSE | .055537／.046967 rad/s | 描述项 |

一次估计完成，四项有限门均通过，所有输入哈希再次核验一致。两半响应差虽在门内，仍有约70%的相对变化；留出MSE改善是预测误差改善，**不是振动减少28.5%**。原五项平顺性失败、旧模型的分段一致性失败和历史释放失败保持。

该响应包含原H0闭环、滤波和软件输入时序，不能再把H0串入一次，也不能称裸机械对象或实测机械力矩FRF。单种子背景混淆、测量误差及带外响应未知尚在；没有置信区间、真实不确定性上界或全带稳定性证明。它支持进一步离线筛选附加阻尼结构，尚未授予新控制器或真机资格。相关互联仍为`u=r−D_add·w`、`S=(1+T·D_add)⁻¹`，最终效果必须回到实际位置与完整释放验证。

[方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/METHOD.md)、[完整拟合结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/actual001/RESULT.json)（SHA256 `ce1d06b0f3efd1771e9d09e7c89337ca5dc603833fe55634c176530f6bfb33de`）、[实际行投影](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/actual001/PORT.csv)与[一次执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/ROOT-ESTIMATION-CONCLUSION-001.json)。

随后仅重现原两次半段拟合，补存此前未归档的两套系数与复响应；全训练系数直接读取原结果，没有重新拟合。两半输入秩均为48，条件数75.007603／58.128346；原分段差.7021235221447941精确复现，差为0，未新增留出评分。三条曲线来自同一记录，不能称为独立试次或置信区间。见[分段补充结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/split-response-preparation/actual001/RESULT.json)与[执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/split-response-preparation/ROOT-CONCLUSION-001.json)。

![三条条件响应和原六项平顺性](assets/high-stiffness-20261116/within-record-conditional-response.png)

图仅绘制已保存结果：上方为全训练及两半的条件幅相，灰带为原最差32–36 Hz带；左下放大25–38 Hz复响应，圆点为34 Hz；右下是原六项实测/门限比，虚线1为上限。相位按±180°显示，跳线不代表物理响应突变。拟合曲线的峰和原位置振动谱的峰不是同一个量，三条曲线也不是物理误差包络。[矢量图](assets/high-stiffness-20261116/within-record-conditional-response.svg)与[图源记录](assets/high-stiffness-20261116/within-record-conditional-response.sources.json)可独立导出。

## 26. 固定低阶阻尼筛选不可行，三条频域约束给出精确反证

选择一个固定四状态、两自由度结构，单次求解：

`D(s)=Σ c_i p_i/(s+p_i)`，`p_i=2π×[8,16,32,64]`，

`c=[θ₁,θ₂,−7θ₁−3θ₂,6θ₁+2θ₂]`。

它具有`D(0)=D′(0)=0`，连续表达式严格真有理，维持原名义静态K1000。双零限制渐近低频作用，不保证有限频率耗散或5 s释放；原D3模型释放失败没有被忽略。反馈仍为`u=−D w`，T已包含原H0闭环。

对第25节的三条条件响应，同时要求原1–80 Hz、0.5 Hz网格上的`Re(TD)≥−.02`，在32–36 Hz增强为`≥.05`。按条件连续模型，这分别给出网格上的`|S|≤1/.98`与`≤1/1.05`，即最多约2.04%的放大及目标带至少约4.76%的幅度抑制。这是本次新选的候选筛选要求，未修改原六项性能、释放或拟合门限。

另外，按实际相邻binary64时刻、完整10837行w作四滤波器的因果端点一阶保持回放，要求每行`|D w|≤4×20/4095 Nm`。当前样本已可用后才计算追加命令，首状态为0且窗口间不清状态。该上界只针对保存的w，不代表新反馈闭环的输出界，也没有模拟整数码、实际机械力矩或释放。

一次HiGHS线性规划包含6个变量、22159条不等式，目标为最小化`Σ|c_i|`。求解器在5次迭代后报告不可行；输入全部核验闭合，没有保存候选、重试、改极点或提高阶数。没有因此进入闭环极点检查、完整模型或真机。

随后只对原频域不等式寻找一个精确矛盾证据，没有再次求解LP、拟合或回放。按原运算顺序重建477条binary64约束，并将选中系数转换成精确有理数。首个找到的证据只需三条：

| 条件响应 | 频率 | 所要求的Re(TD)下限 | 非负加权系数（近似显示） |
| --- | ---: | ---: | ---: |
| 全训练 | 32 Hz | +.05 | 1 |
| 全训练 | 3.5 Hz | −.02 | 1.251521926 |
| 后半训练 | 21.5 Hz | −.02 | .958274581 |

将不等式写为`Aθ≤b`，这些非负权重使两列系数的加权和**精确等于0**，右侧却精确为负，约−.005804069854。于是得到不可能的`0≤−.005804…`。完整分子、分母与原浮点十六进制值均已归档；这证明这三条冻结频域约束本身已矛盾，反证无需使用4码回放幅限。

因此，本次固定结构及筛选要求不成立，有明确的跨频段冲突依据。**这不是对真实机械系统、所有阻尼结构或K1000可实现性的否定。** 3.5 Hz等处的条件拟合仍有前述测量与背景限制；精确代数不能把它变成真实频响。原真机五项平顺性失败保持，累计83／96，三轴禁能。

仅由上述证书还可推出：若目标下限保持.05，将非目标下限参数化为`−β`，则必须有`β≥.022626517797`，已超过原.02。这个数只是必要下界，并非优化问题的最优值，更不是实际必然放大率；`|S|`还取决于返回比的虚部。见[精确推导数值](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/certificate-preparation/NECESSARY-BETA-BOUND-001.json)。

[固定方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/METHOD.md)、[一次LP结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/actual001/RESULT.json)（SHA256 `5f117ce58a699fadaf24858ab9b0f8ca0407ce62ceac9e12e3d467beed12f7ba`）、[LP执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/ROOT-CONCLUSION-001.json)、[精确证书](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/certificate-preparation/actual001/RESULT.json)（SHA256 `e776180b30eead98d319c12c80507c5dada899020ee2d2b2b4626b7d51812dfc`）与[证书执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/certificate-preparation/ROOT-CONCLUSION-001.json)。

## 27. 同结构代价诊断：目标带改善伴随约26 Hz放大

为量化第26节的冲突，保持原四个极点、双零、三条T、32–36 Hz目标`Re(TD)≥.05`以及保存w的4码幅限，只将非目标下限写为`−β`，用一次三变量LP最小化`β≥0`。没有L1第二阶段或参数扫描；这是解释原失败的诊断问题，原.02要求继续保留，未用于授予新准入。

一次求解在7次迭代后给出`β=0.137020604354`，高于原.02；重新核验所有新约束及输入哈希通过。诊断点系数为`[.016431488510,−.109216879834,.212630219930,−.119844828606] Nm·s/rad`，名义直流与一阶残差约为2.78×10⁻¹⁷和−5.42×10⁻²⁰。原非目标要求仍有51个曲线/频点失败，原不可行结论与精确证书保持。

β不是放大率。以下直接读取该诊断点保存的复数`S=(1+TD)⁻¹`，是有限条件频域代数结果，尚未核验新闭环内部稳定：

| 条件响应 | 32–36 Hz的\|S\|范围 | 原网格最大\|S\| | 最大值频率 |
| --- | ---: | ---: | ---: |
| 全训练 | .901779–.931384 | 1.126832 | 26 Hz |
| 前半训练 | .903970–.951451 | 1.104267 | 26 Hz |
| 后半训练 | .907623–.921320 | 1.156675 | 25.5 Hz |

原.02要求的失败主要集中在18–28 Hz。保存w上的最大请求仅.004994788 Nm，低于4码上限.019536020 Nm；这个最小β诊断点的峰值未触及该幅限。该比较不能给新闭环或量化后输入上界，也不证明其他设计均不受幅度限制。

这使失败原因更具体：该四实极点结构对目标带有条件抑制，但会付出邻近频段响应增大的代价。该点仅归档为诊断，`candidate_saved=false`；未进入完整模型、闭环极点或真机测试，原六项平顺性及全K目标未通过。后续结构研究须继续保留原要求，不能把这个诊断解冒充通过的控制器。

[诊断方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/beta-tradeoff-preparation/METHOD.md)、[完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/beta-tradeoff-preparation/actual001/RESULT.json)（SHA256 `b92dabf3bd4291c79b9edeb46bebbd5208592a5487e79bf4dd79c28062a5de94`）、[一次执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/beta-tradeoff-preparation/ROOT-CONCLUSION-001.json)及[保存网格摘要](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/beta-tradeoff-preparation/ROOT-SAVED-GRID-SUMMARY-001.json)。

## 28. 四状态共轭极点方案也未通过必要频域筛选

另选一个固定结构，保留8／64 Hz两个实极点，另外两个状态组成34 Hz、阻尼比.15的稳定共轭极点对；分子为x²(theta0+theta1 x)，x=s/(2π·34)。仍保持严格真有理与DC双零，但只允许一个非零实零点，不能形成独立共轭零点对。复极点可能增加局部相位滞后，本次未预设它有减振收益。

只核原三条条件T、1:.5:80 Hz网格及原Re(TD)下限−.02／目标32–36 Hz的+.05。一次四变量、481行LP在2次迭代后报告不可行（status2）；输入与完整来源元数据闭合，无异常。477条原频率不等式已按binary64十六进制保存。

因此该固定族连必要频域条件也不成立，没有产生频域点，未继续FOH、4码幅限、完整模型或真机。该记录是求解器的有限不可行报告，本节没有另作精确证书；不能把第26节的精确证书移用给这个新矩阵，也不能推断所有五阶或其他控制结构不可行。累计真机计数仍为83／96，三轴禁能。

下一条有限结构假说允许一个非零共轭零点对，但单段、单seed辨识的限制仍需独立激励验证；不以不断升阶代替新的证据。

[固定方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/complex-pole-frequency-preparation/METHOD.md)、[完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/complex-pole-frequency-preparation/actual001/RESULT.json)（SHA256 `a52a24c5652e2403c008b80ea05c7dcbdd87f2d006f3fb001b48efdb9cd7b349`）、[执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/complex-pole-frequency-preparation/ROOT-CONCLUSION-001.json)和[原频率矩阵](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/complex-pole-frequency-preparation/actual001/FREQUENCY-MATRIX.csv)。

## 29. 五状态共轭零点假说未通过，转向独立激励验证

再作一次固定五状态必要条件检查：

`D(s)=x²(a+b x+c x²)/∏[1+s/(2π f)]`，其中`x=s/(2π·26)`，`f=[8,16,32,64,128] Hz`。

它保留DC双零与严格真有理，并首次允许一个额外共轭零点对。26 Hz只是归一化，三个实分子系数不强制零点为复数或位于左半平面，不能预称已有局部超前。五阶是容纳这组零点的最低分母阶数，不是实际减振所必需阶数的证明。

原三条条件T、全部1:.5:80 Hz网格及−.02／目标32–36 Hz的+.05要求保持。一次六变量、483行LP在3次迭代后报告不可行（status2）。输入哈希及原来源闭合，无异常；没有参数点，也没有调用零点求解。477条原频率行已完整保存。该结构连所选必要频域条件也不成立，未进入FOH、4码幅限、模型或真机。本节未另作精确证书，也没有自动升至七阶或扫描其他极点。

这轮三种固定结构的失败只限定相应结构与现有条件响应，不能推广成K1000不可能。原辨识仍来自同一段随机激励，两半响应差.702124，缺乏逐点不确定性。后续优先增加独立输入记录，以检查冻结响应在新数据上的预测能力。

已选原先生成但未上机的第二条伪随机序列`seed=2026111602`，保持每轴±4码、14.55 s起归零和21.6 s总时长。一次纯输入转换完成10801行，前7275行逐字节保留，尾段只置零；非零行6481，原训练区间中有1960行的符号不同于第一条序列。没有重新生成随机数、筛选多个seed或按响应择优；序列不同本身不证明统计外生性。

最新只读检查确认三轴禁能，A/B/C为5.996847175／−338.152782854／10.277822495 rad。B接近原负向行程边界，下一模型场景选择C−.3 rad/s；保持原H0、完整五字段C归零、5 s正式释放及全部原风险/平顺性门，先准备old／AF两个模型。该场景同时改变方向、位置和历史，不是旧正向记录的配对重复；尚未授予真机准入，真实计数保持83／96。

[固定方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/five-state-frequency-preparation/METHOD.md)、[五状态结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/five-state-frequency-preparation/actual001/RESULT.json)（SHA256 `1ee38c6bc7d0332c1775fb657931a06b2606a6b65564eb22c0b08d98dc02044a`）、[执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/five-state-frequency-preparation/ROOT-CONCLUSION-001.json)、[第二序列输入核验](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/input001/RESULT.json)及[下一模型场景选择](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/ROOT-MODEL-SELECTION-001.json)。

## 30. 第二序列负向两模型完成，来源和释放通过，old四项平顺性失败

从第29节选定的实际禁能起点，使用第二序列、C−.3 rad/s、原H0及原old／AF参数完成两例21.6 s模型。原机械连接偏置没有重新置零，新起点产生的预载及默认内部状态仍是模型假设。输入A/B反号定义未随C方向翻转；14.55 s附加码归零与16.55 s完整C零命令分开，后者在模型16.551 s实际应用。

一次新程序构建无警告，实际依赖只替换模型入口源码。两例均完成691201个32 kHz物理状态、10801个主记录点及10799个控制对，完整来源、全部11项风险及正式负向释放通过；没有新增响应拟合。B巡航按原负向工况要求严格为正，保留A/C原生角度和B连续角度边界，未用绝对速度掩盖方向。

原`tC+[.8,5.3) s`窗口，单位mrad：

| 平顺性指标 | old | AF | 原上限 |
| --- | ---: | ---: | ---: |
| A轴3–80 Hz RMS | .552006（FAIL） | .130433 | .500 |
| B轴3–80 Hz RMS | .209801 | .153602 | .500 |
| 相对位置3–80 Hz RMS | .521359（FAIL） | .244443 | .500 |
| 相对位置25–38 Hz RMS | .121915 | .166947 | .400 |
| 相对位置最差4 Hz带RMS | .464420（FAIL） | .121574 | .300 |
| 相对位置峰峰值 | 3.244046（FAIL） | 1.717044 | 3.000 |

old相对位置主峰65.5 Hz，AF为32.5 Hz。模型间分歧保留，不能选择通过的AF来覆盖old失败，也不能把这些模型峰值当成最近真机34 Hz响应的证明。方向、起点和输入与前次同时变化，表中数值不构成减振对照。

| 正式释放 | old | AF |
| --- | ---: | ---: |
| 释放前A/B/C有符号位置斜率，rad/s | +.298685／+.300414／−.300936 | +.298259／+.298831／−.298307 |
| A/B/C停稳确认时间，s | .55／3.20／.55 | .55／3.50／.55 |
| B末半秒上报速度P95／最大值，rad/s | .036630／.061050 | .036630／.061050 |
| 三轴达到规定速度、无持续增长 | PASS | PASS |

两例均保留完整5 s释放观察。释放通过不覆盖old四项平顺性失败，也不授予真机资格。累计真实采集／使能次数仍为83／96。

[完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/model-preparation/model-run001/RESULTS.json)（SHA256 `7857aded16240f2df1116826c40548f3428d22f7634f1ab940c4515156f7669e`）、[执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/model-preparation/ROOT-CONCLUSION-001.json)、[冻结方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/model-preparation/METHOD.md)与[10801行C计划核验的复用说明](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/model-preparation/ROOT-C-PLAN-CODEC-REUSE-001.json)。

## 31. 第二序列节点纯检查及冻结响应比较的代数检查通过

第二序列测量节点已完成一次构建，编译无警告，实际依赖只将原六件本地源码换为新路径；其中四件字节相同，其余只更新case、表身份及整数数组。原H0控制核心、时钟、完整命令、两种记录接口和保护保持。一次有限纯检查通过11108项，独立逐行核对全部10801对编译码与选定CSV精确一致，含原24个浮点边界观察；正常／C反馈中断两例私域流程也已完成，分别通过原63／71项检查：完整运行记录11047对命令，其中6481对有附加码；中断例记录1787对，其中735对有附加码，首个C反馈龄期故障为10.9475 ms，原撤除与STOP通过，所有测试进程退出。两例均无丢行、无部分对、无数值或精确连接失败。私域没有真实CAN，零增益实际覆盖仍为0；尚未部署或重新使能真机。

另已在新数据前冻结旧全训练48维β的迁移比较：只允许在新训练`[2.55,10.55)`内估计两份原六列背景；β的幅值、符号、时延均不更新，新留出`[10.55,14.55)`不拟合任何参数。固定改善门为`1−MSE1/MSE0≥.05`；零分母返回未定义并拒绝，不加任意小量。

该比较程序的一次有限代数检查通过：三个预定场景分别精确得到改善1、−3和未定义；后两者的迁移门均拒绝。四个无效输入在OLS前被拒绝，实际共执行6次背景OLS，输入数组保持不变。这里使用确定性合成矩阵，只检验比较代数；没有重测CT时钟、读取新真机记录或证明旧β已能跨工况预测。

后续实际迁移还须单独验证完整来源、实际非均匀时钟与输入历史。迁移结果、原释放、六项平顺性及任何后来另选的新T四门必须分别报告，不能互相替代。

[节点构建](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/node-preparation/ROOT-BUILD-RESULT-001.json)、[有限纯检查与全表一致性](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/node-preparation/ROOT-PURE-QUALIFICATION-001.json)、[冻结迁移方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/frozen-transfer-preparation/METHOD.md)及[代数检查结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/frozen-transfer-preparation/ROOT-CONCLUSION-001.json)。


## 32. 第二序列负向真机完成，释放通过，五项平顺性仍失败

使用事前固定的seed2026111602、每轴最多±4码反对称输入、14.55 s附加码归零、C−.3 rad/s和原K1000／高频25／τ.5 s。原生D.805、主机差模D.25及摩擦补偿关闭保持；没有新增反馈控制器。新节点的正常／C故障私域、实际源码导入、负向完整释放接口、现场位置盒及B/C寄存器核验均先于唯一START。

一次21.6 s真实采集正常完成，未触发运动／电机保护。完整36件归档的一次来源审计通过，保存10836对实际命令，其中6478对含非零附加码；尾部归零记录3525对，实际重复18槽、跳过21个标称槽，全部保留。research记录10797行。原完整CAN候选集合、C源、撤除、STOP及双份trace连接均通过；CAN归属不是唯一设备应用时刻，仍没有设备ACK或真实力矩重建。

原`tC+[.8,5.3) s`窗口，单位mrad：

| 平顺性指标 | 实测 | 原上限 | 结果 |
| --- | ---: | ---: | --- |
| A轴3–80 Hz RMS | .471814 | .500 | PASS |
| B轴3–80 Hz RMS | .868849 | .500 | FAIL |
| 相对位置3–80 Hz RMS | .927376 | .500 | FAIL |
| 相对位置25–38 Hz RMS | .513419 | .400 | FAIL |
| 相对位置最差4 Hz带RMS | .614504 | .300 | FAIL |
| 相对位置峰峰值 | 6.538896 | 3.000 | FAIL |

相对位置及B主峰11.5 Hz，最差相对4 Hz带从10.5 Hz开始；A/C主峰6.5 Hz。与前次正向记录的34 Hz主峰不同，但方向、起点、输入和历史同时改变，不能据此识别新的固有频率、否定旧响应或给出减振率。

| 原正式释放指标 | A | B | C |
| --- | ---: | ---: | ---: |
| 释放前有符号位置斜率，rad/s | +.309661 | +.305002 | −.308278 |
| 停稳确认时间，s | .55 | .55 | .55 |
| 末半秒上报速度P95，rad/s | .036630 | .036630 | .012210 |
| 末半秒上报速度最大值，rad/s | .061050 | .061050 | .036630 |

三轴达到规定速度、无持续增长，完整释放正式通过。实际完整C零命令为`tC+16.550701476 s`，到最早轴STOP仍有5.050264 s；附加码归零与此C零命令分开。短/长工作点与必需描述通过。原固定ACTIVE原点的12 s长窗相对误差均值+.114096 mrad、未去趋势RMS .872294 mrad、绝对P95 1.786517 mrad、最大3.121037 mrad；未重新调整原点。

原S19恢复为source `bilateral_d9fa2823139416c7`、PID1220853，C周期反馈PID1221065，三轴禁能，两项恢复义务关闭。最终A/B/C位置为10.737062327／−333.412949178／5.522872925 rad。累计84次完整采集／97次使能尝试；同一试验的三轴ENABLE计为一次尝试。释放和来源通过均不覆盖五项平顺性失败。

[完整审计](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/node-preparation/engineering-root/analysis001/RESULT.json)（SHA256 `e4a4ff977790eb14af4a961d86ac2ae0f39377385ecde8867a642f443e9dea90`）、[执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/node-preparation/engineering-root/ROOT-CONCLUSION-001.json)、[最终恢复](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/node-preparation/engineering-root/FINAL-RESTORED-001.json)及[原负向审计方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/node-preparation/actual-audit-preparation/NOTES.md)。

## 33. 冻结旧响应在独立记录上的预测改善5.43%，未形成减振资格

新数据前已选定旧正向记录的全训练48维β、原CT48／λ100历史和比较方法。实际比较保留全部10836行及39行pre-tC历史，相邻实际时差为.138579–4.711634 ms；使用前一实际`n_A/4`传播，不重采样、补跳槽或在窗口处重置。C方向改变不翻转输入、输出或β。

β全程固定；只在新训练`[2.55,10.55)`内分别估计两份原六列背景，列为常数、线性趋势与11.5／34.5 Hz正余弦。训练3998行，留出`[10.55,14.55)`为1999行；留出不更新任何参数。ROOT一次比较完成，实际背景OLS恰为2次，响应系数、两半和留出拟合均为0次，数组与所有输入哈希前后不变。

| 新数据预测误差 | 仅背景 | 冻结旧响应＋训练背景 |
| --- | ---: | ---: |
| 训练RMSE，rad/s | .06989908 | .06741531 |
| 留出RMSE，rad/s | .07243465 | .07044190 |
| 留出MSE，(rad/s)² | .005246779 | .004962061 |

预定指标`1−MSE1/MSE0=.0542652309`，即5.426523%，通过原5%门；余量仅约.427个百分点，未计算置信区间。冻结输入贡献的留出RMS为.03273982 rad/s，这是预测分量，不是被消除的振动。

这条独立输入记录增加了条件预测证据，但尚无逐频点幅相误差界、机械FRF或鲁棒稳定性资格。位置平顺性与这里的滤波速度差预测使用不同窗口、不同量；第32节五项真实失败保持。原背景本就包含11.5／34.5 Hz，不能根据新位置峰改背景或挑选窗口。随后另行选择的一次原CT48估计见第34节；其失败与本节冻结预测结果分别保留，尚未选新反馈D或追加真机试验。

[冻结迁移方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/frozen-transfer-record-preparation/METHOD.md)、[完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/frozen-transfer-record-preparation/actual001/RESULT.json)（SHA256 `e36bbacbcc7d0ce7a5bc1f573e0a1c6d228d49f591baee18e288a667c9e4c91d`）与[ROOT结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/frozen-transfer-record-preparation/ROOT-CONCLUSION-001.json)。

## 34. 新记录重新辨识未通过留出与分半检查

在第33节冻结预测完成后，另行选定一次原CT48估计，保持λ100、48个基、ridge、背景、训练/留出窗口及四项阈值。输入仍从全部实际非均匀记录起点传播，保留39行pre-tC历史、重复和跳槽；未在训练或分半边界重置状态。原估计器实际调用一次，内部design及fit各三次，对应全训练和两个训练半段；留出拟合为零。三个β向量均已归档，输入前后哈希不变。程序正常完成不等于辨识通过。

| 原辨识检查 | 旧正向记录 | 新负向记录 | 原要求 | 新结果 |
| --- | ---: | ---: | ---: | --- |
| 残差化输入秩 | 48 | 48 | 48 | PASS |
| 条件数 | 60.7284 | 36.7653 | ≤10⁶ | PASS |
| 留出MSE改善 | 28.4785% | .762824% | ≥5% | FAIL |
| 两半响应相对差 | .702124 | 1.131388 | ≤.75 | FAIL |

新训练3998行、留出1999行，两半分别2000／1998行。仅背景与联合模型的训练RMSE为.06989908／.06551990 rad/s，留出RMSE为.07243465／.07215785 rad/s；新估计输入贡献的留出RMS为.02604972 rad/s。训练误差下降没有转化为足够的留出预测改善，且两半响应差超过原门。满秩和条件数通过排除了原规则定义的矩阵退化拒绝，但不能确定原因是信噪比、时变、背景混淆还是模型偏差。

第33节的5.43%使用事前冻结的旧β，本节的.763%使用新训练拟合的β，是两个不同估计程序的结果。不得用较好者覆盖另一个，也不能把新留出当成此前完全未查看的独立验证数据。新响应只保留作诊断，不纳入合格不确定性集合或反馈D选择；旧四门通过也不代表机械FRF、逐频误差界或全闭环稳定证明。

![两条保存的完整条件响应及四项原检查](assets/high-stiffness-20261116/independent-seed2-full-response.png)

上图只显示已保存全训练响应的模与主值相位；橙色虚线为未通过验证的新拟合。没有重新拟合、生成CT状态、挑选频率或计算置信区间。方向、位置、输入和历史同时改变，曲线差异不构成单因素因果结论。

![两次实测六项原平顺性指标](assets/high-stiffness-20261116/independent-seed2-smoothness-v2.png)

上图每根柱按自己的原上限归一化，标签为实测mrad／原上限；两次均有五项失败。位置平顺性的原窗口为`tC+[.8,5.3) s`，与速度差预测窗口不同。最差4 Hz带起点分别为32／10.5 Hz；不能把两次不同场景作减振前后对照。仅将图例移出坐标区的第二版修正了末行标签遮挡，原版与绘图来源均保留，没有重新评分。

后续先准备一项固定4 ms随机码保持输入，峰值仍为±4码，两个原2 ms计划槽共享符号，以检查能否增加关注频带内的输入信息。该方向尚未完成有限表检查、模型风险和完整释放资格，不能直接上机；也不能据此宣称辨识失败原因已确定。当前没有新反馈控制器或新的真机准入。

[新估计完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/second-record-ct-preparation/actual001/RESULT.json)（SHA256 `17a6f4b098373da1a8e51b0ba6467e43d2d8c5c0bf46a696713239c836837b9d`）、[执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/second-record-ct-preparation/ROOT-CONCLUSION-001.json)、[冻结方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/second-record-ct-preparation/METHOD.md)、[响应图来源](assets/high-stiffness-20261116/independent-seed2-comparison.sources.json)与[平顺性图第二版来源](assets/high-stiffness-20261116/independent-seed2-smoothness-v2.sources.json)。

## 35. 固定4 ms输入表完成，关注频带内计划均方增加

选择唯一新seed2026111603，每两个原2 ms计划槽共享一个随机符号；一次抽取全部5401个符号，不按谱或拟合结果重抽、平衡或移相。沿用已核验父表的时间、渐入及逐行整数幅度，只替换符号，仍为`n_B=−n_A`、每轴最多4码。完整10801行中6481行非零，14.55 s起硬归零；该边界位于一个符号中间，也不延后。渐入过程中相邻槽可以因整数幅度改变而码值不同，4 ms并非每行实测保持时间。

输入生成与一次固定计划谱比较均完成，来源哈希前后不变，实际调用为随机向量1次、候选生成1次、FFT2次、比例计算1次，CT、拟合、模型和硬件均为0次。使用原`[2.55,14.55)`的6000个计划槽，不去均值、不加窗、不补点。单边DFT每bin均方为`|X|²/N²`，仅内部正频bin乘2；DC和Nyquist单列，Parseval检查通过。下表为`x=n_A/4`的频带均方占总均方比例，所有频带左闭右开，重叠部分不能相加。

| 计划频带，Hz | 旧2 ms seed2 | 新4 ms seed3 | 新／旧 |
| --- | ---: | ---: | ---: |
| [1,80) | 31.4336% | 56.9692% | 1.8124 |
| [3,80) | 30.2920% | 55.7758% | 1.8413 |
| [25,38) | 5.0257% | 10.6728% | 2.1237 |
| [32,36) | 1.5041% | 3.2142% | 2.1370 |
| [80,250) | 67.9263% | 42.2937% | .6226 |

两表平台总均方均为1；按单轴名义命令`u=n_A·20/4095`换算，均为.0003816561名义Nm²。新表的样本均值和Nyquist分量恰为零，这是首次固定抽样的结果，没有事后平衡。恒包络、无限长、等时保持的理想解析谱比`2cos²(πf·.002)`只是选取4 ms的依据；表中结果是这两个不同有限序列的描述，不是理想谱比、实测输出信噪比或减振率。没有以谱比设置新的通过门。

该输入提供了继续检查的具体依据。ROOT随后固定原old／AF两模型的新场景：只读新鲜A/B/C位置为10.737062327／−333.412949178／5.522491449 rad，C+.3 rad/s，保持K1000／高频25／τ.5 s、原生D.805、主机D.25及关闭摩擦补偿。C正向使A离开正位置界，同时B接近负界；模型必须检查原全程A/C绝对12.5 rad与B连续339 rad范围。没有先行回位或重置坐标，方向、位置和输入的共同变化也不构成配对对照。

本节只完成输入生成；新模型、节点及真机尚未完成资格检查。第34节辨识失败和第32节五项平顺性失败保留。后续两模型必须分别通过原完整来源、十一项风险和正式正向释放，六项平顺性另行报告，不由计划输入谱覆盖。

[输入及全部频谱结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/input001/RESULT.json)（SHA256 `d6310e9dde109d596ae12e4302c2d0e58c8f96e9261c94407b9ddd3eede8e23b`）、[一次执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/ROOT-INPUT-CONCLUSION-001.json)、[设计及适用边界](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/DESIGN-NOTE.md)、[实际位置读取](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/ROOT-READONLY-001.json)及[新两模型选择](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/ROOT-MODEL-SELECTION-001.json)。

## 36. 4 ms输入的双模型完成，AF释放失败，未进入真机

第35节选定的同一输入和新正向场景已各执行一次old／AF模型。两例均完成21.6 s，完整来源、全部十一项风险检查通过，三轴位置全程处于原范围。唯一模型批次返回1，整体资格失败：old正式释放通过，AF的B轴未在完整5 s观察内满足停稳要求。没有重抽seed、改变窗口或阈值来重试，也没有产生新的真机准入。

原`tC+[.8,5.3) s`平顺性窗口，单位mrad：

| 原平顺性指标 | old | AF | 原上限 |
| --- | ---: | ---: | ---: |
| A轴3–80 Hz RMS | .550344（FAIL） | .160799 | .500 |
| B轴3–80 Hz RMS | .232836 | .207233 | .500 |
| 相对位置3–80 Hz RMS | .546897（FAIL） | .319797 | .500 |
| 相对位置25–38 Hz RMS | .147622 | .201636 | .400 |
| 相对位置最差4 Hz带RMS | .457379（FAIL） | .156268 | .300 |
| 相对位置峰峰值 | 3.028158（FAIL） | 2.264218 | 3.000 |

old四项失败，相对主峰65 Hz；AF六项通过，相对主峰32 Hz。这些是两个条件模型的结果，与真实记录的11.5／34 Hz不能等同，也不能用AF平顺性通过覆盖old失败或AF自身的释放失败。

| 原完整释放指标 | old | AF |
| --- | ---: | ---: |
| A/B/C释放前有符号斜率，rad/s | −.301448／−.299940／+.298605 | −.297346／−.297698／+.297704 |
| A/B/C停稳确认时间，s | .55／4.05／.55 | .55／未确认／.55 |
| B末半秒上报速度绝对P95，rad/s | .036630 | .061050（FAIL，原上限.05） |
| B末半秒上报速度绝对最大值，rad/s | .061050 | .061050 |
| B末半秒位置斜率，rad/s | −.001205 | +.001252 |
| B末半秒位置范围，mrad | 1.144427 | 1.525902 |
| 三轴到速／无持续增长 | PASS／PASS | PASS／PASS |

两例的正式评分覆盖均完整，`formal_eligible=true`，并非来源缺失或分析器异常。AF的末半秒上报速度P95已超过原.05 rad/s，而停稳必须在余下所有滚动窗口持续满足原四个条件，因此停稳确认时间为空。末窗最大速度小于.1、位置斜率小于.02、位置范围小于.01，以及无持续增长，均不能替代这项失败。

原风险门另用500 Hz保存的模型真值速度，在`[21.1,21.6] s`求尾部RMS：old／AF的B为.012432／.013342 rad/s，均低于原.05门。正式释放使用原反馈样本和`[21.051,21.551] s`末窗的P95等条件。两者的信号、统计量和窗口不同，通过与失败不矛盾；这些数值也不能直接求“速度估计放大倍数”，或把失败归咎于单一量化原因。

编译器及实际依赖检查均通过：模型只替换单个fixture源；测量节点只替换六个本地源码/header路径，其余项目依赖及H核心对象保持，编译无警告。该节点尚未部署，纯检查、私域和硬件流程没有执行；后续纯检查源包只保留为未执行准备。当前先检查保存的B轴模型真值、反馈和控制记录，以明确释放失败的可检验解释。不会因输入谱改善就越过模型释放要求。

原S19与C周期反馈继续运行，三轴禁能，真实采集／使能计数保持84／97。新输入及两个模型并不构成K1000减振成功，也不支持K20–K1000全范围已经达标。

[双模型完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/model-preparation/model-run001/RESULTS.json)（SHA256 `ffa10195a3633716033e0187583d94b596df9d9c207158e1314b887c7cc6b8e2`）、[ROOT执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/model-preparation/ROOT-CONCLUSION-001.json)、[冻结模型方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/model-preparation/METHOD.md)及[节点实际构建](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/node-preparation/ROOT-BUILD-RESULT-001.json)。

## 37. 释放尾部存在间歇性物理运动，不能解释为纯量化假象

对第36节两例已完成模型各读取五份原记录，完整连接各2500个释放窗内B反馈样本。每条连接均核对原采样、接收、送达主机、控制决策和新／前一命令应用身份，5000条全部成功。此次只做一次保存数据描述，没有重跑模型、评分、P95、OLS、FFT或任何状态重建；原AF释放FAIL保持。

两个固定闭窗口为原完整释放`[16.551,21.551] s`及其末半秒`[21.051,21.551] s`。物理状态按模型时间选样，上报速度按原transport receive时间选样。末窗分别含250个保存的物理状态点和250个唯一B反馈包：

| 原末半秒的描述 | old | AF |
| --- | ---: | ---: |
| B物理速度RMS，rad/s | .01245687 | .01662826 |
| B物理速度绝对峰值，rad/s | .04419230 | .05428339 |
| B物理位置范围，mrad | 1.183391 | 1.253998 |
| 上报速度绝对值>.05的样本 | 7／250 | 14／250 |
| 上述样本比例 | 2.8% | 5.6% |
| 最长连续超限反馈段 | 7个样本 | 7个样本 |
| 该段首末接收时间跨度，ms | 12 | 12 |

这里的物理状态是保存的500 Hz点，不能排除点间更大峰值。两例超限反馈均为速度码2045，解码为−.06105006 rad/s；AF数量达到5.6%，解释了原末窗上报速度P95失败。两例最长连续段一样长，12 ms是包首末的接收跨度，不能称为物理速度持续超限时间。AF保存的物理速度峰本身也超过.05，故不能将全部间歇运动归为上报量化假象。物理峰值与原上报P95是不同指标，本节不以其中一个替换另一个。

![完整原释放窗的B物理运动、上报速度与控制命令](assets/high-stiffness-20261116/chip4-B-release.png)

![原末半秒的B物理运动、上报速度与控制命令](assets/high-stiffness-20261116/chip4-B-final_half_second.png)

图中可以观察到停住与短促移动交替；停住期间主机弹簧分量仍缓慢变化，随后发生约毫弧度的位移跳变。这提示应检查弹簧滤波状态与静摩擦的相互作用，但共现图不能单独证明原因，也不能直接解释实机11.5／34 Hz振动。完整5 s的物理速度RMS为old .02357373、AF .02355627 rad/s；完整窗的相近数值不覆盖末窗及原滚动停稳条件的差异。

全部图线使用原时间：RX按接收时刻、native命令按应用时刻、主机分量按决策时刻。B反馈采样与主trace物理状态位于同一模型tick，且中间没有物理积分；不过该时刻的物理转矩已在新命令应用前形成，不能把新tuple直接代入力矩公式解释同tick的转矩。电机内部MIT阻尼用`internal_velocity()`，对外反馈用另一条`velocity(time_)`路径；前者没有保存在这些记录中。上报速度、物理速度或主机滤波速度均不能替代实际内部估速来求所谓native阻尼力矩。

后续需要的最小信息是模型实际求值时使用的内部估速、弹簧状态及命令身份。当前图与诊断均未产生新的控制器或硬件资格；三轴继续禁能，真实采集／使能计数仍为84／97。

[保存数据诊断结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/saved-release-diagnostic-preparation/diagnostic001/RESULT.json)（SHA256 `e1ec076d8006b052b84469c4c3c4d58f300bbc0aca1f5d35f85eab478fc48e2f`）、[ROOT执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/saved-release-diagnostic-preparation/ROOT-CONCLUSION-001.json)、[诊断方法与信号边界](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/saved-release-diagnostic-preparation/METHOD.md)及[两图来源](assets/high-stiffness-20261116/chip4-B-release.sources.json)。

## 38. 冻结慢弹簧状态使AF释放通过，但改变了释放后的实际刚度

基于第37节的间歇运动，只对原AF模型做一次软件消融。原输入表、AF参数、起点、21.6 s时程、C计划、native／主机阻尼、量化与积分时序全部保持。在C完整零命令实际应用的tick 529632（16.551 s）之后，第一次整对控制提交tick 529664（16.552 s）冻结上一次已提交的慢LP状态。没有清零该值，也没有冻结整个弹簧输出；即时项仍随当前误差变化。

设冻结值为`x_f`，原误差为`e`，干预后的弹簧命令规律为：

```text
F = K [r e + (1−r) x_f],  K=1000, r=.025
∂F/∂e = rK = 25 Nm/rad
```

因此，这项干预保留了固定慢支路偏置，但释放后的增量直流刚度变成25。它是查因实验，不能作为仍满足原K1000静态刚度的控制器。

新模型一次完成，编译无警告，实际依赖只替换fixture及局部诊断弹簧header。原八份CSV在首冻之前的行及表头逐字相同；前缀行数分别为主trace 8276、五份控制／分量流各8274、events及RX各24827。全部10799次整对提交均有慢态观测；首冻及其后2525次提交的慢态binary64位完全相同，即时项输出复现误差为0。原完整传输、命令与十一项风险检查通过，输入哈希前后不变。

| 原正式释放指标 | 原AF | 冻结慢态消融 |
| --- | ---: | ---: |
| 完整释放 | FAIL | PASS |
| A/B/C停稳确认，s | .55／未确认／.55 | .55／.55／.55 |
| B末半秒上报速度绝对P95，rad/s | .06105006 | .01221001 |
| B末半秒上报速度绝对最大值，rad/s | .06105006 | .01221001 |
| B末半秒上报位置范围，mrad | 1.525902 | 0 |
| B末半秒上报位置OLS，rad/s | +.00125244 | 0 |
| B最大滑行偏移，mrad | 6.532769 | 6.532769 |
| B释放后100 ms包络绝对峰，rad/s | .02416698 | .03895600 |

三轴到速和无持续增长仍通过。最后一行保留了干预后变大的原描述量，不能说释放全过程每项都改善。原六项平顺性数值与AF完全一致，因为其固定`[.8,5.3) s`窗口在干预之前；它们没有验证冻结之后的频带性能。

![相同AF模型的原释放与慢态冻结对照](assets/high-stiffness-20261116/chip4-slow-freeze-comparison-v2.png)

在保存的物理轨迹中，冻结后的反复位移跳变消失，转矩及弹簧分量趋于固定值，原正式释放由FAIL变为PASS。干预前字节相同及实际状态记录使这成为固定模型中的软件干预证据。但它没有分离“停止慢态更新”“固定偏置”和“增量刚度降为25”的各自作用，不能单独判定真实机构的唯一振动原因。原K1000配置的释放失败仍保持，也不能把此图外推为实机11.5／34 Hz振动已解决。

本次仅运行一个模型，未重新生成输入、重新辨识或运行old模型，未产生硬件准入。三轴继续禁能，真实计数84／97不变。下一控制方向必须同时面对保留静态刚度、动态相位和释放稳定性的要求；不能把这项改变刚度的消融直接投入使用。

[完整消融结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-lp-freeze-ablation-preparation/run001/RESULT.json)（SHA256 `5e2787c92bff11caa45ee544d8a0182b602ed789bc25f895a6de8b8e821bcce0`）、[ROOT执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-lp-freeze-ablation-preparation/ROOT-CONCLUSION-001.json)、[消融方法与边界](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-lp-freeze-ablation-preparation/METHOD.md)及[图示来源](assets/high-stiffness-20261116/chip4-slow-freeze-comparison-v2.sources.json)。图示第二版只将长坐标标签分行，原版与数据保留。

## 39. 原生求值与物理积分观测确认：模型尾部反复突破静摩擦阈值

在第36节原AF模型中增加只读缓存，记录MIT力矩求值实际使用的内部估速、目标完整tuple，以及随后物理积分实际使用的限幅、执行器力矩和静摩擦分支。保持原弹簧实现与所有参数不变，一次完整运行后，八份原CSV和两份原JSON均与原AF逐字相同，因此沿用原评分，释放FAIL不变。

缓存覆盖原完整释放窗的160000个32 kHz积分区间，每区间只记录一次原生求值和原物理步，没有额外积分、反馈更新或重算控制。核对了实际起止时间、完整命令及应用tick、一步积分计数和连续性。随后只对这份保存记录描述一次，没有重跑模型或重新评分。

| 原物理积分实际分支 | 完整5 s | 最后.5 s |
| --- | ---: | ---: |
| 力矩请求被限幅的步数 | 0 | 0 |
| 从静止开始并突破静摩擦的次数 | 20 | 2 |
| 原运动分支中发生停止的步数 | 21 | 3 |
| 同一步停止后立即重新起动 | 0 | 0 |

这些分支标志可以重叠，不能相加视为互斥状态或物理持续时间。末半秒开始时已经处于一次运动中，因此末窗停止次数多于新起动次数并不矛盾。

模型静摩擦阈值为.121974677名义Nm。20次从静止起动时，实际drive的绝对值刚超过该阈值；完整窗内drive范围为−.126791至+.139183。原执行器缩放请求的实际限幅计数为0，对应限幅值7.84；drive是经过执行器动态后的另一物理量。**这些反复起动发生在静摩擦切换处，未由力矩限幅触发。** 阈值与内部动态仍是条件模型参数，没有由此次观测新辨识为实机数值。

实际native请求满足原公式 `P(p_ref−p_encoder)+D(v_ref−v_internal)+FF`，全部记录的分项和误差为0。P项为0；末半秒D请求项范围为−.053620至+.034072，FF为−.129426至+.148962。D项包含速度目标的驱动作用，这只是命令分量，不能称为分离后的实际物理阻尼力矩，也不能据其符号推断能量注入或耗散。物理drive还受原执行器动态影响。

32 kHz完整步记录的B末窗物理速度绝对峰为.05455412 rad/s；第37节500 Hz保存点为.05428339。采样网格不同解释了峰值差异，两者均保留原数值，不替换正式释放的反馈P95。

结合第38节冻结慢态的干预结果，这支持检查快、慢回复力与静摩擦的相互作用。它仍未证明实机11.5／34 Hz振动的唯一原因。下一项固定候选保留名义静态K1000及τ=.5 s，把高频刚度25改为75；更强快速回复力可能缩小跳动，但也可能激发高频振动。静态摩擦差除以刚度只是位移尺度，不能当成动态首停距离或一个编码器码内停住的保证。

[观测与原文件一致性结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/native-physics-observation-preparation/observed001/RESULT.json)（SHA256 `b057cb43f70f3a0410b6ec45627533769439a49778ea2e7503054bb65ed490a1`）、[保存记录描述](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/native-physics-observation-preparation/description001/RESULT.json)（SHA256 `acce5b5bb3b9cc670de012409bc22fbae7447873e449d4ad6b1b9da1ed045ec6`）、[ROOT执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/native-physics-observation-preparation/ROOT-CONCLUSION-001.json)及[缓存时序与信号定义](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/native-physics-observation-preparation/DESIGN.md)。

## 40. 高频刚度75候选在两模型中快速增长，约1 s触发保护

针对第39节的可检验假说，唯一候选把原比例r=.025改为.075，保留名义静态K1000、τ=.5 s、native D请求.805、主机D.25、原输入、两种模型、起点及C正向.3 rad/s计划。即时弹簧系数由25升至75，慢支路系数由975降至925；慢态照常更新，没有冻结。实际编译依赖只替换fixture，其余原SpringResponse、native和物理模型全部保持，构建无警告。

old与AF各运行一次，两例均在运动初段出现快速增长并触发原保护，未完成21.6 s。不是超时或输出量限制，也没有进入正式释放阶段。

| 原积分保存结果 | old | AF |
| --- | ---: | ---: |
| 失败tick | 32448 | 32320 |
| 对应模型时间，s | 1.014 | 1.010 |
| 已保存A物理速度绝对峰，rad/s | 5.592950 | 7.428629 |
| 已保存B物理速度绝对峰，rad/s | 6.977441 | 7.848555 |
| 已保存C物理速度绝对峰，rad/s | 3.680750 | 7.761402 |
| 模型子进程返回值 | 1 | 1 |

失败原因均为原“pre/post native estimated torque guard”：估算值非有限或绝对值大于10时拒绝继续。它是估算命令的保护，不能写成实际机械力矩达到10 Nm。触发本次保护的当前估算值在抛异常之前未存入峰值累计，因此不能用已保存的旧峰值反推出精确触发值。表中速度来自实际积分前缀，明显超过原风险速度尺度，足以拒绝该固定候选。

![HF75两模型在保护前的速度增长与已保存估算值](assets/high-stiffness-20261116/chip4-hf75-failure.png)

图中曲线为原500 Hz保存点，红虚线是独立记录的失败tick；最后保存点分别为1.012／1.008 s，未补齐到失败时刻。精确触发值未知，[绘图来源](assets/high-stiffness-20261116/chip4-hf75-failure.sources.json)保留两例原始引用。图示没有重新评分。

批次返回2，两个子进程均退出，所有前缀文件与失败原因保存，输入哈希保持。由于模型未完成，完整来源／十一项风险审计、正式释放及六项平顺性评分均未执行，不能标成这些评分已通过或已计算失败。此前HF25模型和慢态冻结消融结果不变。

**在当前两种条件模型和原阻尼下，单纯将高频刚度提高到75不可用。** 此次失败否定这一固定候选，不能推出所有保持静态K1000的结构都不可行。也不能为了检查尾部释放而跳过启动振荡或放宽保护。候选未进入节点部署或真机；真实采集／使能计数仍为84／97。

[两个失败模型及全部前缀](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/high-frequency75-model-preparation/run001/RESULTS.json)（SHA256 `6f78c30a8d4d509fb01aeb115efc51236516a1cfdf3b27f42799b55ada0299d0`）、[ROOT结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/high-frequency75-model-preparation/ROOT-CONCLUSION-001.json)、[固定候选与评分方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/high-frequency75-model-preparation/METHOD.json)及[实际构建](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/high-frequency75-model-preparation/ROOT-BINARY-001.json)。

## 41. 慢支路τ=2 s的双模型释放通过，旧模型三项平顺性仍失败

保持K1000／高频25和原阻尼、输入、起点、时序，只将慢支路时间常数从.5改为2 s。相同误差和慢态下，连续模型的慢态变化速率降为四分之一；这不意味着原Tustin离散递推的每一步增量恰好为四分之一。它不提高高频增益，但可能减慢同步或把振动延后。

准备时发现原SpringResponse构造器只接受τ≤.5 s。因而模型使用独立Tau2SpringResponse类，只在原参数域之外增加唯一τ=2值；其update、reference、reset及状态表达式逐字保留。实际依赖核对确认只替换fixture和该头文件，未修改生产头或生产参数范围。构建无警告，old／AF各完成一次21.6 s，输入前后哈希不变，参数来源、十一项风险及原完整五秒释放均通过。

| 原平顺性指标，mrad | τ2 old | τ2 AF | 原上限 |
| --- | ---: | ---: | ---: |
| A轴3–80 Hz RMS | .547389（FAIL） | .138892 | .500 |
| B轴3–80 Hz RMS | .236442 | .204559 | .500 |
| 相对位置3–80 Hz RMS | .539951（FAIL） | .287237 | .500 |
| 相对位置25–38 Hz RMS | .156613 | .185856 | .400 |
| 相对位置最差4 Hz带RMS | .461711（FAIL） | .148504 | .300 |
| 相对位置峰峰值 | 2.863493 | 2.049840 | 3.000 |

old三项失败，相对主峰65.5 Hz；AF六项通过，相对主峰32.5 Hz。原τ.5 old有四项失败，τ2只使原相对峰峰值跨过门限，并未消除其主导频带的波动。

两例三轴均在释放后.55 s确认停稳，末半秒反馈位置范围均为0，速度绝对P95与最大值均为.012210 rad/s。原τ.5 AF的B释放FAIL因此变为PASS，但释放全过程并非每项都改善：AF的B释放后100 ms包络绝对峰由.02416698升至.04227503 rad/s。新old／AF的B最大滑行偏移分别为7.295720／6.699664 mrad。

这保留了模型中渐近的名义静态刚度1000，区别于冻结慢态后增量刚度降为25的消融；但有限操作频率的动态刚度和响应速度仍有代价，不能仅凭名称称两端同步已改善。当前原五秒观察仅覆盖2.5个新时间常数，也不能排除晚于原窗口的再运动。随后完成的同步误差描述如下，连续释放至20 s（10τ）的结果见第42节；原五秒成绩单独保留。

[双模型完整新评分](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-model-preparation/run001/RESULTS.json)（SHA256 `862cf7533b466b6ff34647b4a127d95a8e4a991f7504a7cb2fc17e7f03473b16`）、[ROOT结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-model-preparation/ROOT-CONCLUSION-001.json)、[冻结方法与参数域扩展](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-model-preparation/METHOD.json)及[实际构建](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-model-preparation/ROOT-BINARY-001.json)。

同步代价已用四条保存轨迹各描述一次：`e=(q_truth1−origin1)−(q_truth2−origin2)`，方向为+1，使用各自实际捕获的固定原点，保留原浮点锚误差。没有重新锚定、去均值、去趋势、拟合或改变原评分。平台窗为原`[2.55,14.55) s`的6000个500 Hz样本；下表单位mrad。

| 同一模型的τ.5 → τ2 | old | AF |
| --- | ---: | ---: |
| 平台误差均值 | −.062054 → −.059326 | −.061682 → −.060870 |
| 平台未去趋势RMS | .610592 → .590515 | .372828 → .350412 |
| 平台误差绝对P95 | 1.114288 → 1.065785 | .720958 → .680128 |
| 平台误差绝对最大值 | 1.767021 → 1.638330 | 1.232541 → 1.284300 |
| 完整21.6 s保存点绝对最大值 | 3.108161 → 4.208176 | 3.683250 → 3.860793 |

固定平台的RMS与P95略有改善，但AF平台最大值及两模型全程最大值变大。因此不能称τ2在所有阶段都更同步。全程最大值只覆盖500 Hz保存点，不是32 kHz积分全部时刻的峰值；本次没有测量外载下的静态刚度或建立新的通过门。

[四条同步误差描述](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-model-preparation/sync001/RESULT.json)（SHA256 `0a9b2d83209f807f8b3ff98b9ddee6fc07a8cbb0d2ce3e770eb389fee711eece`）还保留原`[.8,5.3) s`短窗全部指标及原点、输入、计算方法和来源。

原弹簧请求的连续模型也显示操作频段代价：`K_req(s)=1000(1+.025τs)/(1+τs)`。在.5 Hz，τ.5／τ2的幅值分别约537.44／159.10 Nm/rad；在1 Hz约304.25／83.15 Nm/rad。两者静态极限都是1000、高频极限都是25，但τ2的中间频段明显更软。这是未缩放、未编码的主机弹簧请求传函，不包含native／主机阻尼、实际非均匀Tustin采样、延迟、执行器或闭环负载响应，不能称为实测机械刚度。[固定解析计算](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-model-preparation/ANALYTIC-DYNAMIC-STIFFNESS-001.json)保留四个频率的幅相数值；未新增模型或硬件运行。

## 42. τ2连续释放20 s通过，原记录和初次审核错误均保留

为检查τ增大是否仅把再运动推迟到原五秒窗口之外，同一old／AF模型各连续运行至36.6 s，实际C归零后的释放观察达20 s，即10个慢支路时间常数。保持原起点、物理和控制状态、原10801行输入表、C计划及全部时序；21.6 s处没有切换进程、拼接、状态重置或恢复检查点。新增7500次控制决策的附加输入固定为零。

两个模型子进程均一次返回0；各自八份原CSV的完整内容，包括原最后一行，均为新文件的逐字前缀。每轴物理积分观测1171201次、控制整对18299次，延长段记录22500次命令应用。全轨迹六项检查均通过：积分真值速度≤.8 rad/s、A/C位置绝对值<12.5、B位置绝对值<339、headroom裁剪为零、协议饱和为零、送达反馈速度≤.8 rad/s。原五秒释放、原十一项风险及平顺性成绩仅在完整前缀与来源不变后继承，未重定义原末窗。

初次分析误将H0成功时的说明字符串要求为空，因而在新增段首条记录停止审核；该错误发生时，两组模型已运行完成，新增滚动评分调用为0。实际编译的成功分支会设置说明“H0 exact original same-call pair; no quantizer reinterpretation”。修正仅改变这一审核条件，保留初次失败结果和全部原文件；随后只读保存数据完成检查，没有重跑模型。

| 新增释放检查 | old | AF |
| --- | ---: | ---: |
| 每轴半秒窗口数 | 300 | 300 |
| A/B/C合计窗口数 | 900 | 900 |
| 全部窗口覆盖与求值完整 | PASS | PASS |
| 全部窗口符合原静止判据 | PASS | PASS |
| 首个新增失败窗口 | 无 | 无 |

窗口终点从归零后5.05至20 s，间隔.05 s；每窗仍用原位置OLS≤.02 rad/s、位置范围≤.01 rad、上报速度绝对P95≤.05 rad/s及最大值≤.1 rad/s。保留全部1800窗的原结果，不用末点或均值覆盖中间失败。首次五秒评分没有重跑，old三项平顺性失败仍保持。

这排除了本次两条条件模型在所测20 s内出现新增静止窗口失败，不能证明无限期稳定，也不能替代真实机构的释放与平顺性测试。第41节的操作频段变软和同步峰值代价仍存在。

[保存数据恢复结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-long-release-preparation/analysis002/RESULTS.json)（SHA256 `fec94fcbfa661b92e82c0242996c26fe0b384cb64865a2cad8c129677168f815`）、[ROOT结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-long-release-preparation/ROOT-RECOVERY-CONCLUSION-001.json)、[冻结恢复方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-long-release-preparation/RECOVERY-METHOD.json)及[保留的初次审核失败](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-long-release-preparation/run001/RESULTS.json)。此次恢复模型调用0、构建0、原五秒评分0、六项评分0、新增窗口评分1800。

## 43. τ2独立研究节点构建与输入映射检查通过

模型释放通过后，准备独立研究节点 `TAU2-chip4-plus030-code3-001`，保留K1000、高频25、native D请求.805、主机D.25、摩擦补偿关闭、原±4码输入和21.6 s时程。该节点使用单独的τ2头文件与来源契约，仅在原参数域之外增加唯一τ=2值；递推和控制时序保持。生产S19及其参数文件未改变。

ROOT完成一次实际依赖扫描和节点构建，无警告，实际编译依赖与扫描一致。随后完成独立纯程序的一次构建、执行和全表核对：11108项有限映射检查、24项binary64边界观测及10801行编译表逐行比对均通过，全部源码和输入哈希保持。

这些纯检查覆盖命令映射、完整字段、码值及输入表；纯程序不调用弹簧递推，不能将结果称为τ2闭环稳定性验证。τ2实现另由实际节点依赖、参数契约及第41–42节模型记录绑定。

随后在隔离ROS域各执行一次原正常21.6 s与C反馈中断流程。两例分别通过64／72项来源及生命周期检查；实际记录11052／1783整对命令，其中6480／736对有非零附加码。没有丢槽、部分发送或数值／来源核对失败；重复与跳过的名义槽均按实际时刻保留，未补发。两例均在START之前只回读一次16项参数，类型、数值及时间顺序符合τ2配置；故障例首条错误仍为C反馈年龄检查，实际年龄约.010295 s。A/B各自STOP确认和所启动进程退出均通过。

隔离流程只有脚本化反馈，没有CAN设备或物理机构。两例未观察到gain-zero行，因此不宣称覆盖该分支；上述来源与通信结果也不代表实机减振通过。本节软件阶段完成时，累计真实采集／使能为84／97；后续实测见第44节。

[实际节点构建](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-node-preparation/ROOT-BUILD-RESULT-001.json)、[纯检查与全表比对结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-node-preparation/ROOT-PURE-QUALIFICATION-001.json)（SHA256 `fe50a4bf1fe4f0474f93c2a14be1e05ffdee16cbafec1da2c2dfac0841eb4f19`）、[纯检查范围](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-node-preparation/PURE-METHOD.md)及[新参数来源契约](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-node-preparation/SOURCE-CONTRACT.json)。

[隔离两例实际结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-node-preparation/private-preparation/ROOT-PRIVATE-RESULT-001.json)（SHA256 `34ba655cad1de4e4ec862c2321afffcfc4fd62bbc90e87cddf9de612f1e86ca3`）与[独立研究节点的软件资格记录](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-node-preparation/ROOT-CONTROLLER-QUALIFIED-001.json)（SHA256 `56831555ee170ed602cfa00b8acb1da2eee11e9f1ba5d63546a5b22a099d5b27`）保留全部实际参数、来源和停止证据；该软件记录本身不授予物理准入。

## 44. τ2真机释放通过，五项平顺性仍失败

独立研究节点完成一次真实 `TAU2-chip4-plus030-code3-001` 试验。实际回读参数为K1000、高频比.025、τ2 s、native D请求.805、主机差模D .25、摩擦补偿关闭；使用原4 ms／±4码输入，C正向.3 rad/s，计划总时长21.6 s。开始前保存位置A/B/C约为10.737062／−333.412949／5.522835 rad，未重置坐标。全部来源检查、完整记录、原五秒释放及短/长工作点通过，**整体性能仍失败**。

原平顺性窗口保持为驱动开始后[.8,5.3) s，算法与门限均未改变：

| 原平顺性指标 | 实测，mrad | 原上限，mrad | 结果 |
| --- | ---: | ---: | --- |
| A，3–80 Hz RMS | .374957 | .500 | PASS |
| B，3–80 Hz RMS | .661180 | .500 | FAIL |
| 相对位置，3–80 Hz RMS | .735048 | .500 | FAIL |
| 相对位置，25–38 Hz RMS | .559562 | .400 | FAIL |
| 相对位置，最差4 Hz带 RMS | .442231 | .300 | FAIL |
| 相对位置峰峰值 | 5.057910 | 3.000 | FAIL |

B主峰34.5 Hz，相对位置主峰34 Hz，最差4 Hz带从31.5 Hz开始。A主峰11.5 Hz。这轮已完成的试验不支持“延长慢支路便消除振动”的结论。

首个C标准归零命令的普通TX观测时刻为开始后16.551834 s，按原方法完整保留五秒释放观察；该时刻不是唯一设备应用时刻。A/B/C分别在.55／.70／.55 s确认停稳，三轴均无持续增长。末半秒上报速度绝对P95分别为.036630／.036630／.012210 rad/s，符合原.05门；B最大滑行偏移为8.151670 mrad。第42节20 s释放只属于模型，本次真机没有20 s释放资格。

固定原点同步误差仍用 `e_AB=(qA−qA0)−(qB−qB0)`，不去均值、趋势或拟合时间偏移：

| 描述窗口 | 均值，mrad | RMS，mrad | 绝对P95，mrad | 最大绝对值，mrad |
| --- | ---: | ---: | ---: | ---: |
| 原窗口[.8,5.3) s | −.108526 | .807473 | 1.646864 | 2.817872 |
| 平台[2.55,14.55) s | −.111875 | .835869 | 1.684439 | 3.051794 |

这些同步数值是原评分器的描述结果，不是额外新增的通过门。下图另外保留原状态发布点；约50 Hz的发布曲线不能解析25–38 Hz，因此频带结论只采用上表原评分结果。图中的配对位置误差与表中重建到共同时间的 `e_AB` 也不能混用。

![τ2实机同步记录与原六项评分](assets/high-stiffness-20261116/tau2-real-synchronization-and-smoothness.png)

本次与此前τ.5真机还存在输入序列、方向、位置和历史差异，不构成只改τ的配对因果比较，不能把数值下降直接称为τ的减振率。模型也尚未重现本次B／相对位置约34 Hz的实机振动。增加τ带来的操作频段变软代价仍在，不能用名义静态K1000替代实际动态同步性能。

来源记录保留10835对命令、每轴6479行非零附加码、3次重复槽和6次跳槽；重复/跳槽未补发或隐去。CAN来源继续按保守集合判断，不宣称唯一设备应用时刻、设备ACK、真实机械力矩或已验证的机械频响。原S19及C周期反馈已恢复，三轴禁能，所有恢复义务已关闭；累计85次有限采集、98次使能尝试。

[完整来源与性能结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-node-preparation/engineering-root/analysis001/RESULT.json)（SHA256 `e36570e4055c36827ce880d3b17954a138b90d5365dd7954dedf12d972671056`）、[ROOT结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-node-preparation/engineering-root/ROOT-SCORING-CONCLUSION-001.json)、[禁能与恢复证据](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-node-preparation/engineering-root/FINAL-RESTORED-001.json)及[图源绑定](assets/high-stiffness-20261116/tau2-real-synchronization-and-smoothness.sources.json)。

随后仅替换现有主机差模阻尼的速度输入：从额外8 ms滤波值改成同次消费、按原方法修正码中心的compact上报速度；native共同速度参考的原滤波保留，K／τ／阻尼数值均不变。与保存的同场景old／AF模型各作一次对照，保持原风险、释放和平顺性要求，结果见第45节。它检验滤波相位与速度量化之间的取舍，不把上报速度当作物理真值。

## 45. 取消主机差模阻尼滤波使同步与高频波动恶化，固定候选被拒绝

两模型各执行一次，完整来源、十一项原风险及原五秒释放均通过，但old平顺性由三项失败变为四项失败，AF由全部通过变为两项失败。**取消这处滤波没有形成可用修复；该固定候选不进入独立节点或真机。**

唯一控制改动是将主机项由 `−.25(fA−fB)` 改为 `−.25(vA_center−vB_center)`，B轴反号；`v_center`来自本次控制实际消费的compact反馈，使用原码中心修正。native共同速度参考仍使用原8 ms滤波，K1000／高频25／τ2 s、native D请求.805、输入表、起点、C时程和物理模型均保持。实际编译依赖只替换fixture。来源审计保留原滤波列含义，另从已经与RX身份连接的原速度核验新主机项；所有其他来源、编码及风险检查不变。

这一改动针对输入滤波的相位代价。仅在理想均匀2 ms反馈条件下，原滤波为 `F8(z)=(1−a)/(1−az⁻¹)`、`a=exp(−1/4)`，主机阻尼系数由`.25F8`变为`.25`。两者DC相同，但动态作用和量化传播改变；实际异步反馈、CAN保持、内部估速及其余延迟仍存在，不能从这条滤波公式直接得到全环路相位裕度。

下面沿用原六项评分，单位mrad；P/F为原PASS/FAIL，门限没有改变：

| 原指标 | τ2 old | 新old | τ2 AF | 新AF |
| --- | ---: | ---: | ---: | ---: |
| A，3–80 Hz RMS（≤.500） | .547389 F | .575114 F | .138892 P | .500620 F |
| B，3–80 Hz RMS（≤.500） | .236442 P | .229759 P | .204559 P | .201459 P |
| 相对，3–80 Hz RMS（≤.500） | .539951 F | .543535 F | .287237 P | .491787 P |
| 相对，25–38 Hz RMS（≤.400） | .156613 P | .113962 P | .185856 P | .132598 P |
| 相对，最差4 Hz带 RMS（≤.300） | .461711 F | .477902 F | .148504 P | .418175 F |
| 相对峰峰值（≤3.000） | 2.863493 P | 3.099862 F | 2.049840 P | 2.909600 P |

新old的A/B/C及相对、共同位置主峰均为65 Hz；新AF均为65.5 Hz。AF相对位置主峰从32.5移至65.5 Hz，最差4 Hz带从30移至63 Hz。25–38 Hz指标下降不能覆盖更高频处的退化，AF的最差4 Hz带明显超过原门限。

保存数据随后按原方法比较固定原点误差，不重新计算基线、不去趋势、不拟合原点或时间偏移：

| 同步描述，mrad | τ2 old → 新old | τ2 AF → 新AF |
| --- | ---: | ---: |
| 原窗口[.8,5.3) RMS | .573136 → .584664 | .290611 → .513853 |
| 平台[2.55,14.55) RMS | .590515 → .608533 | .350412 → .556026 |
| 平台绝对P95 | 1.065785 → 1.082483 | .680128 → 1.024933 |
| 平台最大绝对值 | 1.638330 → 1.685089 | 1.284300 → 1.723866 |
| 全程500 Hz保存样本最大绝对值 | 4.208176 → 3.766549 | 3.860793 → 3.423791 |

全程样本最大值有所下降，但两模型的平台同步均变差；没有用单一峰值替代持续运动段表现。四条记录原释放均通过，三轴均在.55 s确认停稳，末半秒上报速度绝对P95／最大值均为.012210 rad/s、位置范围为零。新AF最大滑行偏移A/B/C为4.196231／7.462615／2.336538 mrad，均大于原AF。新候选只执行了原五秒释放，不能继承τ2基线的20 s结果。

已有命令统计也显示更大的变化，下表仅复制保存值，未新增评分；A/B分列：

| 命令描述 | τ2 old → 新old | τ2 AF → 新AF |
| --- | --- | --- |
| 每轴host请求峰值，Nm | .061481 → .097680 | .053023 → .091575 |
| 连续控制FF最大码跳变，A/B | 12/11 → 19/19 | 7/8 → 18/17 |
| 连续已应用FF最大码跳变，A/B，含启动 | 19/19 → 24/25 | 15/16 → 24/24 |
| 连续已应用速度最大码跳变，A/B，含启动 | 2/2 → 2/2 | 1/1 → 2/2 |

全部余量限幅和协议饱和计数仍为零。这里的FF字段不含native Kd项；请求峰值和码跳变不等于真实机械力矩或机械功。结果支持拒绝**当前参数下取消主机差模滤波**这个固定端点，不能推广为所有速度滤波、控制结构或K1000均不可行。

[两模型完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-host-raw-damping-preparation/run001/RESULTS.json)（SHA256 `e0ade42dd8baf23bfff3a12dae2d27ecdbf9c918e10fcf02d69698b17c37a490`）、[同步与命令对照](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-host-raw-damping-preparation/saved-sync-comparison-preparation/analysis001/RESULT.json)（SHA256 `ca95496e46511b0d2eaa2bbb24eacb4c17e36180f96333d7e41ff41c439535f7`）、[固定方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-host-raw-damping-preparation/METHOD.json)及[拒绝结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-host-raw-damping-preparation/ROOT-DECISION-001.json)。本轮新增模型2次、同步统计4次、全程保存样本峰值2次，基线重评分0、拟合0、真机操作0；真实累计仍为85／98。

## 46. 本地快速反馈的架构依据与设备坐标条件

下一方向是把快速位置比较移到电机内部，同时保留主机慢弹簧。官方普通MIT已提供本地P/D；这条路线有明确控制接口基础。当前仍需解决B设备原生位置约−338 rad与MIT位置字段±12.5 rad之间的衔接，不能用主机软件零位或未经验证的取模替代。

在方向对齐的局部位移中，令误差`e=xA−xB`、共同位置`c=(xA+xB)/2`。若两轴实际保持相同中点目标和慢支路状态，双侧native P50与主机975慢支路给出的差模广义力为：

`(uA−uB)/2 = −25e_native − 975·LP₂(e_host)`。

名义稳态系数为1000；相同中点的延迟在这一理想差模表达中抵消，但共同方向总力仍增加`uA+uB=100(c_delayed−c_native)`。因此它可能改善差模快速反馈，同时增加共同拖动反力。两轴应用时刻不一致、不同原点的编码误差、内部传感器动态或执行器差异都会破坏理想抵消；P50经12位编码也不是精确50。这不是被动性、机械刚度或实机平顺性证明。

本轮重新核查官方仓库当前提交、精确型号手册和SDK，得到以下实施边界：

| 能力 | 已有依据与尚缺证据 |
| --- | --- |
| 本地位置P与速度D | 官方MIT明确给出内部位置／速度误差加前馈，再形成电流给定；可以配置P/D字段。公开固件树以厂家二进制为主，未找到可修改这些内部环节的源码或回调接口。 |
| 可逆局部坐标 | 未找到本型号可写易失位置offset或FE撤销接口；`m_off=0x38`为只读。主机软件offset不改变设备内部坐标，SDK修改PMAX的函数也只是改主机映射。 |
| 上电后的有限范围 | 中文V1.4手册第12页明确写“①上电后，电机位置输出限定在 [-π,π]rad 之间。”未要求先FE，因此应保留重新上电这条路线。该句属于反馈帧说明，仍需核验本机`p_m`、compact位置及内部位置比较的启动对应关系，不能自行声称它们必然同步归一化。 |
| 原生参考衔接 | 同手册第17页建议切到位置控制前先读精确位置`0x50`，为利用`p_m`衔接提供正面依据；未定义当前多圈历史及跨边界行为。 |
| 单纯软件重启 | 文档给出的软件重启伴随“写参数并保存”；未找到独立只重启命令。CAN切模式被明确说明“不复位”，不能拿它代替电机重新上电。 |
| 内部同步遥测 | SDK速度接口返回紧凑反馈缓存，时间间隔由主机`time.monotonic()`计算；未提供内部D求值的估速、命令应用序号或同tick电流快照。V41另有1 ms主动电流反馈，但属于纯电流环分支，不能同时当作本机MIT P的现成观测接口。 |

已查六个主要官方仓库提交与11月12日记录一致；工具新日志或其他型号功能没有被当作本机固件能力。设备版本数值沿用11月12日的真实只读记录，本轮没有重新查询、升级或写参数。检索限于公开GitHub资料及对应手册；官网TLS失败、两个不完整下载PDF均被明确排除，实际使用与当前官方blob一致的完好手册。上述“未找到”只针对已核资料，不是否定厂商未公开能力。

随后选择了**有条件的四模型研究**，完成结果见第47节：old／AF各比较同样仅B采用局部设备坐标的P0基线与上述混合结构。A/C不改零位，物理位置、摩擦、连接预载和C计划保持；两结构使用同一B坐标，是因为设备坐标变化也会改变紧凑编码格点相位。物理同步误差必须从记录的设备offset与本地控制原点还原，不能把全局物理角度直接减去局部原点。

这项模型研究假设可用的本地坐标已建立，仅用现有仿真器的B置零语义实现该条件；它不等价于实际重新上电行为，也不授权真实FE。模型内部位置采样的理想性将明确保留为假设。原十一项风险、完整五秒释放及六项平顺性要求继续使用；模型结果不会自动形成硬件资格。当前没有选择电机重启、FE、改映射或固件升级，真实采集计数仍为85／98。

[本机与SDK核查](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-loop-interface-research/local-interface-review.md)、[官方当前公开接口与完整URL](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-loop-interface-research/public-interface-review.md)、[上电坐标原文补充](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-loop-interface-research/POWERON-COORDINATE-NOTE.md)及[条件模型设计](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-loop-model-preparation/DESIGN.md)。

## 47. 11月17日：本地P50四组对照完成，改善部分相对波动但尚未消除旧模型振动

四例各执行一次，完整21.6 s轨迹、控制来源、原十一项风险和五秒释放均通过。old的P0基线与P50混合结构仍各有三项平顺性失败；AF两结构均通过六项。**本地快速P50具有部分改善依据，但当前结果不支持宣称K1000振动已解决，也未进入真机。**

两组物理模型分别使用相同的B本地坐标初始条件；A/C设备坐标不变，原机械位置、连接偏移、预载、摩擦、输入表与C计划保持。两种控制的差别是快速差模弹簧：P0保留主机高频25与τ2慢支路；混合结构使用双侧native P50、同步中点目标与主机975慢支路，原native D请求.805、主机D .25和8 ms速度滤波均保留。实际P编码409，对应49.938950；理想编码后差模系数为高频24.969475、DC999.969475，不能标成精确物理K1000。

每例独立核验10799次控制更新的已接收反馈、共同时间插值、τ2状态及整对提交，完整P＋D＋FF估计也用于外部码叠加前后和最终应用字段检查。B偏移为−333.4129491777426 rad；A/B物理控制原点为10.737062454223633／−333.4129491777426 rad。原全局ST2记录只提供父来源，不能替代本次P0配对基线。

原六项指标如下，单位mrad，P/F仍采用原门限：

| 原指标 | 本地P0 old | P50混合 old | 本地P0 AF | P50混合 AF |
| --- | ---: | ---: | ---: | ---: |
| A，3–80 Hz RMS（≤.500） | .551733 F | .546953 F | .144732 P | .148812 P |
| B，3–80 Hz RMS（≤.500） | .232798 P | .211953 P | .190668 P | .186943 P |
| 相对，3–80 Hz RMS（≤.500） | .533185 F | .513764 F | .288486 P | .256362 P |
| 相对，25–38 Hz RMS（≤.400） | .142923 P | .082478 P | .193599 P | .132176 P |
| 相对，最差4 Hz带 RMS（≤.300） | .466099 F | .462681 F | .149999 P | .147493 P |
| 相对峰峰值（≤3.000） | 2.910931 P | 2.647136 P | 2.046900 P | 1.916012 P |

old相对位置主峰由65移至67 Hz，最差4 Hz带仍失败；AF相对位置主峰由33.5移至3.5 Hz，但这只表示原3–80 Hz范围内最大峰的位置改变，不等于旧频带完全消失。两模型的相对25–38 Hz波动均下降，但未带来固定原点同步RMS改善。

随后仅读取四条保存轨迹，使用上述物理控制原点及原统计函数，未去均值、趋势、拟合原点或时间偏移。结果如下，单位mrad：

| 固定原点同步描述 | 本地P0 old → P50 old | 本地P0 AF → P50 AF |
| --- | ---: | ---: |
| 原窗口[.8,5.3) RMS | .588354 → .597863 | .321080 → .350967 |
| 平台[2.55,14.55)均值 | −.158425 → −.223825 | −.157576 → −.223412 |
| 平台RMS | .607219 → .611556 | .378455 → .389632 |
| 平台绝对P95 | 1.107898 → 1.123701 | .739612 → .749477 |
| 平台最大绝对值 | 1.765331 → 1.703395 | 1.305321 → 1.231244 |
| 全程500 Hz样本最大绝对值 | 4.083221 → 4.297217 | 3.741849 → 3.704284 |

两模型的短窗、平台RMS和平台绝对P95均增大，平台均值偏离零更多；平台最大值虽下降，不能代替持续同步表现。当前P50固定端点不作为减振或同步修复进入长释放资格、独立节点或真机。部分频带改善保留为后续机制研究依据，不据此否定全部本地快速反馈方案。

四例三轴均在释放后.55 s确认停稳，末半秒上报速度绝对P95与最大值均为.012210 rad/s、位置范围为零，未见持续增长。P50下B最大滑行偏移old为7.462615 mrad、AF为6.699664 mrad，均略大于各自P0的6.914244／6.532769 mrad。没有继承此前ST2的20 s释放资格。

命令FF跳变下降，但不能只看FF判断完整作用力变小：

| 保存的命令描述，A/B | P0 old → P50 old | P0 AF → P50 AF |
| --- | --- | --- |
| 连续控制FF最大码跳变 | 12/11 → 7/7 | 8/9 → 5/5 |
| 连续已应用FF最大码跳变，含启动 | 19/18 → 15/14 | 15/15 → 13/13 |
| 外部叠加后完整native估计峰值，Nm | .419055/.286281 → .493291/.328910 | .251979/.247095 → .365513/.295207 |

全部余量限幅和协议饱和计数为零。完整估计使用同次已消费位置和速度，仍非真实机械力矩。含P目标的仿射截距为`P·p_ref+D·v_ref+FF`；启动时A的截距跳变约536来自P从零变为非零及约10.737 rad绝对坐标，完整控制力还包含`−P·q`，因此不能把该截距跳变报成536 Nm机械冲击。后续比较必须保留这种坐标依赖。

[四例完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-loop-model-preparation/run001/RESULTS.json)（SHA256 `12b1bc4b524a253af4d15f28b50f5a784031ffe350e714c26d4cdcb966c48ad8`）、[固定原点同步比较](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-loop-model-preparation/saved-sync-comparison-preparation/analysis001/RESULT.json)（SHA256 `ec98e5164986619003af96240194d6bbf48855ae65b6b702204a3ba3cd0c0237`）、[固定端点结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-loop-model-preparation/ROOT-DECISION-001.json)、[ROOT执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-loop-model-preparation/ROOT-CONCLUSION-001.json)及[固定方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-loop-model-preparation/METHOD.json)。本轮四次模型与四次完整评分，保存轨迹八次原窗口统计、四次全程样本最大值，无模型重跑或原数据改写；真实采集仍为85次、使能尝试98次，三轴保持禁能。

## 48. HF75四组对照未通过，本地P150出现新的速度与振动问题

同一B本地坐标、τ2及机械场景下，上位机HF75／P0在old、AF中均提前触发估算力矩保护；本地P150＋主机925慢支路均完成21.6 s并通过来源核验和五秒释放，但两模型的原风险与平顺性要求均未通过。**本地快速反馈改变了提前增长行为，没有形成可用的HF75／名义K1000配置。**

四例各执行一次。P0 old在tick34432、约1.076 s退出，AF在tick33856、约1.058 s退出；二者返回码1、非超时或输出限额问题，保存原因均为`Low-frequency pre/post native estimated torque guard`。失败位于原1.3 s激励观察窗之前，没有完整释放或六项评分。已保存前缀的物理速度峰值A/B/C分别为old 7.188601／6.489326／6.756385 rad/s、AF 7.185144／7.556780／7.507312 rad/s；这些是失败前缀描述，不能当作完整试验通过。保存峰值只覆盖相应计数更新，不能将其当作触发命令的精确力矩值。

两个P150完整记录分别独立核验10799次控制，原十一项风险的失败如下：

| 原风险项 | P150 old | P150 AF |
| --- | --- | --- |
| 三轴全32k物理速度峰值≤.8 rad/s | A峰值.880223，失败 | A/B/C峰值.704197/.719867/.710149，通过 |
| B指定恒速观察窗内严格负向 | 1199个非负样本，最大+.018827 rad/s，失败 | 45938个非负样本，最大+.030173 rad/s，失败 |
| 其余九项 | 通过 | 通过 |

B方向检查使用模型时间[1.3,15.8] s的464001个物理积分观测点，包含端点；非负样本数不是连续反向时长，也不是compact上报计数。old的compact上报速度仍未超过.8，因此不能用较低频的反馈峰值掩盖物理积分峰值超限。

原六项指标如下，单位mrad；P0两例缺少完整窗口，不填入对照表：

| 原指标 | P150 old | P150 AF |
| --- | ---: | ---: |
| A，3–80 Hz RMS（≤.500） | .586046 F | .612684 F |
| B，3–80 Hz RMS（≤.500） | .320406 P | .858458 F |
| 相对，3–80 Hz RMS（≤.500） | .609429 F | 1.442404 F |
| 相对，25–38 Hz RMS（≤.400） | .096471 P | .102624 P |
| 相对，最差4 Hz带 RMS（≤.300） | .444350 F | 1.426421 F |
| 相对峰峰值（≤3.000） | 3.827792 F | 5.305577 F |

old相对位置主峰为70 Hz，最差4 Hz带起点68 Hz；AF主峰为41 Hz，最差4 Hz带起点38.5 Hz。AF在25–38 Hz内的数值仍较低，却在该频带之外出现更强波动，说明不能把单个目标频带作为整体改善依据。old共有四项平顺性失败，AF五项失败。

两个完整P150轨迹随后使用原固定原点统计；参考值只复制第47节已执行的同模型native P50记录，未重算。这里比较的是native快速增益提高，不能冒充完整HF75主机／native性能配对，因为本组P0没有完整轨迹。单位mrad：

| 固定原点同步描述 | native P50 old → P150 old | native P50 AF → P150 AF |
| --- | ---: | ---: |
| 原窗口[.8,5.3) RMS | .597863 → .767187 | .350967 → 1.473634 |
| 平台[2.55,14.55)均值 | −.223825 → −.355980 | −.223412 → −.343474 |
| 平台RMS | .611556 → .896209 | .389632 → 1.533450 |
| 平台绝对P95 | 1.123701 → 1.801207 | .749477 → 2.457238 |
| 平台最大绝对值 | 1.703395 → 3.175084 | 1.231244 → 2.868273 |
| 全程500 Hz样本最大绝对值 | 4.297217 → 3.824357 | 3.704284 → 3.369890 |

全程样本最大值下降，持续运动的同步指标却均变差，尤其AF平台RMS增大。连续控制FF最大码跳变old从7/7增至11/11，AF从5/5增至11/10；每轴主机差模阻尼请求峰值old从.059255增至.070652 Nm，AF从.050827增至.076411 Nm。所有值来自保存结果，不新增阈值，也不把FF或请求值称为机械力矩。

两例原五秒释放均通过，三轴在.55 s确认停稳，无持续增长，末半秒上报速度绝对P95／最大值均为.012210 rad/s，位置范围为零。B最大滑行偏移old为6.151293 mrad、AF为6.699664 mrad；C分别为2.622644／6.437400 mrad。释放通过不抵消运动段风险与平顺性失败，亦无20 s释放资格。

名义快支路75改由native P150实现，编码1228后实际P为149.938950，理想差模高频系数74.969475、DC999.969475；主机慢增益保持925。相同中点的理想差模抵消仍同时带来共同位置回路，且位置目标编码和实际应用相位发生作用。因而“P0提前退出、native完成”的差别支持这项结构机制的条件证据，不能独立归因某个硬件延迟，更不能称实机稳定性已证明。当前固定端点不进入真实电机。

[四次执行与分项结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-HF75-model-preparation/run001/RESULTS.json)（SHA256 `bea80f9946dc420c9ff7f7f0e070bbb6d5279bec96aef0f0d31cf0cb41583541`）、[完整native同步描述](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-HF75-model-preparation/saved-sync-comparison-preparation/analysis001/RESULT.json)（SHA256 `49c9de4141a14265e19817e7830fa58230405a6ff3a0cdd04396b8d526a979bc`）、[失败元数据证据](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-HF75-model-preparation/ROOT-FAILURE-EVIDENCE-001.json)、[字段与计数说明](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-HF75-model-preparation/FAILURE-EVIDENCE-NOTE.md)、[ROOT执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-HF75-model-preparation/ROOT-CONCLUSION-001.json)、[冻结方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-HF75-model-preparation/METHOD.json)与[结构及限制](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-HF75-model-preparation/DESIGN.md)。四次启动与退出闭合，仅两个完整native记录执行来源与原完整评分；保存同步另执行四次原窗口统计和两次全程样本最大值，P50参考未重算。两个P0失败和前缀全部保留，无重跑。真实采集仍为85／98，三轴禁能。


## 49. C内部反馈的单项模型消融：主峰改变，原风险和平顺性仍失败

这些参数的原始依据是[11月9日预加载辨识配置](../config/ac_native_dynamics_20261109.yaml)：A/C各1.2 Nm预加载、B禁能、native D请求.8，并假设局部接合、零间隙。AF采用其中未选为默认的滤波＋延迟候选；内部延迟还包含假定的部分观测延迟。该配置明确排除了空载、换向和接触验证，不能把参数当作当前重新固定后的固件真值。本次把滤波和延迟成组替换，也不能分离两者各自的贡献。

保持第48节native P150／主机925／τ2的控制器、二进制、case、输入表和全部评分，只把AF模型中C的内部速度时间常数及延迟换回既有old数值：时间常数从4.079441 ms变为0，延迟从.075031 ms变为3.378751 ms。A仍用AF，B及其余模型全文不变；逐字审计确认仅C块的两行替换。该模型是用于查因的混合假设，没有新的参数辨识，也没有修改真实驱动设置。

单例完成21.6 s，来源、模型替换、不可变输入和原五秒释放核验均通过。相对3–80 Hz RMS由1.442404降为.552029 mrad，主峰从41移到68.5 Hz。这说明此模型中的C反馈通路对相对振动有明显影响，不能归纳为只由A/B控制或某个固定频带造成；也不能把更换模型后的较低振动叫作控制器改善。B自身的主要峰仍为42.5 Hz，并非41 Hz附近的运动全部消失。

| 原平顺性指标，mrad | 原AF／P150 | AF仅C换回old反馈 |
| --- | ---: | ---: |
| A，3–80 Hz RMS（≤.500） | .612684 F | .569664 F |
| B，3–80 Hz RMS（≤.500） | .858458 F | .288417 P |
| 相对，3–80 Hz RMS（≤.500） | 1.442404 F | .552029 F |
| 相对，25–38 Hz RMS（≤.400） | .102624 P | .102605 P |
| 相对，最差4 Hz带 RMS（≤.300） | 1.426421 F | .426123 F |
| 相对峰峰值（≤3.000） | 5.305577 F | 3.570390 F |

最差4 Hz带起点由38.5变为66.5 Hz。六项仍有四项失败；原十一项风险有两项失败，其余九项通过：

- 全32k物理速度峰值A/B/C为.828547／.633267／.745436 rad/s，A超过原.8上限。较低频反馈的A峰值.744811不能抵消这一失败。
- B严格负向门仍失败：原[1.3,15.8] s内464001个物理观测点有225个非负值，最大值恰为0。因此本例保存证据是零速样本，不能写成正向反转；原AF中45938个非负样本、最大+.030173 rad/s则包含正速度。

![C反馈模型消融的原六项指标及同步代价](assets/high-stiffness-20261116/native-p150-c-feedback-sensitivity.png)

图仅绘制已保存结果，上图以原门限归一化，虚线1为上限；下图保留未经去均值的固定原点同步误差。[矢量图](assets/high-stiffness-20261116/native-p150-c-feedback-sensitivity.svg)和[图源记录](assets/high-stiffness-20261116/native-p150-c-feedback-sensitivity.sources.json)可独立导出，没有重算原评分。

对新记录只执行原两窗固定原点统计和一次全程样本最大值，原AF参考直接复制第48节结果。单位mrad：

| 固定原点同步描述 | 原AF／P150 → 仅C换回old反馈 |
| --- | ---: |
| 原窗口[.8,5.3) RMS | 1.473634 → .733713 |
| 平台[2.55,14.55)均值 | −.343474 → −.357938 |
| 平台RMS | 1.533450 → .786716 |
| 平台绝对P95 | 2.457238 → 1.581425 |
| 平台最大绝对值 | 2.868273 → 2.800057 |
| 全程500 Hz样本最大绝对值 | 3.369890 → 3.654151 |

平台RMS下降而全程样本峰值上升，改善并非覆盖全部同步描述。连续控制FF最大码跳变A/B为11/10→10/9，但速度目标最大码跳变为2/2→3/3，控制仿射截距跳变由.225545/.196127增至.277859/.277859；不能只看FF跳变判断完整命令变化。完整native估计峰值A/B由.810105/.783668变为.918119/.691829 Nm，仍是名义命令估计，不是测得的机械力矩。所有余量限幅与协议饱和计数仍为零。

五秒释放仍通过，A/B/C均在.55 s确认停稳，末半秒位置范围为零，上报速度绝对P95／最大值均为.012210 rad/s，无持续增长。B最大滑行偏移6.318189 mrad，C为2.217327 mrad。没有新增20 s释放或真机资格。

[固定原点同步完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-C-feedback-ablation-preparation/saved-sync-comparison-preparation/analysis001/RESULT.json)（SHA256 `6552ab6d99387af0a1a56046a3036d1c528454f59d9757318479fb9f5c56a1a3`）与[研究结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-C-feedback-ablation-preparation/ROOT-DECISION-001.json)。本次消融保留为模型敏感性证据，P150仍未形成可上机的修复；没有继续扫描C模型参数，也没有向电机写入对应参数。

[单例完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-C-feedback-ablation-preparation/run001/RESULTS.json)（SHA256 `98c1dd374e5fc517a4fd17509db39ed52b5113f7b813e3fe0cf8bbcdf6951d4c`）、[ROOT执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-C-feedback-ablation-preparation/ROOT-CONCLUSION-001.json)、[仅两行模型变更](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-C-feedback-ablation-preparation/MODEL-PARENT.patch)、[固定方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-C-feedback-ablation-preparation/METHOD.json)与[研究范围](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-fast-C-feedback-ablation-preparation/DESIGN.md)。一次模型、一次来源审计及一次原完整评分，无构建或重跑；真实计数仍85／98。

## 50. τ2真机记录的条件辨识：留出预测改善26.24%，前后半段一致性仍失败

对第44节已经采集的 `TAU2-chip4-plus030-code3-001` 记录首次执行原CT48／λ100方法。该记录使用4 ms／±4码输入、K1000／高频25／τ2，不能用第34节另一方向、另一输入及τ.5背景的辨识失败代替本次计算。也不能把本次差异单独归因于4 ms输入或τ2变化。

来源桥接使用当前τ2的真实源码、typed126列解析器和已完成的实际审计，保留全部10835行，包括绑定前零附加输入历史。原估计器仅调用一次，内部全训练与两个训练半段各拟合一次；不复用旧系数、不改48维基、λ、背景、ridge、训练／留出窗口及四项原阈值，也不重评原行为。执行返回0，来源和不可变输入检查通过。

| 原条件辨识检查 | 本次结果 | 判定 |
| --- | ---: | --- |
| 残差化输入有效秩=48 | 48 | PASS |
| 条件数≤10⁶ | 63.745127 | PASS |
| 留出MSE相对改善≥5% | 26.237026% | PASS |
| 训练两半响应相对差≤.75 | .962477 | FAIL |

因此整体 `finite_evidence_gate=false`。输入贡献在留出记录中确有预测价值，但前后半段响应尚不够一致，不能将其作为已验证的固定物理响应或鲁棒误差范围。26.24%是预测误差改善，不是振动降幅；来源核验、程序正常结束和前三项通过均不抵消第四项失败。

训练3999行、留出1999行，两个训练半段分别2000／1999行。仅背景与联合模型的训练RMSE为.070272／.063304 rad/s；留出为.078467／.067392 rad/s，留出输入贡献RMS为.032334 rad/s。输出始终是原同决策的滤波速度差，输入是名义软件附加码对应量，未测得实际机械力矩。

完整记录从tC前.075543 s至tC后21.598720 s，实际相邻决策间隔为.485009–4.851870 ms，重复选择槽3个、跳过槽6个。原连续时间递推使用这些实际间隔和前一行输入，窗口边界不重置；4 ms计划码保持没有被当作真实等间隔设备时钟。

三组48维系数及原完整响应已保存。随后只使用这三组已返回的系数和原频率函数生成全部159个频点的幅相，没有重新拟合或评分；全训练响应与原结果的实部、虚部逐binary64字节相同。

![τ2真机记录的全训练与分半条件响应](assets/high-stiffness-20261116/tau2-real-conditional-response.png)

图中的三条曲线不是置信区间；相位按主值显示，±180°处的跳线不代表物理不连续。[三曲线数据](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-node-preparation/real-record-ct-preparation/saved-response-description-preparation/analysis001/RESULT.json)（SHA256 `2a3fc98f182995b3527fce032dc04d1c762ef25a95dd84db884ba17e2f259566`）、[矢量图](assets/high-stiffness-20261116/tau2-real-conditional-response.svg)和[图源记录](assets/high-stiffness-20261116/tau2-real-conditional-response.sources.json)。

单条记录目前不能区分估计波动、时变背景、非线性工况变化和真实响应变化，也不能仅据此断言是信噪比不足。原五项平顺性失败、完整五秒释放通过及工作点结果保持，没有新增反馈控制器或真机准入。

[完整辨识结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-node-preparation/real-record-ct-preparation/actual001/RESULT.json)（SHA256 `5bfe344828bfbfe8ab62104b70b51e5125d08a0ee24680b3d53bf968953c3e5e`）、[完整端口投影](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-node-preparation/real-record-ct-preparation/actual001/PORT.csv)、[固定方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-node-preparation/real-record-ct-preparation/METHOD.md)与[有限证据结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/within-record-id-preparation/node-preparation/real-record-ct-preparation/independent-excitation-preparation/chip4-input-preparation/slow-time2-node-preparation/real-record-ct-preparation/ROOT-DECISION-001.json)。本次仅处理保存记录，采集与使能计数仍为85／98。

## 51. 固定6码输入的两模型：风险与五秒释放通过，old四项平顺性失败

第50节已有可预测的输入贡献，但分半一致性失败。本次选择增强固定辨识输入，先检查它在既有控制器上的运动和释放表现。只把既有4 ms表的绝对码幅0／1／2／3／4映射到0／2／3／5／6，保留符号、首三列、全部10801行和14.55 s归零时刻，不另抽随机序列。平台幅度为原来的1.5倍；渐入段不构成统一倍数缩放。6码表示名义软件FF约.029304 Nm，不是独立测量的机械力矩。

控制器保持K1000／高频25／τ2、native P0／D.805、host D.25、8 ms速度滤波及关闭摩擦补偿。只读确认后的实际全局位置A／B／C为6.001043405560／−338.148586623445／10.273317337036 rad；模型使用原C−.3 rad/s轨迹和原联轴器偏置，B在原[1.3,15.8] s完整32 kHz区间必须严格正向。设备未清零；全局起点不改变线上紧凑位置码及原展开规则。零初速、默认内部历史仍是模型假设。

一份程序构建后，两模型各执行一次21.6 s。完整来源、输入映射、11项原风险检查和原五秒负向释放均通过。每例10799对控制记录、6481对非零附加输入；输入结束后保留原零尾。未重拟合动力学或条件响应，未修改原阈值。

| 原平顺性指标，mrad | 上限 | old | AF |
| --- | ---: | ---: | ---: |
| A 3–80 Hz RMS | .500 | .561083 FAIL | .205908 PASS |
| B 3–80 Hz RMS | .500 | .313268 PASS | .290351 PASS |
| 相对位置3–80 Hz RMS | .500 | .598265 FAIL | .433834 PASS |
| 相对位置25–38 Hz RMS | .400 | .179930 PASS | .287389 PASS |
| 相对位置最差4 Hz带RMS | .300 | .463997 FAIL | .227283 PASS |
| 相对位置峰峰值 | 3.000 | 3.576477 FAIL | 2.818811 PASS |

相对位置主峰old为65.5 Hz，AF为32.5 Hz。两例A／B／C均在释放后.55／.65／.55 s确认停稳，没有持续增长；末半秒位置范围为0，上报速度P95／最大值均为.012210 rad/s。B最大释放位移包络old／AF为8.058671／6.699664 mrad。这些是原五秒观察结果，不能自动继承第42节另一场景的20 s结果。

全32 kHz物理速度峰值A／B／C：old为.762674／.467610／.794522 rad/s，AF为.521132／.470355／.521914 rad/s；old的C峰值接近原.8上限。B最小速度分别.155387／.144934 rad/s，非正样本均0／464001。没有headroom裁剪或协议饱和；A／B完整native估算力矩峰值old为.448359／.315698，AF为.281397／.320582 Nm，均为条件模型软件估算。

随后仅对两条保存轨迹执行原固定原点同步统计，各使用原两窗和一次全程样本最大值。误差为`(q_truth1-origin1)-(q_truth2-origin2)`；采用记录中的实际捕获原点6.001043319702148／−338.1485900878906 rad，不用精确物理起点替换，不因C负向而翻号，不去均值或趋势。单位mrad：

| 固定原点同步描述 | old | AF |
| --- | ---: | ---: |
| [.8,5.3) RMS | .655354 | .465590 |
| [2.55,14.55) 均值 | .168371 | .165388 |
| [2.55,14.55) RMS | .695700 | .542526 |
| [2.55,14.55) 绝对值P95 | 1.335397 | 1.052056 |
| [2.55,14.55) 绝对值最大 | 2.032528 | 1.689088 |
| 全程[0,21.6]样本绝对值最大 | 4.178497 | 3.697779 |

全程最大值来自500 Hz保存样本，不能当作连续物理最大值。该统计不改变任何原风险、释放或平顺性结论。[同步描述结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/saved-sync-description-preparation/analysis001/RESULT.json)（SHA256 `12e2811cfd85f84848d2ff77dd4be02e0b4000717e7fbe9f9f8dfb44c889267f`）。

该结果支持继续检查测量方案，**不表示K1000平顺性已经通过**。与第44节真机及原τ2正向模型相比，本次还改变了起点、运动方向和隐含历史，不能把指标差异解释为增加输入的因果收益。后续单独检查延长释放和测量软件；此处没有新的真机采集，计数仍为85／98。

[完整两模型结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/model-preparation/run001/RESULTS.json)（SHA256 `7c5426964760daccb21416e3a82bff94da45c42689f3af20d2c5e579a9a37d0e`）、[固定方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/model-preparation/METHOD.json)、[实际输入](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/input001/INPUT-seed-2026111603-chip4-six-early-zero.csv)及[本次模型结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/model-preparation/ROOT-CONCLUSION-001.json)。

## 52. 6码两模型连续释放20 s通过，测量节点构建与编译输入核验完成

第51节每个模型各增加一次连续36.6 s运行，只改变总时长。原10801行输入表、负向C计划、初始状态和控制器保持；原表之后的7500个决策显式使用零附加码，不在21.6 s重置或冻结内部状态。两例的八份完整原CSV均为新文件的逐字节前缀，因此保留原五秒负向释放与六项平顺性结果，不重评、改窗或复制其他场景成绩。

新增释放检查复用第42节已执行并修正的长尾核验和原停稳函数。每轴检查300个半秒窗口，结束时刻从释放后5.05 s到20 s、每.05 s一次；两模型共1800个窗口全部有覆盖并通过。完整轨迹速度、位置、反馈时序、零附加码和C实际零命令检查也通过。末窗两例三轴的位置范围与OLS速度均为0，上报速度P95／最大值均为.012210 rad/s。

这证明本次两套条件模型在观察到的20 s释放期间没有出现不满足原停稳要求的后续运动，不能推导无限时长稳定性或真机20 s释放成绩。old四项平顺性失败保持。[长释放结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/long-release-preparation/run001/RESULTS.json)（SHA256 `de9fcf804f8f415f3d0be44ee8ebcba86e56cd2b43fec784a2abe60612df4d35`）和[方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/long-release-preparation/METHOD.json)。

测量节点随后完成一次独立构建。原τ2节点主体、弹簧实现、H0基线记录逐字相同；更新固定表、允许附加码的上限4→6和身份摘要，原底层6码覆层、完整MIT字段、10 Nm估算门、零码逐位保持及其他保护不变。编译器实际850项依赖与扫描一致，沿用原host核心对象。原CContext保持，负向C运动由外部计划定义。

有限纯检查通过11209项，覆盖全部−6至6码、两种±7码拒绝、第二轴失败时整对拒绝、零码保持和原24个时钟边界观测。编译导出的10801对码与实际输入CSV全部一致；纯检查的实际286项依赖同时与完整预期表及新节点共享头文件吻合。程序返回0，源码哈希保持。

隔离环境的正常21.6 s运行和C反馈中断随后各完成一次，分别通过64／72项原来源与生命周期检查。两例均在START前仅执行一次16项类型化参数读回；正常结束及C反馈过期后的撤除、STOP和进程退出均闭合。故障例首次C反馈年龄为10.681 ms，超过原10 ms门，反馈恢复没有重新启动输出。正常例记录11050对决策、6481对附加输入；重复选择槽1058个、跳过名义槽1060个，故障例分别为4／4。保留这些实际调度观察，不能据此宣称稳定500 Hz吞吐。

[有限控制软件资格](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/ROOT-CONTROLLER-QUALIFIED-001.json)（SHA256 `3e8be0e83b2cd1c71e17d4090b7ec7c9c782be750717edbeb08a680fff7ad76e`）仅汇总构建、纯检查和上述两次隔离验证。隔离脚本的C反馈没有模拟本次负向机械场景，检查中没有真实CAN或机械运动，也没有授予真机减振资格。节点的自动结束时间仍为21.6 s，模型20 s释放扩展没有改变实际软件流程。累计真机采集／使能仍为85／98。

[节点构建](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/ROOT-BUILD-RESULT-001.json)（SHA256 `3462345ac361beb51bc5a137d502aa1377cac0a9d12bb16b5c7019698f7a1187`）、[纯检查及整表核验](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/ROOT-PURE-QUALIFICATION-001.json)（SHA256 `6b7190ee79b5066ade51355bb4101871f2f1956e0453bf31e7ee3065c4b09762`）。


## 53. 6码负向真机采集完成：五秒释放通过，五项平顺性仍失败

在第51–52节模型风险、释放和有限软件检查完成后，执行一次`TAU2-chip4-six-minus030-code3-001`。保持K1000／高频25／τ2、native P0／D.805、host D.25和摩擦补偿关闭，使用已冻结的6码表，C负向.3 rad/s，计划21.6 s。未改变设备零点、原保护或判据。完整来源、全程记录、原五秒负向释放、短／长工作点及最终禁能检查通过；六项平顺性仍有五项失败。

| 原平顺性指标，mrad | 上限 | 真机 |
| --- | ---: | ---: |
| A 3–80 Hz RMS | .500 | .475435 PASS |
| B 3–80 Hz RMS | .500 | .759724 FAIL |
| 相对位置3–80 Hz RMS | .500 | .843298 FAIL |
| 相对位置25–38 Hz RMS | .400 | .575195 FAIL |
| 相对位置最差4 Hz带RMS | .300 | .362758 FAIL |
| 相对位置峰峰值 | 3.000 | 6.869252 FAIL |

本次C由完整native MIT位置／速度伺服驱动，P5／D1／FF0；计划在tC+.30至+.55 s完成速度渐入，随后请求−.3 rad/s，16.55 s起五字段归零。实际系统因此包含主动C伺服及固定A/C机械连接的共同影响。原短平顺窗位于C指令渐入之后，但仍包含1.3–2.55 s的辨识码包络渐入；指令恒速本身不证明机械瞬时速度恒定。

原平顺性窗口仍为相对tC的[.8,5.3) s。相对位置、A、B的3–80 Hz主峰均为11.5 Hz；相对最差4 Hz带从31 Hz开始。该记录保留人为辨识输入，因此这些数值是该测量工况的原指标，不是无输入的触感成绩。与第44节正向4码记录相比，方向、起点、预载及历史也不同，不能把差值当作增加输入的因果作用或改善率。

原保存的三个后段窗口进一步说明波动持续存在，以下仅抄录既有`original_performance.families.long`描述，不重评或增设平顺门。三个窗口均已越过C指令渐入及附加码包络渐入。

| 相对tC窗口，s | C位置OLS均速，rad/s | 相对位置3–80 Hz RMS，mrad | C位置3–80 Hz RMS，mrad |
| --- | ---: | ---: | ---: |
| [2.55,6.55) | −.299976 | .884970 | .490317 |
| [6.55,10.55) | −.297921 | 1.062408 | .532890 |
| [10.55,14.55) | −.301689 | 1.075119 | .628759 |

这些是原长窗口位置统计，均速来自位置OLS，不表示每个瞬时速度严格恒定。原长工作点检查通过；没有保存这些窗各自的PSD峰频或空间阶次系数，不能将短窗的11.5 Hz主峰直接搬到后段。

三轴A／B／C在释放后.55／.70／.55 s确认停稳，没有持续增长。末半秒上报速度P95均为.036630 rad/s；B最大值.061050 rad/s、A／C为.036630 rad/s，均满足各自原门限。末半秒位置范围A／B／C为.381476／0／.381476 mrad；B最大释放位移包络5.975958 mrad。原五秒完整释放通过，不能据此宣称真机20 s释放也已验证。

沿用记录中实际捕获的固定原点A=6.001424881107177、B=−338.1485866234448 rad，不重新居中，也不因C负向翻转A−B误差。原短窗同步RMS为.953100 mrad；平台[2.55,14.55)均值.133066 mrad、RMS1.025618 mrad、绝对值P952.098633 mrad、最大值3.814775 mrad。这些是原公共时间位置描述，与同决策控制器误差是不同数据口径。

完整来源核验覆盖10834对126列实际外部记录及同数146列H0基线记录，逐行独立核验通过；两轴均有6481行非零附加码。保留全部启动前和尾段，重复选择槽50个、跳过名义槽51个，没有改成名义等间隔样本。原C来源核验得到释放段首次已确认的普通零命令TX位于tC后16.552081 s，距C STOP为5.084079 s；该主机/CAN来源证据不是唯一固件应用时刻或机械力矩测量。运行的实际反馈和命令时序将直接用于后续CT估计。

本次只进行一次实际采集。原生产器最大间隔约5.060 ms；启动前速度等待重置10次，最终仅一次START，运行守卫没有报告违规。正常结束与软件来源通过不抵消五项平顺性失败。

S19和C周期反馈均已恢复，三轴禁能、目标为零且无残留控制权；本次两项恢复义务已关闭。累计真实采集／使能尝试为86／99。该记录随后按原归一化、窗口和四项门限完成CT48估计，结果见第54节；本节的来源及行为结论不受后续辨识通过与否影响。

[完整来源与原行为结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/engineering-root/analysis001/RESULT.json)（SHA256 `ae3450e5b4e40c688f91477c9961233cd12820e74454230eef7070c2c06ebb7a`）、[完整采集记录](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/hardware/TAU2-chip4-six-minus030-code3-001/result.json)、[固定审计方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/actual-audit-preparation/METHOD.json)与[最终恢复证据](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/engineering-root/FINAL-RESTORED-001.json)（SHA256 `3f10ad3b9accb49f0d9e323646c4677b5bf5253732e73f3947f0ba358818a69e`）。


## 54. 6码真机记录的条件辨识：原四项有限检查全部通过

第53节完整记录随后只执行一次原CT48估计，没有重跑来源或行为评分。使用全部10834行实际126列记录和原相邻binary64决策时刻；输入仍为`n_A/4`，名义输入为`n_A·20/4095`，输出为同决策滤波速度差。C负向不翻转输入、输出或系数，也没有把归一化改为n/6。

| 原检查 | 实际值 | 结果 |
| --- | ---: | --- |
| 残差化输入有效秩=48 | 48 | PASS |
| 条件数≤10⁶ | 69.569982 | PASS |
| 留出MSE相对改善≥5% | 36.142183% | PASS |
| 训练两半响应相对差≤.75 | .426885 | PASS |

训练窗口仍为[2.55,10.55) s，共4000行；留出[10.55,14.55) s，共2000行；两个训练半段各2000行。原48维／λ100、背景六列、正则化、频率网格及四个阈值保持。完整输入状态跨窗口边界连续推进，按实际决策行等权。只调用原estimate一次及其内部三次design／fit，三份返回系数均保存；没有留出拟合、旧响应对照、参数搜索或模型运行。

训练背景／联合RMSE分别为.086217／.072290 rad/s，留出为.100223／.080089 rad/s；留出估计输入贡献RMS为.050087 rad/s。36.14%是对该留出记录的预测MSE改善，不能解释为减振率。原五项平顺性失败、完整五秒释放及工作点结果保持。

实际记录从tC前.068832 s至tC后21.599416 s，相邻决策间隔为.204519–4.431966 ms，重复槽50／跳槽51全部保留。这里的决策间隔与第53节C生产器最大间隔5.060 ms是不同线程和事件口径，不能互换。未重采样、转整数纳秒或添加虚构末行保持。

`finite_evidence_gate=true`说明这条记录在原条件模型及检查下取得可用的有限辨识证据。它没有建立机械FRF、外生性、置信区间或跨记录重复性；留出片段此前已用于行为描述，也不是一条全新的独立实验。与第50节4码正向记录相比，还改变了方向、起点、预载及历史，因此不能仅根据本次通过断言信噪比是唯一原因，或把分半差的下降归因于码幅增加。

随后仅用三份已保存系数执行一次响应描述，原频率函数调用一次、矩阵向量乘法三次；完整训练响应的159个实部和虚部与原保存值逐位一致，没有重新拟合或评分。本次识别的是保留原τ2控制器之后的“追加码→同决策滤波速度差”闭环端口，设计时不能把它当裸机械对象再闭合一次原控制器。当前尚无新的控制配置通过减振验收，真实计数仍为86／99，三轴禁能。

[完整估计与三份系数](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/real-record-ct-preparation/actual001/RESULT.json)（SHA256 `800a78c10283041ee5cda9f0c00bd9dd75c51ea76d9f2d52bbda928560fd279c`）、[完整实际端口](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/real-record-ct-preparation/actual001/PORT.csv)、[原方法与本次绑定](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/real-record-ct-preparation/METHOD.md)和[有限证据结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/real-record-ct-preparation/ROOT-DECISION-001.json)。

![第86次真机记录的三组已保存条件响应](assets/high-stiffness-20261116/tau2-six-real-conditional-response.png)

三组响应的部分保存值如下。T的单位为`(rad/s)/nominal Nm`，相位使用原主值，跨±180°的折返不表示响应本身不连续。

| 频率 | 完整训练T | 前半训练T | 后半训练T |
| --- | --- | --- | --- |
| 11.5 Hz | 3.13075−2.11225j | 2.18181−.65533j | 1.50921−1.71251j |
| 30 Hz | −6.07969−2.10676j | −5.74717−1.02021j | −6.32495−2.48346j |
| 34 Hz | −.99980+1.15298j | −1.68218+.11585j | −.35563+1.59799j |

30 Hz的三条T实部均为负。对正的常数附加阻尼k，条件关系为`|1+kT|²=1+2k Re(T)+k²|T|²`，因此足够小的k会先使该点的`|S|=1/|1+kT|`增大。34 Hz三组相位约131°／176°／103°，也说明整体分半门通过不代表逐频一致。三条相关拟合曲线不构成置信区间或覆盖真系统的不确定集。

这些观察支持检查有相位整形的附加反馈；既有11.5 Hz振动、31 Hz起始最差带和同步误差必须继续单列。下一步选择原四实极点族的一次有限筛选：三T共同满足1–80 Hz的实部下界−.02、32–36 Hz下界.05，以及保存轨迹的4码反馈回放幅限。6码是本次辨识输入峰值，不扩大候选反馈的4码约束；11.5 Hz只有带外放大约束，没有衰减保证。该次筛选随后完成，结果见第55节；没有产生新控制器资格。

[三组完整响应及原结果副本](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/real-record-ct-preparation/saved-response-description-preparation/analysis001/RESULT.json)（SHA256 `7e0a0023bebb03dcf51a7a982d946a2be9011d859e70245f2912d84aa0becb2e`）和[描述方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/real-record-ct-preparation/saved-response-description-preparation/METHOD.json)。


## 55. 新τ2条件响应的四实极点筛选仍不可行

在第54节三组保存响应上，执行一次原四实极点必要条件筛选。固定极点为2π×[8,16,32,64]，系数`c=[θ₁,θ₂,−7θ₁−3θ₂,6θ₁+2θ₂]`，保持`D(0)=D′(0)=0`，附加反馈为`u=r−D w`。原τ2控制器已经在T内，本次只考虑一次附加闭合`S=(1+TD)⁻¹`。

三组T共同参与原159点频域要求：1–80 Hz的`Re(TD)≥−.02`，32–36 Hz加强为`≥.05`。完整10834行原实际时序进行因果endpoint FOH回放，附加请求仍限制为4Q；探针的6码峰值没有扩大反馈界。只调用一次新记录读端，没有重新拟合、重评行为或运行模型。

一次HiGHS LP在3次迭代后报告`status=2 / infeasible`。6个变量、22153行约束保持，输入与来源闭合；`analysis_complete=true`，但`candidate_saved=false`，无候选系数或候选频域／回放CSV。这里的程序返回0表示分析完成，不能解释为控制器通过。

该结果仅表明所选四实极点、两自由度结构无法同时满足这组条件频域与保存回放要求。仅凭求解器状态，尚不能区分具体是哪些频率冲突或回放幅限起作用；旧τ.5记录的精确证书不能移用。本次也没有证明其他结构或真机K1000不可能。原四项CT通过、五项平顺性失败、同步误差与五秒释放结论分别保留。11.5 Hz仍只有原带外放大要求，不能把32–36 Hz目标等同于全部振动修复。

随后仅执行一次原有界频域矛盾搜索，按已冻结源码的相同binary64算序重建477行频域矩阵，没有重解LP、重新拟合或重做FOH。首条目标和首个通过浮点预筛的精确候选即找到反证；实际检查101025个浮点非目标行对和1个精确候选。三轴保持禁能，真实计数86／99。

[本次LP完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/actual001/RESULT.json)（SHA256 `a4deb55b0f214fd178232f522f1df13e181f259f43391444f3dc3254fb879b42`）、[固定筛选方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/METHOD.md)和[执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/ROOT-CONCLUSION-001.json)。

精确证书的三条约束为`Aᵢ·θ≤bᵢ`，下表数值仅作显示，证明使用保存binary64值转成的精确有理数：

| 保存响应／频率 | A的两项系数 | b | 非负乘子 |
| --- | --- | ---: | ---: |
| 完整训练，32 Hz | 6.836717123，1.738239851 | −.05 | 1 |
| 完整训练，4 Hz | .155733393，.020463005 | .02 | .500750050 |
| 后半训练，24 Hz | −4.564835934，−1.154287851 | .02 | 1.514775279 |

按精确乘子相加，两个左端系数均**恰为零**，右端为严格负有理数，近似−.009689493412，得到矛盾`0≤−.009689493412…`。因此这份频域子集本身已不可行，4码回放幅限不是形成该矛盾所必需的条件。仅取消幅限或继续调整原两自由度增益不能满足原三条频域要求。

证明对象是按原算序重建的冻结binary64不等式；原LP并未直接归档完整矩阵，本次没有冒称证明理想未舍入模型或真机不可能。它也不是最强、唯一或最小冲突，不证明需要多少控制状态。下一步静态考察在24 Hz增加一个因果滤波状态、保留原族作为子集的改动，先判断能否针对4／24／32 Hz耦合增加独立相位调整；该单次结构筛选随后完成，见第56节；没有执行其模型或真机。

[精确分数、十六进制与全部搜索计数](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/certificate-preparation/actual001/RESULT.json)（SHA256 `b67fb5ed3f9cd5d68d3dc0a457ed102ddac39745f6e8570e40f3d61cd6d9966c`）、[有界方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/certificate-preparation/METHOD.md)和[本次精确证书结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/certificate-preparation/ROOT-CONCLUSION-001.json)。


## 56. 增加24 Hz一状态后仍无可行候选，本条结构分支结束

根据第55节具体冲突，只增加一个固定24 Hz状态，五极点为2π×[8,16,24,32,64]。五个留数取`c=[θ₁,θ₂,3θ₃,−7θ₁−3θ₂−5θ₃,6θ₁+2θ₂+2θ₃]`，保留DC双零；θ₃=0精确包含旧四极点族。这增加一个动态形状系数，同时影响幅值和相位，24 Hz不是已识别机械模态。

一次筛选保留同三条响应、159点、原−.02／.05要求和4Q完整回放限制。旧四状态FOH原样调用一次，另计算一个24 Hz状态；原G4/R4乘加顺序保持，再追加第三列。原477行二列频域矩阵的binary64摘要与第55节证书逐位相同，才计算保存乘子对新第三列的精确投影。

投影得到γ约.026076663668，为非零；原证书由`0≤负数`变成必要条件`γθ₃≤−.009689493412…`，因此它本身不再直接排除扩展族。随后唯一HiGHS LP使用8变量、22155行约束，7次迭代后仍报告`status=2 / infeasible`。来源、输入及分析闭合，`candidate_saved=false`，无候选系数或候选CSV。没有重拟合、重新搜索证书、重评行为或运行控制器模型。

这表明针对该冲突增加一个状态，仍不足以满足当前全部条件要求；不能据此确认新的具体冲突或断言4Q是原因。本次没有给扩展族生成新的精确不可行证书，也没有证明其他控制器或真机K1000不可能。该选定分支结束，不继续自动扩阶、扫参或放宽门限。原CT四项通过、五项平顺性失败、固定原点同步误差和五秒释放结果保持。

下一项先核对实验边界：此前第9节直接K1000八条失败前缀使用主动C P50／D1，native P50／P150模型则使用主动C P5／D1。已知K200手动会话曾在C禁能时保持AB双边，但缺少预声明的有限输入；旧A单端口试验同时禁能B，不能作为完整双边证据。随后选定该边界的独立模型：C全程禁能、A/C机械连接保持、AB控制闭合，同一owner给A四个40 ms有限FF力矩瓣，B外生输入为零。四种匹配背景的固定设置为K200／HF75／τ.04、K1000／HF25／τ2、direct K500和direct K1000，分别使用old／AF，共8例；执行结果见第57节。输入与有效运动窗口事前固定，保留全程速度、力矩、位置与编码边界；短包只检查启动、瞬态同步与撤输入收敛，不能以静止冒平顺，也不能作为0.5–1 Hz操作同步验收。完整选择见[模型选择](/home/robot/.ros/dm_motor_optimization/20261116-resume/c-disabled-full-bilateral-model-preparation/ROOT-MODEL-SELECTION-001.json)。

[扩展族完整结果及精确γ](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/added24-state-preparation/actual001/RESULT.json)（SHA256 `53b979ba948589436db3081feea8b5914a5ecfa070f4e19d0bfdaf2941281914`）、[固定方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/added24-state-preparation/METHOD.md)和[该分支结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/tau2-chip4-amplitude6-preparation/node-preparation/real-record-ct-preparation/damping-screen-preparation/added24-state-preparation/ROOT-CONCLUSION-001.json)。


## 57. C禁能的完整双边八模型均触发速度保护，固定输入分支结束

**八次模型尝试均已闭合，但全部在输入结束前超过原0.8 rad/s物理速度界。** 没有完成运动同步或撤输入后5／20 s的比较，不能据此给四种设置排名，也不能推出自由操作下所有高K均不稳定。没有新真机动作；随后只读复查确认三轴仍禁能、位置未变，计数保持86次采集／99次使能尝试。

本次C完全不进入控制总线启动、使能、寄存器写入或MIT命令路径；A/C原固定偏置、间隙、摩擦和被动连接保留。C的500 Hz编码观测来自独立模型只读通道，没有伪造生产反馈或绝对位置锚。A/B仍使用完整H：P0、native D请求.805、主机差模D.25、耦合阻尼.4、本地阻尼.005、摩擦补偿0，以及原反馈滤波、编码和发送时序。匹配K200只用于相同背景下的弹簧设置比较，不是原手动S19 K200的完整策略。

输入为A端同一完整H命令之后的FF整数增量，峰值128码，约.625153名义Nm；B附加增量为0，但H仍向B施加力矩。四个40 ms瓣采用负、正、正、负次序，逻辑区间[1,1.16) s。完整10801行预生成表的码和、一阶时间矩精确为0；实际模型均未执行完四瓣，不能把表属性当作已完成的物理回程或实际保持积分验证。

源码、三项编译输入替换与一项新增经核对，实际编译闭包49项一致；一次构建成功。随后每例只运行一次，所有失败前缀均保留。下表时刻由保存的32 kHz失败tick换算，速度为原inner保存峰值，不是重新评分结果。

| 固定设置 | old退出时刻s／触界轴／速度rad/s | AF退出时刻s／触界轴／速度rad/s |
| --- | --- | --- |
| K200／HF75／τ.04 | 1.037656／B／.800327 | 1.037813／B／.800490 |
| K1000／HF25／τ2 | 1.100063／A／.800690 | 1.100063／A／.801405 |
| direct K500 | 1.028219／B／.802328 | 1.028250／B／.808114 |
| direct K1000 | 1.025969／A／.807115 | 1.026063／A／.808036 |

八例位置与实际电机力矩均未触界，原H及追加输入后的完整native估计峰值也均低于10 Nm，保存的命令拒绝计数为0。完整来源／传输审计因模型非零退出而未执行，次数为0；`risk_screen_passed=false`和来源未合格不能被改写成“十一项风险都已评分失败”或“发现编码错误”。外层返回2、`all_eight_attempts_closed=true`、输入未变；所有完整运动、5 s及20 s结果为`null`，缺失窗口没有补齐或计为通过。

唯一完整公共窗口是输入前[.5,1) s。八例物理与编码位置跨度都为0，原停稳判据通过；固定原点真值同步误差为4.41865×10⁻⁷ rad，编码与控制器同步误差为0。该差来自保存的控制器原点与物理初始位置差，没有重新归零。静止基线没有运动同步排名意义；此时AC连接标志为真，但接触计数和连接力矩为0。

失败前的末行还表明两种不同情形。direct K1000的old／AF在最后500 Hz样本中，A速度已为正，而外生输入仍分别是−116／−102码；同次弹簧请求A约+2.670／+3.052 Nm。τ2的末行则处于第三正瓣，A附加输入+128码，A基线估算力矩为负、追加后转正。这里的末样本、同次决策和最终保护tick是不同口径，不能伪称记录了保护tick的有符号速度，也不能把同次请求等同于无延迟实际施力。它们说明只限定A的附加码，不能保证B速度或随后弹簧作用下的反向加速受限。

本固定128码分支结束，不缩幅、缩宽或扫增益重试。下一项先审查有明确物理边界的A端口输入，以及量化误差容忍结构的刚度／同步代价。现有0.5 mrad、Q/Q2等尺度有各自的工程定义，并非用户逐条指定的通用禁令；任何新研究仍需事前说明判据，保留原失败，不能将非线性控制称为原线性K的等价修复。

[完整八例及所有前缀](/home/robot/.ros/dm_motor_optimization/20261116-resume/c-disabled-full-bilateral-model-preparation/run001/RESULTS.json)（SHA256 `b55d294c549e7b14de051a8dd9dd381792010ba0062eed50976dbfddb4d326ef`）、[固定运行方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/c-disabled-full-bilateral-model-preparation/METHOD.json)、[逐例原始tick与结果复核](/home/robot/.ros/dm_motor_optimization/20261116-resume/c-disabled-full-bilateral-model-preparation/SAVED-RESULT-REVIEW.md)、[本次结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/c-disabled-full-bilateral-model-preparation/ROOT-CONCLUSION-001.json)和[模型后真机只读复查](/home/robot/.ros/dm_motor_optimization/20261116-resume/c-disabled-full-bilateral-model-preparation/ROOT-POST-MODEL-READONLY-001.json)。

## 58. 固定死区弹簧纯函数检查通过，闭环效果待验证

本节保留设计与第一次准备阶段记录；修复后的实际八例模型结果见第59节。

本次选择无记忆的直接弹簧：以固定原点、方向对齐且来自已接收共同时间位置的误差e为输入，`x=sign(e)max(|e|−δ,0)`、`F=−Kx`。K固定为500或1000 Nm/rad；对照δ=0，候选δ=h=25/65535 rad，即0.381476 mrad。h只是依据位置协议分辨率预选的研究宽度，不是已证明的两轴动态测量误差界。没有增加滤波、摩擦补偿、阻尼或慢状态。

理想连续弹簧的势能为`U=Kx²/2`，满足`F de=−dU`；两端力矩为`[F,−sF]`，s是原方向约定。纯函数编译一次、执行一次，四组组合的810项有限检查通过，最大理想功—势能残差约1.0842×10⁻¹⁹ J。这里的积分是分段仿射力律的几何积分，没有数字保持、设备延迟、编码或机械模型，**不能据此宣称实际闭环被动或稳定**。

同步代价是力律的一部分：死区内增量刚度为0，死区外斜率才是K；非零恒定共轭负载L的理想平衡误差为`sign(L)(δ+|L|/K)`。例如L=0.1 Nm、K1000时，理想误差由线性弹簧的0.1 mrad增加到约0.481476 mrad。该例是代数说明，不是标定的物理刚度或真机测量。

在e=h处，候选力为0，而原线性目标分别为−0.190738／−0.381476 Nm，均超过原一FF码Q=20/4095 Nm的允许差。纯结果明确并列保存这一差异；没有执行、改写或宣称通过原线性静态测试。新力律检查通过只表示实现符合新定义，不能以消除小误差回复力来冒称保持原K。

随后选择八例完整模型：K500／K1000 × 线性／固定死区 × old／AF。采用已执行过的全局坐标H0无附加AB探针父，按当前保存位置生成C正向0.3 rad/s工况，保留P5/D1、原16.55 s撤去C主动输出及完整五秒释放；当前阶段模型尚未执行。除已声明的弹簧力律、方向和起始位置外，原控制链路、机械连接和风险门保持。评分继续报告原六项平顺性与未去均值的原始A−B同步误差，不用x替代e。该C驱动比较也不能直接代表C禁能的人工自由操作。

模型程序已编译通过，实际51项依赖匹配；但第一次输入准备在0.302 s发现C速度核验不一致，**模型执行次数仍为0**。既有正向C表的非零速度已按最近解码码值选择，并提交该码区间中心；新核验误用了未经这一处理的理想速度。该点表内请求为0.0244200 rad/s，理想值为0.00004737 rad/s，对应不同速度码。平台名义位置斜率仍为0.3 rad/s，原表平台请求为0.317460 rad/s、解码为0.305250 rad/s。原生成器和C++核验源码已确认这一历史规则；这次失败属于接线核验错误，不是死区控制失稳证据。已保留失败和完整生成表，另选最小修复，只补齐C速度核验规则，保持轨迹字节、控制参数和判据不变。见[首个不一致点](/home/robot/.ros/dm_motor_optimization/20261116-resume/conservative-deadzone-spring-preparation/model-preparation/ROOT-PREPARE-FIRST-MISMATCH-001.json)与[修复选择](/home/robot/.ros/dm_motor_optimization/20261116-resume/conservative-deadzone-spring-preparation/ROOT-MODEL-SELECTION-002.json)。

[纯函数设计与连续理想证明](/home/robot/.ros/dm_motor_optimization/20261116-resume/conservative-deadzone-spring-preparation/DESIGN.md)、[实际纯检查结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/conservative-deadzone-spring-preparation/PURE-RESULT-001.json)（SHA256 `550f36300339ce9943ac91d28649b0454bc31b1b9ce483c105cc1cd5347fd959`）、[ROOT执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/conservative-deadzone-spring-preparation/ROOT-PURE-CONCLUSION-001.json)、[八模型事前选择](/home/robot/.ros/dm_motor_optimization/20261116-resume/conservative-deadzone-spring-preparation/ROOT-MODEL-SELECTION-001.json)。

## 59. 固定死区八模型均提前触发力矩估计保护

**修复C速度核验后，八例模型各执行一次，均在0.572–0.600 s提前终止。** 线性和死区版本都没有完成原运动与五秒释放，不进入真机。本轮仍为86次物理采集、99次使能尝试，没有新增使能或目标发送。

修复只补齐原正向速度的最近解码码值／区间中心规则。复用第一次准备保存的同一份C表，10801行目标与完整编码核验通过；新程序一次编译通过，实际51项编译依赖仅替换fixture。实际依赖记录曾将条目写成字典，随后另存为原runner要求的列表；原记录保留，扫描、构建和二进制均未重做。模型仍使用当前保存的全局起点、C P5/D1正向0.3 rad/s、无额外AB探针、直接弹簧与既定阻尼。

| 设置 | old失败时刻s | AF失败时刻s | old A/B物理速度峰rad/s | AF A/B物理速度峰rad/s |
| --- | --- | --- | --- | --- |
| K500线性 | 0.600 | 0.590 | 7.642／6.637 | 1.916／3.150 |
| K500死区δ=h | 0.588 | 0.590 | 2.482／2.023 | 2.597／2.132 |
| K1000线性 | 0.574 | 0.572 | 2.830／2.290 | 2.950／2.428 |
| K1000死区δ=h | 0.582 | 0.584 | 9.069／7.635 | 6.688／5.635 |

时间来自32 kHz失败tick，速度为各例原inner保存的失败前峰值，不是全程风险重评分。本fixture保留原M0规则：0.8 rad/s是全程事后风险评分界，不是第57节采用的即时速度终止界；本次实际提前终止原因是原native力矩估计保护。不能把表中峰值当成获准真机运动范围。

保护量是完整解码MIT命令在最新上报状态上的条件估计。本次P0时为 `Kd_decoded*(v_command_decoded−v_latest_reported)+FF_decoded`，检查AB及叠加前后是否超过10名义Nm。它不是独立测得的轴端力矩，也不等同于VirtualMotor实际力矩超过10。最后失败的弹簧行写在命令准入之前，不代表该行已经施加；inner中的估计峰值只覆盖此前获准命令。失败消息没有保存首个触发轴和当次估计数值，因此这里不补造它们。

保存前缀支持“小死区未解决闭环运动增长”，但没有完整性能排名。死区四例最后尝试的原始误差绝对值分别约17.929／19.455／28.801／25.368 mrad，已经远大于h=0.381476 mrad；死区外仍维持K500或K1000斜率。四个线性对照在每次调用中与原H逐项Output及完整帧一致，检查数299／294／286／285、差异均为0，未见新增弹簧桥接造成线性行为偏差。死区独立完整回放审计因提前退出没有获得完整资格，不能将这次结果提升为数字被动性证明或所有非线性方案不可行的结论。

八个子进程全部启动并退出，没有超时、输出超限或文件变更。随后一次保存结果描述完成，八例均返回正常的“完整来源不可用”；helper导入和数值核构造均为0。原六项平顺性、完整固定原点同步窗口、五秒释放和20秒释放均为`null`，没有用缺失窗口算改善率。事前0.8 s起始的平顺性窗口尚未到达，毫秒级终止差不能作为优劣指标。

该固定死区分支结束，保留全部失败。后续核对本地位置环是否能减少延迟项，并先区分它与已测P50/P150中点目标方案的代数关系和坐标条件；没有选择放宽本次保护或把失败参数直接用于真机。

[八例原始结果及全部前缀](/home/robot/.ros/dm_motor_optimization/20261116-resume/conservative-deadzone-spring-preparation/model-preparation-v2/model-run001/RESULTS.json)（SHA256 `9e01a54f45f0e3dd62aab94080e7b237a8e482024b34fb56be736baf27805c62`）、[保存结果描述](/home/robot/.ros/dm_motor_optimization/20261116-resume/conservative-deadzone-spring-preparation/model-preparation-v2/root-behavior-preparation/analysis001/RESULTS.json)（SHA256 `4ef36158bc8c0fe3b590cdcbbdedbe267bbb535d5ba10cd80741f7321a38a11e`）、[本次结论与原始末次弹簧行](/home/robot/.ros/dm_motor_optimization/20261116-resume/conservative-deadzone-spring-preparation/model-preparation-v2/ROOT-CONCLUSION-001.json)（SHA256 `9afa65973f156074b3e68210ace04c829c9478573539f245259b7c3ea5213b3b`）。

## 60. 本地P500与主机直接250的K500配对模型仍提前失败

**四例各执行一次，均未完成运动窗口，不进入真机。** 此前P50/P150比较使用慢支路；本次只检查直接K500的作用位置：P0主机直接500，对照本地中点P500加主机直接250。原native D请求0.805、主机D0.25、共同速度参考及滤波保持，使用同一当前物理起点、C P5/D1正向0.3 rad/s表、无AB附加输入。两政策均以同一共同时间中点构造参考，P0仍调用原输出函数，但不声称与历史latest-center输入逐位相同。

| 设置 | old失败时刻s | AF失败时刻s | old A/B物理速度峰rad/s | AF A/B物理速度峰rad/s |
| --- | --- | --- | --- | --- |
| 同B本地坐标、P0主机直接500 | 0.594 | 0.590 | 4.652／2.181 | 1.941／2.665 |
| 本地中点P500＋主机直接250 | 0.586 | 0.584 | 2.382／4.159 | 2.695／4.251 |

完整P/D/FF条件估计保护均为终止原因；名义10 Nm估计界不是实测轴端力矩界。保存物理速度已明显增长，不能归为只有记录或编码核验失败。本次native-fast旁表在整对命令准入后写入，末行比保护tick早一控制步，与第59节失败前写入的spring旁表语义不同；不补造未保存的失败候选或首触发轴。

两政策都在模型失能静止时执行B-only设备设零，保留全部19项物理状态、全局位置、摩擦相位和AC连接；物理原点仍按“捕获的本地原点＋精确设备偏置”还原。这样也控制了反馈量化格点变化，不能用第59节全局B对照替代本次P0基线。真实FE持久保存零点，当前资料未提供任意旧offset可写回接口；模拟FE不授予真实设备可逆坐标能力。本次未向硬件发送FE、PMAX写入或使能。

P500请求编码为4095，是合法P端点；FF仍保留原4094上限。理想匹配保持时，差模作用为本地250加主机延迟250，共同反力仍包含延迟中点跟踪。原生P模型使用理想内部位置，而速度和力矩响应另有动态。因此本次排除的是“原阻尼下这项直接分配”，没有证明所有本地位置架构或真实K500不可行。

一次编译通过，实际50项依赖仅替换fixture和两个头文件。四个模型全部启动退出，输入未变、无超时或输出超限；完整独立来源审计、数值核构造、六项／释放评分及同步描述调用均为0，相关完整指标保留`null`。未增加K1000、未放宽保护，也未重复失败模型。当前物理计数仍为86／99，原S19与三轴禁能状态保持。下一项先审查有限模型消融能否区分内部速度反馈和有效力矩响应滞后；尚未把它们视为可直接照抄到硬件的参数。

[四例原始结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-p500-direct-k500-preparation/run001/RESULTS.json)（SHA256 `56a055e440a40a0128234e92dc5ba8c7e8579887897d346202d32f24e8710264`）、[本次结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-p500-direct-k500-preparation/ROOT-CONCLUSION-001.json)（SHA256 `73c1d83fd9d27a495c4cc68ac3c011ab160380f90640293a1f54eba299382809`）、[控制分配与模型边界](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-p500-direct-k500-preparation/DESIGN.md)、[真实设备坐标证据](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-p500-direct-k500-preparation/DEVICE-COORDINATE-EVIDENCE.md)及[源码／评分方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-p500-direct-k500-preparation/AUDIT-AND-BEHAVIOR-METHOD.json)。

## 61. 理想化A/B测速与力矩响应仍不足以稳定固定K500方案

**六例动力学消融各执行一次，均触发原native力矩估计保护，未得到完整轨迹。** 复用第60节实际二进制、P500＋主机250控制器、native D .805／host D .25、B本地模拟坐标、C P5/D1正向轨迹和原评分；没有新构建、基线重跑或真机动作。

每个old／AF模型只替换A/B的指定参数：测速项为内部`velocity_time_constant`和`velocity_delay`，力矩项为`torque_time_constant`。零值分别表示原实现中的当前物理速度和立即更新有效执行力矩；力矩增益、速度降额、限幅、反馈上报、主机滤波、通信、机械连接和C参数均保持。准备和运行时分别对完整解析模型作类型与值比较，六份模型只包含所选差异。

| A/B内部测速动态 | A/B有效力矩滞后 | old保护时刻s | AF保护时刻s |
| --- | --- | --- | --- |
| 原值 | 原值 | 0.586 | 0.584 |
| 归零 | 原值 | 0.618 | 0.618 |
| 原值 | 归零 | 1.058 | 1.012 |
| 归零 | 归零 | 1.200 | 2.394 |

首行是第60节保存基线，其余六例为新增执行。时刻由原32 kHz失败tick换算，不能作为稳定性裕量或减振改善率。所有记录都早于21.6 s完整轨迹和释放段；部分虽进入原短窗，也没有完成整个窗口。六个子进程均rc1，外层归档rc2，输入未变、无超时和输出超限。runner通用消息“did not finish within original bounds”由非零退出触发，本次具体原因均为模型内估计保护，并非运行120秒超时。

原保护检查完整解码P/D/FF在最新上报状态上的估计值，不是独立测得的轴端力矩；实际内部D则使用模型内部速度。最后提交旁表仍早于失败tick一控制步，未保存失败候选的完整元组和首触发轴。完整来源审计、数值核构造、六项平顺性、五秒释放及固定原点同步调用均为0，相关指标保留`null`，不将提前终止重标为十一项风险已评分。

这项配对试验否定了“在当前固定控制器和工况中，仅消除这两类A/B响应滞后就足够”的假设。它不证明两类动态无影响，也不能唯一归因于固件、某一个电机或速度滤波与纯延迟中的某一项。old／AF在A/B两项归零后仍保留不同的C内部测速模型；主机反馈和执行时序也没有归零。不能据此排除所有阻尼分配、控制架构或硬件修改。

真实V_BW 100／300／450 Hz路线已有真机数据，直接K500仍振荡；模型参数归零不等于一个可写入的V_BW设置。该固定消融分支结束，未形成新真机候选，物理计数保持86次采集／99次使能尝试。

[六例原始结果及保存前缀](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-p500-dynamics-ablation-preparation/run001/RESULTS.json)（SHA256 `1de1c4617ca4c006dd12e4db8187192f04c49914c25f3cc7e38b7a4b5f8d2a6f`）、[执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-p500-dynamics-ablation-preparation/ROOT-CONCLUSION-001.json)（SHA256 `2db01e638eb56d5191e41b49a7c722b7b1a379a2a5ccab42922a38ee7347e57f`）、[固定设计](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-p500-dynamics-ablation-preparation/DESIGN.md)及[参数辨识与真实带宽证据](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-p500-direct-k500-preparation/COUNTERFACTUAL-IDENTIFIABILITY-REVIEW.md)。

## 62. 保持理想低频总阻尼的重新分配仍未通过K500模型

**将主机阻尼份额移到原生通路后，old／AF两例都在0.612 s触发原native力矩估计保护。** 两例各运行一次，当前固定候选被拒绝，没有新增真机动作或继续增大D的重试。

这次只把第60节实际P500＋主机直接250 case的`coupling_damping`从.4改为.65、`host_coupling_damping`从.25改为0，保留本地D .005。原映射自动得到native D请求1.305、编码1068，共同速度参考倍率同步变为1.3/1.305；原P500编码4095、位置参考、物理模型、C轨迹、滤波与时序保持。没有采用第61节归零后的理想动态模型。两个头文件原有固定域断言也作对应更改，计算顺序和完整命令检查保持；一次构建通过，50项实际依赖只替换fixture和两个头文件。

理想同相、未量化速度条件下，两种分配的阻尼矩阵均为每轴自身−.655、对侧+.65。因此这不是增加理想低频总阻尼，而是改变反馈路径。设`ue=(uA−uB)/2`、`uc=uA+uB`，内部和主机滤波速度差分别为wn／wh，均值为vcn／vch；改动为`Δue=.25(wh−wn)`及`Δuc=vch−vcn`。实际共同速度反馈系数从1.6增至2.6，原生估速及完整P/D/FF力矩滞后仍在，不能只把它解释为“差模阻尼更快”。

| 原生D请求／主机D | old保护时刻s | AF保护时刻s | 记录来源 |
| --- | --- | --- | --- |
| .805／.25 | .586 | .584 | 第60节保存基线，未重跑 |
| 1.305／0 | .612 | .612 | 本次两例 |

两例均启动退出、输入保持不变，无超时和输出超限。末个已提交旁表tick为19520，保护tick为19584；失败候选尚未进入后续pair提交，`pair_rejected=0`不能视为它通过了命令检查。此处仍是完整解码请求在上报状态上的10名义Nm估计保护，不是实际电机力矩饱和10 Nm。完整来源审计和全部评分调用为0，风险、六项平顺性、同步及释放结果保持`null`。

这个结果拒绝当前固定的阻尼搬移端点；约26–28 ms的退出延后不构成稳定或同步收益。此前相同分配在P0／K1000／C P50中失败，本次补上P500／K500／C P5的不同场景；仍不能推广为所有阻尼结构或硬件方案不可能。两例未进入真机，物理计数保持86／99。

[两例实际结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-p500-native-damping-preparation/run001/RESULTS.json)（SHA256 `8414dd959402a82d002dd848d9bc1e08694c83ba4dce4abe50b7585f5510e462`）、[执行结论](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-p500-native-damping-preparation/ROOT-CONCLUSION-001.json)（SHA256 `4f3aeebe7111843276200035235f2d82bea49253458fbdce012627a44b626618`）和[控制分配、共模代价及历史范围](/home/robot/.ros/dm_motor_optimization/20261116-resume/native-p500-native-damping-preparation/DESIGN.md)。


## 63. I_BW实际对照改变响应增益与相位，尚不构成高K通过

在B单轴Kp=Kd=0、A/C禁能及V_BW100条件下，实际测试I_BW1000→2000。原输入的1000段完整，2000在5.431 s出现报告速度8.266 rad/s，触发事前8 rad/s门并确认停机；未对不完整前缀补算频响。原值1000随后独立恢复。

另立固定75%输入的1000→2000→1000三段对照，保持9秒、原四频和8 rad/s／1.5 rad边界；三段完整、采集及停机通过。固定2–7秒分析显示，2000的紧凑位置Q/U相对两段1000增大26%–41%、相位提前约3.6°–10.6°；恢复1000后的幅值回到首段约±4%。报告力矩也变化，低频RID81方向一致；高频RID81返回偏差和较大位置残差限制了定量归因。结果支持该参数存在响应效应，不能写成带宽翻倍、τ减半或K1000通过。

本阶段新增5次启动采集（4完整、1越界前缀）和5次使能，累计91次启动、90完整、104次使能。原值1000已独立读回，V_BW100／MIT模式1及原S19保持，三轴禁能。完整五段表、实际TX与输出编码器核验、复比值图、恢复记录及结论见[I_BW专题报告](current-loop-bandwidth-experiment-20261117.md)。

## 64. I_BW独立输入复现，冻结动态预测优于仅增益，但无新高K资格

保留第63节原幅值越界及训练结果，随后使用预先存在的11/23/37/47 Hz输入，仅将力矩列乘0.75，原8 rad/s／1.5 rad保护不变。1000→2000→恢复1000三段各9秒均完整、记录合格并确认停机；速度峰值分别3.675／4.432／3.382 rad/s。第一次启动因缺输出父目录在execute/ROS之前拒绝，零使能、零采集；补齐目录后才进行上述A1，失败回执保留。

独立频点的紧凑Q/U在2000下相对两段1000增大30%–62%，相位提前3.3°–9.2°。返回1000在11/23/37/47 Hz的幅值比分别1.0010／1.0073／1.0270／1.0673。47 Hz的RID81返回幅值比1.3266、相位差44.88°，不能作为高精度多传感器确认；各段仍有工作点漂移和较大的位置拟合残差。

只用先前训练四频点拟合四族相对响应模型，预测与评价源在查看独立频响前冻结；独立三段的完成／保护摘要此前已知。随后一次固定频响分析及一次无重拟合评价完成。仅增益、增益＋延迟、增益＋一阶超前／滞后、完整四参数族的独立复数RMSE分别0.21215／0.14534／0.09394／0.10339。动态族有更好的有限预测，完整族训练更好却未取得最低独立误差。三参数相对零点5.241 ms／极点4.177 ms不能直接作为两个电流环物理τ，或将4.177替换旧B执行τ3.324 ms。

新记录不授予K500／K1000资格。当前模拟器I_BW寄存器不参与执行动力学；实际完成的是相对响应建模和独立预测，没有声称已运行更新后的闭环模型。本研究没有形成新的高K真机候选，原参数1000保持，A/B/C禁能，原S19与C周期反馈保持。此阶段新增3段完整采集、3次使能，累计94次启动（93完整、1越界前缀）、107次使能；I_BW研究总计6次临时RAM写入，三次2000均已独立恢复1000。

[完整专题报告、图与四族误差](current-loop-bandwidth-experiment-20261117.md)；[冻结预测](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-validation-preparation/TRAINING-PREDICTIONS-001.json)（SHA `3fc226ee155d77f4dd20ccfee1d084a883f84b221681fc6c155ca00a798113bb`）、[独立频响](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-validation-preparation/ANALYSIS-RESULT-001.json)（`e02b61827ba903c306c2197fab895150f3b85f56a527452428ea8190126f5dac`）、[无重拟合评价](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-validation-preparation/HELDOUT-EVALUATION-001.json)（`14cfef786ce60b68b52e8dc8cfba8072c384ff4988dd2d704d53a50fa564a26b`）与[末次独立恢复核验](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-validation-preparation/ROOT-FINAL-RESTORED-001.json)（`1cc5e6f4abc8354f42da2ad401ae09ce5ca170208706bf0901848284b4fe7b61`）保留来源。
