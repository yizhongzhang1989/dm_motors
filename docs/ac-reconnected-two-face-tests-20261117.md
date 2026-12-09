# A/C 重连与 B 双面止挡：分阶段测试记录

更新至2026-11-18。本报告只采用已保存的测量与运行收据。

**最新A原生P164（约20.02442）/D1的反向120码、10s往返已完成，在线与独立原始记录审计通过，三轴禁能。** 只有A使能、C被动连接，B保持禁能；A/C距固定原点最大变化分别35.096／33.951mrad，C跨越90个compact编码格。A报告力矩峰.378510Nm、完整native估计峰.377370Nm，二者均不是校准的轴端力矩。当前累计 **120次采集启动、110份完成计划或有限记录、127次使能尝试**。这次检验先前冻结的联轴器模型；双边生产仍为 **K500-only、Maxwell T=.04**，全K范围与新工装接触释放验收未完成。见[新实际输入与停止证据](#native-reverse120-actual)。

**固定P164/D1的四项局部检查及独立120码往返的12例完整模型已通过，两项64kHz复核也已通过。** P164解码约20.02442，J1两档主振荡衰减率约−1.34／−1.71/s，余量有限，不能称为强鲁棒或完整运动通过。新参考升程约45.777mrad，A门仍.05rad，C的.075rad只属于另行定义的被动C有限研究；完整返回P保持5s、100msneutral和FD后.5s尾保留。A/C最大真位移为46.548／67.776mrad，原摩擦六例中C最小运动10.179mrad；其后的独立A真实有限输入另有实际结果，见[局部数值、完整模型与选定范围](#native-p164-local)。

此前两项局部筛查均未通过：T7只将A/C惯量共同改为4倍、B不变后，四个分支中前三个各有一对扩张根；P410（约50.06105）/D1的独立A原生位置环在J1的32／64kHz也各有一对扩张根，J4两档无扩张。数值检查通过不等于局部稳定筛查通过。见[T7惯量敏感性及输入检查修复](#maxwell7ms-j4-local)和[P410有限增益结果](#native-p410-local)；P410不是此前全域边界超时的重跑，没有据此选择往返输入。

**固定7ms Maxwell的J1完整诊断显著减小了后期振荡，但仍保留3.624s速度FAIL，不能准入硬件。** J1四个局部分支检查通过后，32／64kHz“失败后继续观察”诊断均完成原C禁能后五秒AB闭环及STOP尾；五秒相对位置3–80Hz RMS为0.216236／0.215838mrad，末秒峰峰值为0.442298／0.443399mrad，远低于旧T40。32kHz全程A/B/C模型真速度峰仍为0.959039／0.839454／1.068996rad/s，64kHz也越速，故后段改善不能改写失败。全窗仍有较大瞬态，C在AC间隙内微漂且两档偏移不同，不代表静止、全局被动或全部轨迹收敛。见[固定工况、分窗和限制](#maxwell7ms-release-observation)。没有新增硬件动作。

此前旧T40的[释放分支局部分析](#free-b-passive-c-local)恢复B运动、令C电机力矩为零后，在32／64kHz均发现约22.65Hz、+27.5/s的一对增长根；旧四项B固定、C主动阻尼矩阵逐字节回归通过。[旧T40完整诊断](#release-observation-only)则在两种步长下均出现约16Hz持续饱和运动。这些历史结果保持；线性根不能直接预测非线性频率、振幅或真机表现。

**固定A原生P69往返输入的离线模型已完成，11/12通过，仍不能准入硬件。** 唯一失败在返回位置后的P保持段就出现速度、力矩超限，随后neutral及FD尾产生更大滑行；没有删除失败或缩短尾段。原摩擦六例中C最小位移2.046mrad只适用于所选先验，未完成实际AC辨识。见[固定输入与分阶段结果](#a-only-native-p69-feasibility)。

**双边控制器四分支的局部参数敏感度已完成。** 四张基值矩阵逐字节回归、两组缺失的基值特征向量补算及16个固定端点均完成；位置平均权重与Maxwell时间常数对不同分支存在相反影响，不能由导数外推稳定增益。随后选定的Tm=7ms已单独完成四分支和上述有限非线性研究，未改生产或硬件。见[梯度表与适用范围](#controller-modal-sensitivity)。

## 工装与现有测量

用户重新连接A/C，在B设置双面挡板：一面刚性，一面厚硅胶，可转动近一圈，并已清空现场、授权在工装条件不变时持续分阶段全自动测试。精确止挡角度、正负方向与材料面对应、硅胶压缩/耗散及新连接预载仍未测定，不能把“近一圈”作为准确几何范围。见[工装与授权记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/USER-GEOMETRY-AND-AUTOMATIC-AUTHORIZATION-001.json)。旧AC断开的manual60准备已被取代；[旧T.04 trial007](ab-handles-contact-release-fix-20261117.md#t004-trial007)保留为历史，不能视为新几何资格。

[B-feedback001](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-B-FEEDBACK-CONCLUSION-001.json)在A/C均禁能时完成四个正负小脉冲。B已交付反馈的峰值速度为 **0.329670 rad/s**，距固定原点最大位移 **0.0122072 rad**，报告力矩与native估计峰值为 **0.222222/0.315018 Nm**，在原 `.5 rad/s、.05 rad、.8 Nm` 观测门内。四次脉冲后300ms位移依次约为 `+0.011063、−0.010681、+0.011444、−0.011826 rad`，支持这一局部位置下反馈与请求方向一致；尚未证明任何一面墙角或材料方向。记录含B的2008条MIT、各一条ENABLE/FD，A/C保持禁能；这些采样峰值不保证连续物理峰值。

[C只读记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-C-READ32-001.json)含一次READ、零WRITE；最终poll为新鲜完成态，RID32原始值 `1109393408`，对应 **40 Hz**。收据顶层 `success=false` 保留：ROOT最初错误地断言应为100Hz，实际以 `AssertionError(40.0)` 结束；不能把有效40Hz读回忽略或改写成100Hz。原C摩擦与有效动力学证据本来就来自40Hz，模拟器默认register32=100只是元数据，不应据40Hz重新推导内部时间常数。随后[独立禁能复核](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-AFTER-C-READ32-001.json)确认三轴phase/status均0、反馈新鲜，controller Idle且停止确认。

## B 慢探边的固定物理敏感性

首轮只模拟固定低前馈输入：P0/D1，经实际codec得到净静止项 **±31个FF格，约±0.151404 Nm**；保留最坏.5s ARM、500Hz目标、各1ms传输队列、neutral后.1s排FD和FD应用后完整.5s尾。观测门为速度.5、报告/native估计力矩.8、已观察位置最大值减最小值6.4rad。6.4是停止触发条件，既不是实测墙间距，也不是不可越过的物理硬界。

18个6s前缀覆盖B惯量1×/4×、原/零摩擦、自由正负/假设刚面正向/假设软面负向，以及原摩擦两面各一例2×native滞后。假设墙角为局部±.05rad，刚/软K分别20000/200、D均2；这不是对现场两面的辨识。另加两个60s自由边界和一例64kHz刚面复核。固定选择、源码和完整输入身份见[选择收据](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/b-scout-model-results002/SELECTION.json)及[模型方法](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/b-scout-model-v1/METHOD.md)。

| 固定组 | 保存结果 | 可支持的结论 |
|---|---|---|
| 18个6s前缀 | 全部rc0、完整输入窗及禁能尾 | 仅这些先验下的6s物理输入检查通过 |
| 原摩擦J1自由60s | rc0；真值最大位移3.33344rad | 这一长例完成；不推广到零摩擦 |
| 零摩擦J1自由60s | **rc2；未完成60s输入窗** | 在模型时钟43.276s触发6.4rad观测跨度保护 |
| 零摩擦J1刚面64kHz | rc0，原观测门决策不变 | 此单例步长复核通过，不能称全模型数值收敛 |

零摩擦长例保留了异常停止的完整结果：neutral于43.277s应用，FD于43.377s应用，尾到43.877s完成；撤除和coast后，累计观测跨度达到 **6.45342184rad**。`completed=true`在此仅指有限模拟与禁能尾完成，`fixed_window_completed=false`、`observed_guards_passed=false`和rc2均保留，不能记为60s通过或全21例通过。

假设刚墙的最大短例接触反力为 **2.35028Nm**，与电机报告力矩/native估计是不同量，不能把.8Nm观测门解释为接触力矩硬限幅。32k与64k的对应接触反力峰相差约3.8%，原观测决策不变；这仍提示接触峰对积分步长敏感。上述数字直接采用[ROOT模型结论](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-B-SCOUT-PHYSICS-CONCLUSION-001.json)和保存的[短例](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/b-scout-model-results002/RESULTS-short.json)、[长例](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/b-scout-model-results002/RESULTS-long.json)、[64k例](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/b-scout-model-results002/RESULTS-step.json)，本文未重新执行分析。

初版results001在首例模型解析时因ROOT生成的evidence漏必需的parameters数组而返回rc1，尚未产生动力学输出；修正元数据后单独保存results002，物理源码和预先选定参数不变，旧失败收据保留。

随后仅将固定净输入改为 **51格，约±0.249084Nm**，保持原21例矩阵和全部动力学、停止时序与观测门。[净51格RESULTS003短例](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/b-scout-model-results003/RESULTS-short.json)18例及[64k例](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/b-scout-model-results003/RESULTS-step.json)均rc0；[两个60s自由边界](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/b-scout-model-results003/RESULTS-long.json)均因观测跨度触发rc2，合计 **19个rc0、2个rc2**。原摩擦／零摩擦分别在模型时钟43.468／26.698s停止计划输入，完整FD尾之后累计跨度分别为 **6.401160／6.512169rad**。两例未完成60s输入，不能称全矩阵通过；较大的coast再次说明6.4rad是触发门而非物理硬界。

## C 联动模型的失败历史与最终小扰动候选

独立C单轴4s输入、A禁能被动连接的模型原定12例：A/C惯量共同1×/4×、原/零摩擦、初始间隙中心/正边/负边。C模拟寄存器对齐40Hz，保历史动力学；连接K、间隙和D仍为历史先验，不继承为新几何测量。见[有限模型方法](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/c-linkage-model-v1/METHOD.md)。

[实际RESULTS001](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/c-linkage-model-results001/RESULTS.json)仅前三个J1原摩擦间隙相位返回rc0；第4个 `J1-zero-phase-1` 在模型时钟 **3.1565s**、C速度 **−26.008384rad/s** 时触发宽的离线完整性拒绝，返回rc1，后8例未运行。原源码、输入和失败前缀均保留。该固定输入模型的 `.5/.05/.8` 是结果检查门，没有模拟真实保护的提前撤除；26rad/s是离线完整性界，不是真实运动允许门。失败例未完成4s输入，也没有完整FD尾或最终指标，不能称为12例通过或用前三例替代C实机资格。该失败阶段尚未启动真实C联动，后续机理检查与候选结果如下。

[失败前缀分析](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-C-LINKAGE-FAILURE-ANALYSIS-001.json)在200Hz保存轨迹中最早看到C于1.510s、被动A于1.540s超出0.5rad/s。按已接合间隙的局部线性近似，历史弹性与惯量给出约52.23Hz模态；C已测内部速度延迟与力矩滞后在该频率合计约−101.79°，D=1的阻尼响应实部约−0.1604。因此正的D参数在此频率可能注入能量，零摩擦会暴露该问题。这个估算解释了检查方向，不是对非线性系统全部极点或新实物参数的证明；缩小激励幅度本身不能证明模态已稳定。

后续低D固定候选使用原生D码205（decoded D约0.250305）、rest FF码2048、正负14格增量，仍为4s内四个80ms脉冲，C40Hz元数据、历史动力学及12例参数矩阵不变。[C模型RESULTS002](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/c-linkage-model-results002/RESULTS.json)完整返回 **10个rc0、2个rc2**。两例失败均为J1零摩擦：初始gap phase−1／0的被动A最大行程为 **0.064739／0.054035rad**，超过原0.05rad门；C真值及报告门均通过，4s固定输入和禁能尾完整，仍不能将这两例计为通过。

原摩擦六例的A/C模型真值速度和位移均为0，所以其rc0不证明已经激发并识别了连接响应。随后RESULTS003将脉冲缩短为40ms，仍有相同两例被动A行程失败，末段最大位移几乎不变。保存轨迹显示，最坏0.5s准备阶段的“零请求”经floor编码仍产生负偏置，先推动无摩擦A/C；静止残差和最终neutral后的滑行继续累积位移。因此没有继续盲目减小脉冲。

RESULTS004尝试给首个准备目标补偿FF，被现有生产plan解析器拒绝：初始requested速度和力矩必须为0。这是输入拒绝，首例尚未进行动力学计算，余例未跑；未修改解析器或真机参数来绕过它。

最终固定模型候选保留首末FF请求0，改用D码164（decoded D **0.200244**），rest FF2048的名义静止残差降至约 **−2.98×10⁻⁶Nm**；四个脉冲为±14格、各40ms，并将最长ARM准备段从0.5s缩至 **0.05s**。最终neutral后100ms排FD及FD后0.5s尾段保留。[RESULTS005与总收据](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-C-LOWD-MODEL-CONCLUSION-001.json)的 **12例全部通过原运动门**：C真值最大速度0.342426rad/s、最大位移0.023113rad，被动A最大速度0.301768rad/s、最大位移0.043818rad。匹配的真机监督程序必须实施相同50ms准备期限并核对实际ARM/START时间，不能只改模型时间。

该结果支持低D有限小扰动准备；原摩擦例仍静止，且新工装的A/C参数尚未辨识。模型选择时真实C尚未使能；随后实施的C-lowd001另见下节，旧D1失稳、低D行程失败和无效输入记录均保留。

## B 真实有限探边：不确定结果与两端平台候选

两次均使用净31格、约±0.151404Nm，A/C禁能，持续监测同一累计角度范围。18项实际监督程序纯测试通过；对保存的物理模型接收样本重放分类器，近壁例形成停滞候选，自由例未形成候选。重放没有重新模拟早停轨迹，也不替代真实接触确认。

| 记录 | 方向 | 有效观察 | 最大前向移动 | 结果 |
|---|---|---:|---:|---|
| [B-scout001](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-B-SCOUT001-CONCLUSION.json) | 正 | 3.0567s | 0.012207rad（约0.70°） | 无持续进展，有限提前结束；不足0.02rad接触候选门 |
| [B-scout002](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-B-SCOUT002-CONCLUSION.json) | 负 | 2.5548s | 0.004196rad（约0.24°） | 同样无法判定接触 |

前两轮均无运动保护触发，记录合格，正常禁能及独立新鲜禁能确认成立。正／负轮的速度峰分别0.15873/0.18315rad/s，native力矩估计峰0.26129/0.23687Nm。当时两轮共用的角度范围为−332.744604至−332.732397rad；反向轮没有重置历史范围。低输入下静摩擦与邻近挡板均可能造成停止，这两轮不能标注刚面或硅胶面。

净51格模型检查后，第三、第四轮使用同一固定幅值和跨轮累计范围，A/C继续禁能。以下直接核对两份result中的 `edge_observation.decision`、保护结果、记录质量与停止确认，保留 `physical_contact_proven=false`：

| 记录 | 方向 | 有效观察 | 加载平台候选位置 | 有限协议结果 |
|---|---|---:|---:|---|
| [B-scout003 result](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/B-scout003/result.json) | 负 | 21.6056s | −334.678685rad | 下端 `plateau_candidate`，正常提前禁能 |
| [B-scout004 result](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/B-scout004/result.json) | 正 | 47.9918s | −328.991266rad | 上端 `plateau_candidate`，正常提前禁能 |

两轮均 `success/completed/recording_qualified/stop_confirmed=true`、无运动保护违例，同时 `full_plan_completed=false`。负／正轮反馈速度峰为 **0.329670／0.378510rad/s**，报告力矩峰 **0.275946／0.266178Nm**，native估计峰 **0.310134／0.383394Nm**；这些是已交付样本和估计的门内结果。第四轮生产者因监督程序有意提前结束而返回1，已回收，不能仅按该返回码另判运动协议失败，也不能将其改写成跑满60s。

[第四轮结论](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-B-SCOUT004-CONCLUSION.json)给出两个加载平台候选间距 **5.68741894rad（约325.865°）**，与用户所述近一圈的有界转角相容；它不是已经标定的无载墙间距。第三轮禁能后B位置约−334.677541rad，第四轮禁能后约−328.992029rad，加载点与卸除后的读数分开保留。该轮[独立禁能复核](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/scout-inputs/B-scout004/AFTER.json)确认三轴反馈新鲜、phase/status均0，controller停止确认。材料方向、弹性压缩、接触刚度及硬接触控制性能仍未验收。

## B-local001：上端重复加载，尚不能拟合材料刚度

[B-local001结论](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-B-LOCAL001-CONCLUSION.json)与[实际结果](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/B-local001/result.json)确认4s固定表完整完成：P0/D1，在上端候选附近交替净31格、rest、净51格、rest，各档重复两次，八段实际目标切换均有记录。A/C保持禁能，无保护违例；B已交付速度峰为 **0.061050rad/s**，距本轮原点最大位移 **0.000762951rad**，报告／native估计力矩峰为 **0.271062／0.310134Nm**。正常禁能、记录检查及[独立三轴禁能复核](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/local-inputs/B-local001/AFTER.json)通过，累计角度范围未扩大。

按实际wire切换对齐的[保存分段统计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-B-LOCAL001-SEGMENTS.json)中，两次净31格加载的位置中位数均为 **−328.991648rad**，两次净51格均为 **−328.991266rad**；两档相差仅一个compact编码格。B81输出角度在八个统计后段窗口中均为同一个读数，不能据此覆盖完整切换瞬态。它支持所选负载下的重复平台，尚不足以区分编码量化、传动微动与材料压缩，不能据此拟合刚度或认定刚性／硅胶面。rest仍含D1，既不是无力真值，也不保证已离墙；`physical_contact_proven=false`保留。

## C-lowd001：低D小输入路径完成，尚非联轴器辨识

[C-lowd001结论](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-C-LOWD001-CONCLUSION.json)与[实际结果](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/C-lowd001/result.json)确认最终固定profile的4s真实C激励完成：D码164、rest FF2048、四个±14格且各40ms的脉冲，首末FF请求0、请求预算.08Nm；A禁能被动连接、B禁能。运行前只读核对C为40Hz。producer实际ARM至START为 **2.188949ms**，host发送ARM至观察START为 **2.570026ms**，均在固定50ms预算内，末summary与启动时标一致。这是软件时标证据，不是物理硬实时保证。

A/C各检查2280／2282条已交付compact反馈，速度峰为 **0.061050／0.036630rad/s**，距各自原点最大位移读数均为 **0.000381476rad，即一个compact编码格**；C报告力矩峰为 **0.090354Nm**、native估计峰为 **0.075708Nm**。原观测门无违例，记录合格，正常禁能与controller停止确认成立，[执行收据](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/c-lowd-inputs001/RUN.json)确认子进程退出，[独立复核](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/c-lowd-inputs001/AFTER.json)确认三轴新鲜禁能。这个幅度只支持所选小输入路径完成，不能辨识AC刚度、间隙、惯量或取得更大输入资格；异步A+C位移和没有作为验收门，C请求／估计力矩也不是给A的已校准外力。

## AC连接与AB双边模型首轮：接触前触发保护

主研究模型保持AC机械连接、AB双边控制、C电气禁能，只向C施加固定模型外力；矩阵为 **K500/K1000 × B下／上面 × 两种刚／软面方向，共8例**。C外力幅值.6Nm，上升.5s；连接间隙和材料参数仍是先验，不能把这个外力场景当成C原生电机驱动资格。[软件资格收据](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ac-ab-contact-model-results004/ROOT-QUALIFIED.json)确认23项纯测试通过，并在启动修正后重新构建、回归：指定旧K500/T.04案例的trace、events、RX、control四份文件均逐字节相同。软件资格不等于新接触协议通过。

[RESULTS004](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ac-ab-contact-model-results004/RESULTS.json)的 **8例全部返回rc2**：C在穿越假设的AC间隙时，先触发原 **0.5rad/s** 已交付速度门。上／下面场景分别在模型时钟 **0.708／0.710s** 请求STOP，均撤除外力并完成FD应用后的0.5s尾段，停止确认全部成立。八例B墙接触记录均为空、墙功为0，`protocol_complete=false`、`contact_observed=false`；K和材料方向的接触前结果相同。因此这轮尚未比较K500/K1000的接触稳定性，也没有得到材料或真实硬接触资格。见[首轮结论](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-AC-EXTERNAL060-FAST-CONCLUSION-001.json)。

前序失败均保留：results001因缺构建环境未启动编译／模型；results002因GTest标签重复编译失败；results003已通过23项纯测试与旧回归，但首个新案例在ACTIVE前因多圈绝对位置不能直接编码为启动MIT位置而被拒。results004只修正可编码的启动neutral，没有重置物理坐标或放宽运动保护。

下一固定选择仅将C外力上升时间 **.5→2s**，保留.6Nm幅值、.5s基线、1s保持、.02s下降及撤力后5s观察，模型、控制器、codec、延迟、保护门与STOP尾段均不变。[慢升力结果](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-AC-EXTERNAL060-SLOW-CONCLUSION-001.json)仍为 **8例全部rc2**，上下方向分别约在1.248／1.250s因C速度触发保护，B尚未接触，全部停止确认。23项纯测试和旧轨迹逐字节回归仍通过；它们不改变接触协议失败的结论。

![快慢升力在AC间隙内的启动与停止](assets/ac-reconnected-20261117/ac-external-force-precontact-stops.svg)

图为K500上方向、同一材料假设的两条模型轨迹。两种升力速度都在C越过间隙前触发保护。[先验诊断](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-AC-BREAKAWAY-PRIOR-DIAGNOSTIC-001.json)表明，所用静摩擦与动摩擦之差足以导致脱粘后的加速；静摩擦值是继承假设，不能当作新C实测。图中的真值是模型状态，非硬件测量。

## 原生C驱动：名义8例完成，材料与实际工况仍待验证

随后保留相同K500／K1000、上下方向与两种材料排列，改用真实Plan解析器、MIT量化、Bus使能／禁能和电机内部延迟路径驱动C，外加理想C力为零。固定输入为D码164、约0.6Nm缓升加载，计划长3.52s；分别限制使能后的neutral准备、ARM准备为50ms预算，撤回后100ms内请求C禁能，并从新鲜C禁能反馈起保持AB控制5s。零请求经量化不等于零物理力矩。完整源码、CSV和时序见[模型方法](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/native-model-v1/METHOD.md)。

[ROOT核对结论](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-NATIVE-C060-MODEL-CONCLUSION-001.json)确认32项纯测试、旧AB探测和旧外力失败轨迹的逐字节回归通过；新8例均rc0，发生B接触、未触发原运动保护，完成C禁能后的5s观察和最终停止。八例合计最大已交付速度约 **0.402930rad/s**、模型真值速度 **0.455831rad/s**、模型真值距原点位移 **0.0181445rad**、模型电机力矩 **0.724998Nm**。这些只属于所选模型，不能代替物理接触力峰值或真机资格。

接触与脱离分别核对：K500上方向、上端为软面的模型在整个观察尾段保持接触；K500下方向、下端为软面的模型曾短暂离开，随后又接触至AB停止。因此`contact_detached_observed=true`仅表示曾出现脱离，不能解释成持续分离。两种K500刚面模型在5s尾段的相对角度真值范围约为 **6.17／6.72mrad**；这是含卸载瞬态的范围，既不是3–80Hz振动RMS，也不是最终平稳验收通过。

这8例仍固定J1、原摩擦、AC间隙中心及B距候选墙2mrad。真实B当前更靠近上端候选，联轴器相位和新惯量尚未辨识；接下来补查当前初值与AC参数敏感性，并完成父进程、独立监视器及双来源记录的联合时序检查。没有据8例结果直接放行较大C真机输入。

## K20–K1000软件候选：构建与隔离生命周期通过

[隔离软件候选](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-K-RANGE-SOFTWARE-CONCLUSION-001.json)已构建，5个测试套件共112项检查通过，含原K500计算的逐位回归。候选将固定控制配置的名义K参数域扩展至20–1000，native P上限及既有输出路径保持原约束；尚未替换现场节点。

[隔离节点生命周期](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-K-RANGE-PRIVATE-CONCLUSION-001.json)使用独立ROS域、仅回环通信和合成电机状态，确认停机时有效K可设置、越界值被拒绝、K1000实际参与计算、运行中修改被拒绝，以及STOP清除历史后可用新原点重启K20。首次测试在START前因测试代码将整数类型与Enum直接比较而失败；仅修正测试比较，第二次通过，候选二进制未变。该检查没有启动真实电机。

该配置的名义弹性响应为 `K[0.025+0.975/(1+0.5s)]+60(0.04s)/(1+0.04s)`：静态增益为K，高频极限为`0.025K+60`，K20／K500／K1000分别为60.5／72.5／85Nm/rad。因此各K并非仅作同倍数缩放，尤其低K也须重新验证。原[完整验收范围](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/ACCEPTANCE-v1.json)中的9个真机K点、低速双向重复、频谱、释放、长时及人工触感要求仍保留；上述软件和名义接触模型结果不表示完整目标完成。

## K点筛查与当前初值敏感性：保留失败，不放行原0.6Nm联合真机输入

将实际K范围候选的core和共享弹簧实现放入隔离模型后，32项纯测试通过，10个旧／原生案例的完整轨迹家族逐字节相同，见[数值一致性收据](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/native-k-range-results001/ROOT-CONCLUSION.json)。随后仅扩展原生C场景的K准入域，保持所有动力学、输入和保护；旧路径回归及8个无效输入拒绝检查通过。

[9个K点×4种面／材料假设](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-K-NATIVE-LANDMARK-SCREEN-CONCLUSION-001.json)共36例，**35例协议完成，1例失败**。唯一失败为K300下端刚面：模型时钟3.632s撤回初段，C已交付速度峰为 **0.500611rad/s**，越过原0.5rad/s门；C真值峰约 **0.541539rad/s**，随后ABC停止确认。此例没有完成C禁能后的5s ACTIVE观察，不能拿停止后的静止段补成通过。

![不同K下的刚面卸载瞬态](assets/ac-reconnected-20261117/native-release-k300-guard.svg)

图中K300橙色点线表示提前请求STOP；其后曲线属于异常停止尾段。不同K的卸载前AC储能与释放响应不同，端点K500／K1000通过不能推出中间K都通过。35个完整模型尾段另按固定窗口计算了真值频谱，属于静止／贴合条件下的模型诊断，不替代原低速运动频谱验收。

为贴近当前初始位置，另保存新鲜三轴禁能快照：A **8.954427rad**、B **−328.992029rad**、C **5.216200rad**；B距上端加载候选约0.763mrad。固定K500上方向，交叉两材料假设、AC初始间隙相位−1／0／+1、A/C共同惯量1×／4×、A/C原／零摩擦，B参数保持原值。新源码37项纯测试与旧10个案例的逐字节回归通过。[24例敏感性结论](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-NATIVE-C060-SENSITIVITY-CONCLUSION-001.json)为 **17例完成、7例触发保护**：

- 6个J1零AC摩擦工况在1.188–1.218s加载中，因A速度或native力矩估计触发停止；当时C尚未执行撤力。
- 1个J1原摩擦、上端刚面、AC相位+1工况在3.630s卸载时触发C速度门，已交付／真值峰约0.525031／0.603511rad/s。
- 全部异常停止确认成立。最坏零摩擦例的C真值滑行总位移约0.061928rad，说明0.05rad观测保护是停止触发条件，不能当作连续物理位移的硬界。

![低摩擦敏感性中的加载增长](assets/ac-reconnected-20261117/native-zero-friction-growth.svg)

在上端刚面、J1、间隙中心这一固定对照中，零AC摩擦模型A真值速度RMS在0.6–0.8／0.8–1.0／1.0–1.18s依次约 **0.00612／0.08487／0.29025rad/s**；0.6–1.18s有限窗描述性谱峰约 **70.69Hz**。这些窗口全部早于STOP；原摩擦对照中的A仍静止，没有可定义的速度谱峰。见[前缀诊断及零功率谱勘误](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-NATIVE-LOADING-PREFIX-DIAGNOSTIC-002.json)。不能仅凭原摩擦静止尾段认定抑振成功，也不能将该模型频率当作新真机已测频率。

当前0.6Nm联合输入没有取得真机准入。[四组因果对照](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-NATIVE-FOUR-DIAGNOSTIC-CONCLUSION-001.json)已保持原C输入和保护执行：45项纯测试、6组旧轨迹家族逐字节回归通过，但四组完整协议均失败、均确认停止。

| 单项改变 | 首次保护 | 固定加载窗2.65–3.55s的模型诊断 |
|---|---|---|
| A内部速度延迟置零 | 卸载3.626s，速度门 | A速度RMS 0.00475rad/s；相对位置3–80Hz RMS 0.0275mrad |
| A力矩响应时间常数置零 | 卸载3.626s，速度门 | A速度RMS 0.00686rad/s；相对位置3–80Hz RMS 0.0185mrad |
| 移除AB公共速度参考 | 加载1.120s，发布前native估计门 | 尚未接触即停止，没有该加载窗 |
| Dc降至0.15、Dl保持0.2，native D降至0.5 | 卸载3.624s，速度门 | A速度RMS **0.16915rad/s**；相对位置3–80Hz RMS **0.4288mrad**、去趋势峰峰值 **1.9749mrad**，描述性谱峰 **58.89Hz** |

前两项是理想化诊断，不能在真机上直接实现。降D仅越过了早期保护时刻，加载振动仍明显，不能称为修复。三项较晚失败均在C的source-neutral于3.621s应用、原生D撤去之后，仅过3–5ms便触发保护，早于正常C禁能及其后5s观察。异常STOP后禁能滑行的速度／位移峰值另行保存，未混入加载窗结果。上述短窗使用模型真值、去线性趋势后的Hann描述谱，不是原5s低速验收口径。

固定主机阻尼候选现已拒绝：保留native D=0.5，使用现有8ms速度滤波输出增加成对差模阻尼，每侧增益0.5，理想低频差模阻尼为1.5、公共阻尼仍为0.2。[54项纯测试及4组默认旧轨迹逐字节回归通过](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/native-host-damping-results002/ROOT-QUALIFIED.json)，但唯一先选的上端刚面／J1／零AC摩擦／间隙中心模型在 **0.342s** 因A已交付速度触发保护，**早于0.6s开始的C缓升加载，尚未接触B墙**，随后确认停止。按[预先固定的决策](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-NATIVE-HOST-DAMPING-FIRST-CONCLUSION-001.json)关闭该候选，没有继续另外两例或调整增益。初次准备仅因ROOT将散列清单相对路径错误地按工作目录解析而在编译前退出；修正路径后，候选源码不变。

这与[相位补充分析](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/VP-NATIVE-HOST-DAMPING-ADDENDUM-001.md)的风险一致：理想同端口低通阻尼具有耗散性质，但实际测速滤波、采样传输及执行器响应共同增加相位滞后，不能直接将请求的正阻尼当作整机正阻尼。失败只否定这个固定候选，不是否定全部主机阻尼方法。

## C撤回阻尼对照：卸载加速早于source-neutral

另将Dc015原例的C撤回窗口作单项反事实：仅在source-neutral至原定FD之间保留D码164，P/V/FF请求仍为0，原FD期限、AB观察及保护不变。这不是实际生产者的neutral行为，不能算真机或标准协议资格。首版只修改重复MIT帧，漏掉单独发送的第一帧；逐列审计发现仍有2ms D0，已保存[覆盖不完整记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-C-NEUTRAL-COUNTERFACTUAL-V1-LIMITATION.json)。

[修正后的完整对照](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-C-NEUTRAL-COUNTERFACTUAL-CONCLUSION-002.json)确认从3.621s首帧应用至3.625s异常FD前所有8个2kHz样本均为D164／FF2047；46项纯测试的源码依赖未变，原Dc015六份轨迹家族逐字节一致。反事实仍在 **3.624s** 触发相同速度门，停止确认，没有完成5s观察。因此保留这段C阻尼没有延后本例保护。

![卸载真值速度、已交付反馈、请求及C阻尼对照](assets/ac-reconnected-20261117/native-neutral-causal-prefix.svg)

[前缀对照](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-C-NEUTRAL-PREFIX-DIAGNOSTIC-002.json)显示，原例和反事实在3.621s前所有保存列完全一致；卸载窗口中C／A模型真速度分别在 **3.6135／3.620s** 的保存点已超过0.5rad/s，早于D撤除。保护由延迟后的反馈在3.624s触发。图中C前馈下降时AB慢弹簧账本仍约−0.6Nm，需继续分析记忆力、快速卸载与AC间隙／储能的共同作用，不能将时间相邻直接归因为C禁能。橙色区域为异常STOP尾段；请求和账本均非机械力矩测量。

联合父程序与双来源记录器补上了子进程回收期间的晚到重新使能锁存、再次停止、最终新鲜禁能复核，且失效后不能恢复PASS。[最终33项纯测试通过](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/joint-software-checks003/ROOT-PURE.json)；中间一次快照因源文件变化被散列检查拒绝，尚未执行测试的记录保留。独立监视器27项及追加1项通过。这些软件检查不改变模型失败和真机尚未准入的结论。

## 局部相位分析与下一项小幅辨识

[主频近似计算](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-LOCAL-PHASE-ANALYSIS-001.json)保留实际离散8ms滤波、弹簧Tustin递推、A/B不同采样和应用时刻，以及实际量化后的D系数。A的主机速度反馈通路在30.435／58.889／70.690Hz的滞后分别约 **129.29°／203.95°／229.28°**，因此请求的正阻尼系数不能直接解释为这些频率的正耗散。这里没有把电机本地速度反馈错误地再串入主机采样保持。

在B静摩擦粘住、AC尚未接合的局部分支，加入已拒绝的主机阻尼后，找到的振荡根由衰减率约−14.90/s、23.60Hz，变为增长率约+11.29/s、29.76Hz。AC已接合且B约束固定的分支，Dc015本身存在约+0.158/s、58.60Hz的弱增长根，增加该主机阻尼后为约+8.33/s、57.93Hz。自由AB滑动分支也存在增长根；它不能用于将实际粘住的B当作始终滑动。

[原生速度反馈自项的补算](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-NATIVE-SELF-PORT-PHASE-001.json)还显示，在58.889Hz，模型C的D164通路因内部速度延迟和力矩响应合计滞后约113.28°，有效速度阻抗实部约−0.05914Nm·s/rad；A的D约0.5同频实部约+0.06266。70.69Hz时两者实部均为负。这里只计算所选有效模型的本地反馈自项，没有主机保持或报告滤波，不是实测功率，也不能据此将C认定为唯一失稳原因。它说明“C驱动并带D”与“C禁能但保留机械连接”有实质差别，值得在完整模型中单独检查。

这些结果与[保存前缀的描述性频率](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-NATIVE-HOST-FIRST-PREFIX-002.json)相符，但只是有限求根的主频近似，既未证明找到全部根，也不是完整采样系统或带摩擦／间隙／量化切换的全局稳定证书。前缀首版误将`coupling_active`模型启用标志解释为AC接触，已在002改用非零`coupling_extension`；两例在0.342s前实际均未接合。下一控制设计需分别检查约30Hz自由模态和约59Hz接合模态，并量化相位补偿的噪声放大代价。

[进一步的离散周期映射](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-EXACT-SAMPLED-CONCLUSION-001.json)已完成固定四项计算：32kHz物理子步、500Hz控制、真实分数延迟／交错采样／保持，以及原滤波和Tustin状态，共441个状态。B固定且AC未接合时，A约23.623Hz模态衰减率为−14.974/s；增加已拒的主机阻尼后，出现29.798Hz、+11.165/s增长模态。AC接合时，原Dc015为58.601Hz、+1.048/s，增加主机阻尼后为57.946Hz、+9.236/s。全部特征对归一化残差小于3.4×10⁻¹⁶；自由C的结构平移单位根单列，不误认为A振荡。

这里的完整性只针对明确去掉量化、摩擦／间隙切换、饱和和启停的局部线性离散系统。接合原例的增长率比主频近似高约0.890/s，频率却接近；因此另选仅该分支的64kHz积分步敏感性，检查旧时刻AC力在子步内保持造成的数值影响。不能直接把32kHz增长率当作实体机构实测或全局稳定结论。

[64kHz复核](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-DC015-GRID-COMPARISON-001.json)已完成。局部接合模态变为58.603Hz、+0.60246/s，仍增长；两档的一阶外推约+0.15685/s接近原主频近似，但两个网格不构成收敛证明。随后仅把原Dc015非线性模型的积分率改为64kHz，输入与物理参数文件逐字节相同、控制仍500Hz；两档都在 **3.624s** 触发已交付速度保护并确认STOP。固定加载窗的A速度RMS从0.16915降至0.10682rad/s，相对位置3–80Hz RMS从0.42879降至0.30311mrad，描述性主峰均58.889Hz。步长显著影响振幅，释放失败则在两档都保留；这些短窗指标仍不属于原5s验收。

另准备一次独立的小幅C辨识：保持已有D164、最大前馈请求0.08Nm、A/B禁能及原0.5rad/s、0.05rad、0.8Nm观察门，在4s计划中只用一个 **+14码、100ms** 脉冲，其余保持原rest2048。它可能提供超过一个编码格的A/C响应，不能保证克服静摩擦，也不能单凭一条单向响应唯一辨识惯量、摩擦与间隙。见[固定输入与信息边界](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/c-small-identification-preparation/DESIGN-DRAFT-001.md)。这项辨识不替代0.6Nm接触工况或完整K范围验收。

复用审查发现旧C小输入模型将ENABLE和ARM同时入队，且没有覆盖实际Enabled期间的全部neutral重复帧；旧实际程序也缺少独立的ENABLE至ARM、撤回至FD绝对时限。[旧成功记录的TX复核](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-C-LOWD001-SAVED-TIMING-001.json)显示该次ENABLE至首D164约4.063ms、neutral至FD约6.741ms，但历史观测不构成下一次的时限保证。新模型与程序正在补齐两个50ms准备观察预算、独立100ms撤回期限和FD应用后的完整0.5s尾段；没有沿用旧模型通过结果直接启动新动作。

新的单100ms模型已补齐上述固定时序，并使用实际冻结的Plan解析器。首版fixture编译成功、独立检查编译因共享头缺少直接包含`runtime.hpp`而失败；补齐头依赖后5组有限输入／codec／时钟／设备检查通过，**12例中10例通过、2例失败**。J1／J4零摩擦、间隙相位+1的被动A峰值角位移分别为 **0.052983／0.053498rad**，超过原0.05rad门，在1.315／1.890s的保存点已越界，均早于source-neutral；C各项门仍通过。见[100ms保留结论](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-SINGLE100MS-MODEL-CONCLUSION-001.json)。这是完整固定计划后判定失败，不是模拟了即时保护停止；未上机。

在这项辨识任务内，另明确选择同幅度 **80ms** 单脉冲，将单向输入时间缩短20%，其他物理参数、两个准备预算、100ms撤回及原门不变。C约0.032rad的单向净移动加上约0.0214rad的完整间隙，是前例A超过0.05rad的具体包络问题；缩短输入旨在减少这部分移动，不将较小输入认作100ms或高K验收通过。执行前发现两处说明文字误将撤回100ms写成80ms，已修正；数值始终为3200积分步／100ms，准备版本记录保留。

[80ms新结果](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-SINGLE80MS-MODEL-CONCLUSION-001.json)的5组有限检查及12例全门均通过。A／C真值最大角位移约 **0.046670／0.025366rad**、速度约 **0.337164／0.342546rad/s**，C真值力矩约0.068373Nm。原摩擦先验下仍静止，不能保证实际取得超过一个编码格的响应。对应的v4监督程序随后通过55项纯测试及真实12例证据合同检查；100ms准入保持关闭。

[唯一一次C-single80ms001真机动作](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-C-SINGLE80MS001-CONCLUSION.json)已完成。原始CAN含一个C ENABLE、40帧选定脉冲，实际脉冲保持约79.919ms，A/B无ENABLE或MIT。ENABLE提交至ARM目标观察约6.630ms、ARM提交至START观察约2.088ms；固定计划结束至FD原始TX约1.159ms、至匹配的禁能RX约1.997ms。此次及时FD早于下一次neutral目标MIT发送，所以没有D0中间帧；来源NEUTRAL请求与物理禁能证据分别保存。之后完整0.5s禁能尾、子进程回收后新鲜禁能复核均通过。

A/C观测最大角位移仍各为 **0.000381476rad**，只出现原点及相邻一个反馈格；C速度／报告力矩峰值约0.036630rad/s／0.070818Nm，被动A速度约0.061050rad/s。未越原门，但信息结论是**激励不足**，没有完成联轴器辨识，也没有放行更大的C输入或高K接触。保存数据审计先后修正了“必有neutral MIT先于FD”和“compact RX为7字节”两项错误假设，实际8字节原始记录未变、真机未重跑。累计115／106／123，ABC新鲜禁能，生产b38/K500/T.04未变。

## C禁能、AC保持连接的B单脉冲

[新固定协议的24例模型](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-PASSIVE-C-AB-PULSE-CONCLUSION-001.json)已全部完成，先行46项纯检查及四组旧场景的全部轨迹文件逐字节回归通过。控制保持生产K500/T.04/Dc.65/localD.2，只在ACTIVE+2s给B额外+.3Nm、20ms；C始终电气禁能，AC机械连接保留。24例覆盖两种上端材料假设、A/C惯量1×/4×、原/零摩擦、间隙相位−1/0/+1；实际绝对起点取C-single80ms001之后的独立禁能记录。

每例B的非零注入均应用10帧，后继零注入MIT及其匹配反馈之后，AB继续ACTIVE至少 **5.057s**，然后STOP并观察完整0.5s禁能尾。C的ENABLE/MIT均为0、没有理想C外力。24例均满足模型接触持续条件，其中12例在撤注入后脱离；协议完成与脱离分别记录。32kHz矩阵中A/B/C模型真速度峰值约 **0.10357／0.16532／0.02540rad/s**、全记录最大角位移约 **13.282／0.897／22.460mrad**。这些最大值包含STOP后尾段，不能称为ACTIVE余振幅或真机测量。

鉴于前述积分误差，另选被动C位移最大的J1／零摩擦／间隙+1／上端弹性面，保持源码、输入和物理参数逐字节不变，只提高到64kHz。[该项也完成原协议和门限](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-PASSIVE-C-64K-CONCLUSION-001.json)，C最大角位移约22.657mrad；A在STOP后滑行的结果明显依赖这条非线性轨迹，两档最大角位移分别13.282与1.452mrad。因此不把有限门内通过写成轨迹已数值收敛或低速平顺性验收。

![C禁能B单脉冲的32与64kHz模型轨迹](assets/ac-reconnected-20261117/passive-c-pulse-grid-v2.svg)

图中灰色为STOP后的禁能尾，橙色为额外B脉冲；两条轨迹均未在该例中脱离弹性面。C即使电气禁能仍会因AC机械连接运动，零摩擦先验下尤其明显。[图源记录](assets/ac-reconnected-20261117/passive-c-pulse-grid-v2.sources.json)保留两份实际模型数据散列。首版图的B图例遮住局部峰值，已另存并调整为当前版本，未重跑模型。下文补上当前连接工装的一次真实B单脉冲结果；原AC断开工装的执行合同没有直接用于当前连接。

## 瞬时位置项两点平均：局部筛查通过，完整释放失败

[固定四项局部离散分析](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-TWO-TAP-LOCAL-CONCLUSION-001.json)只将Dc015候选的瞬时位置项改为当前／前次原始误差的等权平均；慢弹簧与Maxwell记忆仍吃原始误差，其他参数和时序不变。四项都将B的局部位置和速度固定为 `qB=vB=0`，C始终保持主动原生D164。32／64kHz积分、500Hz控制下，AC未接合、AC接合两分支均未出现单位圆外模态，全部441／865个特征值已保存，最大归一化残差小于6.5×10⁻¹⁶。

| 固定局部分支 | 32kHz主要振荡模态 | 64kHz主要振荡模态 |
|---|---|---|
| AC未接合、B固定 | −6.695/s，22.033Hz | −6.668/s，22.023Hz |
| AC接合、B固定 | −2.847/s，58.173Hz | −3.311/s，58.176Hz |

负增长率表示该线性模态衰减。接合原例约59Hz的弱增长被消除，但AC未接合时的A模态比原32kHz的−14.974/s衰减更慢；独立C的结构平移单位根单列。该结构保留名义DC K，在500Hz理想低频展开中增加约 **−0.0725Nm·s/rad** 的速度阻抗项，不能称为增加正阻尼或证明无源。实现定义是两个接受样本的平均，在实际采样抖动下不能等同于固定连续时间滤波器。

这里的 `free_A_B_sticking` 中“free”只指AC松弛、未接合，B仍固定，并非AB自由运动。这是带C主动原生阻尼、K500/Dc015的局部模型，与上节生产K500/Dc.65的被动C真机准备不同。局部计算未包含量化、摩擦、间隙切换、饱和和启停，**没有覆盖C禁能与B离墙滑动的模式**，不能用这四项通过解释完整释放稳定。

随后[完整非线性首例](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-NATIVE-TWO-TAP-FIRST-CONCLUSION-001.json)已执行：51项纯检查通过，四组旧案例全部 `trace.csv*` 逐字节相同，包含原Dc015的失败结果。新增候选保持实际3.52s C计划、物理参数、保护和停止时序，只平均即时位置项；仍在 **3.624s** 触发已交付速度保护并确认STOP，没有完成C禁能后的五秒ACTIVE观察。按预先决策关闭这个固定候选，未扩展矩阵或部署。

| 固定加载窗2.65–3.55s，模型真值 | 原Dc015 | 两点平均 |
|---|---:|---:|
| A速度RMS | 0.16915rad/s | 0.01487rad/s |
| 相对位置3–80Hz RMS | 0.42879mrad | 0.08687mrad |
| 相对位置去趋势峰峰值 | 1.97488mrad | 0.44823mrad |
| 该短窗描述性谱峰 | 58.889Hz | 14.444Hz |

[同窗分析](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-TWO-TAP-TRACE-COMPARISON-001.json)说明加载振动显著减少，释放问题却仍存在。新例3.620s时C的已应用FF约−0.01221Nm，A慢弹簧账本仍约−0.59286Nm；C真速度已约0.61967rad/s。新例C在3.618s的保存点先超过0.5rad/s，仍早于3.621s撤除C原生D。3.600–3.624s应用时序对齐的A名义耦合保持功约+2.189mJ；它不含原生阻尼、编码残差和执行器力矩动态，不能当作实测电机功或无源证书。这支持继续区分高频加载振动与慢态力释放，不能将加载指标改善称为完整修复。停止后滑行最大值另存，未混入上述加载窗。

[慢态替代的结构约束备忘](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-SLOW-MEMORY-FIR-CONSTRAINTS-001.md)进一步说明：非平凡因果FIR若同时保单位DC增益和零一阶延迟矩，必有负系数，最坏有界误差的L1增益大于1；对理想常值骤归零，其非零残余核也必换号。这不等于证明所有方案不被动，但排除了把“无一阶滞后、无噪声代价、单向平滑撤力”同时当作免费收益。下一设计需先明确释放尾、同步和编码余量的可行约束；尚未选择新的阶数或系数。

<a id="release-observation-only"></a>

## 保留失败后继续观察：闭环大运动持续，禁能滑行另计

为区分释放瞬态、保护STOP后的滑行与继续闭环的运动，ROOT执行了[唯一固定离线诊断](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-RELEASE-OBSERVATION-ONLY-CONCLUSION-001.json)：原avg2、Dc=.15、J1、零AC摩擦、间隙phase0、上端刚面及输入保持不变。只在显式诊断分支中，五类有限观测越界继续记录永久FAIL而不提前STOP；原非有限、核心控制、codec、时序与数值完整性失败仍致命。57项纯检查通过，关闭诊断的六份旧输出（含摘要）逐字节回归；开启后首个3.624s违规之前的五份CSV原字段与事件也一致。原候选仍关闭，诊断不提供硬件准入。

[同源同case的64kHz复核](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-RELEASE-OBSERVATION-64K-CONCLUSION-001.json)也保留3.624s速度FAIL和rc2。两例均按原时序于3.620s请求C neutral、3.720s请求FD、3.721s实际禁能、3.722s获得新鲜C-off；AB继续闭环至8.722s才STOP，8.723s应用FD，再观察至9.223s，末三队列为空。`diagnostic_schedule_completed=true`只表示这套观察时序完整，原 `protocol_complete=false` 和失败资格没有恢复。C没有新增外驱或重新使能，AC机械连接仍在；AB五秒内持续供能，不能把这一段称为全系统自由滑行。

[分段统计002](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-RELEASE-OBSERVATION-COMPARISON-002.json)将运行中的释放窗口与AB禁能尾分开。下表角度取保存的2kHz模型真值；“距初值最大角位移”不是峰峰值，也不是实际设备测量。

| 指标与窗口 | 32kHz物理步 | 64kHz物理步 |
|---|---:|---:|
| AB仍ACTIVE的释放窗 `[3.722,8.722)`：A/B/C距初值最大角位移 | 0.632968／0.713762／0.686550rad | 0.703042／0.781609／0.755045rad |
| AB禁能尾 `[8.723,9.223]`：A/B/C距初值最大角位移 | 0.928840／0.899990／0.921688rad | 4.538916／2.546728／4.535526rad |
| 五秒释放窗相对位置3–80Hz RMS | 243.787984mrad | 245.198592mrad |
| 同窗描述性谱峰 | 16Hz | 16Hz |
| 释放末1s相对位置峰峰值 | 0.676224rad | 0.676080rad |

两档在闭环窗口内都出现23rad/s量级速度和持续饱和，末秒仍有大幅运动；这一固定先验下，继续观察没有得到小幅衰减。末1s的A/B模型电机功积分分别为32kHz的4.0198／3.3976J、64kHz的3.9052／3.8957J，支持区分持续供能与自由滑行。这些功值来自保存2kHz真值力矩乘速度的梯形积分，不是完整物理步能量平衡、实测电机功或无源证明。谱采用同一五秒模型真值重采样至500Hz、Hann Welch1000/500及逐段线性去趋势，属于失败反事实的描述性指标，不是原真机验收结果。

![保留FAIL的32与64kHz闭环释放及独立禁能尾](assets/ac-reconnected-20261117/release-observation-comparison002.svg)

图上两幅仅显示AB仍ACTIVE的五秒；左下从AB FD实际应用时刻重新计时，显示额外0.5s禁能滑行。[图源记录](assets/ac-reconnected-20261117/release-observation-comparison002.sources.json)绑定两条原始轨迹。64kHz约4.54rad的全记录最大角位移主要出现在这个禁能尾，不能称为运行释放振幅。两档虽然均有约16Hz峰，长期漂移、停止相位和滑行差异仍明显，尚未证明数值收敛，更不是此前AC断开、手持工况4–5Hz现象的定量复现或真机预测。

原摘要的 `contact_detached_observed=false` 受原 `complete=false` 门限制，并不否认保存的几何信息：32kHz的 `first_detached_after_release=3.722s` 表示此前曾接触、从C-off观察起点起首次双面穿透均为零，不能据此认定持续脱离；其后仍记录接触。002还修正了001只数正墙力、漏掉负上壁力的问题：两档首释放秒的非零墙力样本比例均为0.002，末秒均为0。该比例只是保存样本上的力指示，不是连续穿透或脱离证明；001保留为已纠正历史。

下节的B可动、C禁能局部分析现已执行，发现旧四图未覆盖的增长模态。此次没有硬件动作；[分析后的只读复核](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-MODEL-ANALYSIS-READONLY-001.json)确认ABC新鲜禁能，生产不变，计数仍为 **118／108／125**。

<a id="free-b-passive-c-local"></a>

## B离墙、C禁能的遗漏分支：出现约22.65Hz增长模态

[固定两图分析](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-FREE-B-PASSIVE-C-LOCAL-CONCLUSION-001.json)保留avg2／K500／Dc=.15及原采样、插值、交错发送、原生速度反馈和执行延迟，只恢复B的真实物理状态并令C每步电机力矩为零。AC保持单面接合，B不受墙约束；B摩擦取趋近零速的单侧滑动切线，包含原黏性斜率，固定符号库仑载荷在扰动中相消。它不是零速静摩擦导数，也不模拟反转、间隙切换、饱和或实际高速轨迹的切线。

先用未改动的旧函数重建四张B固定／C主动阻尼矩阵，与全部原矩阵逐字节一致，再计算新两图。全部特征根、左右特征向量及物理位置／速度分量均保存，没有只挑选接近16Hz的根。

| 固定局部分支 | 32kHz | 64kHz |
|---|---:|---:|
| 状态数 | 454 | 888 |
| 增长振荡频率 | 22.654141Hz | 22.646452Hz |
| 幅度指数增长率 | +27.486739/s | +27.513874/s |
| 每2ms周期的模态幅度倍率 | 1.056513 | 1.056570 |
| 单位圆外特征根 | 一对共轭根 | 一对共轭根 |
| 实数增长根 | 0 | 0 |

两步下均约25.2ms翻倍，表明此固定、未饱和局部分支存在小信号不稳定性。增长模态有明显A/B相对运动，B和C也参与；不是只作用于不可观测内部记忆的根。公共位置平移 `dqA=dqB=−dqC` 的结构单位根单列保留，未删除后宣称整机渐近稳定。全部特征对归一化残差低于2.5×10⁻¹⁵。

这补出了此前稳定判断的覆盖缺口：旧四图中“free”只指AC未接合，B仍固定、C仍有主动阻尼。22.65Hz线性增长不能直接等同于约16Hz的饱和运动，更不能预测真机振幅。实际生产仍为Dc=.65的K500/T.04，未部署这个已失败的Dc=.15候选。

<a id="c-state-contrast"></a>

随后完成[唯一C状态结构对照](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-FREE-B-ACTIVE-C-LOCAL-CONCLUSION-001.json)：保持B可动、AC接合及全部AB控制，只恢复C原生D164（解码约0.200244Nm·s/rad）、原内部速度延迟和力矩时间常数；没有新增C参考轨迹、位置环或主机速度反馈。先用原函数重建两张C-off矩阵并逐字节回归，再计算C-active的两图。

| C保持原D164的B可动分支 | 32kHz | 64kHz |
|---|---:|---:|
| 状态数 | 564 | 1106 |
| 主增长振荡频率 | 23.746045Hz | 23.737054Hz |
| 幅度指数增长率 | +25.934367/s | +25.964655/s |
| 单位圆外根／结构位置单位根 | 一对共轭根／1个 | 一对共轭根／1个 |

**C禁能不是这项局部失稳的必要条件。** C保持原阻尼时仍有明显扩张，且模态包含A/B相对运动。与旧的B固定、C同样主动D164、AC接合分支（−2.847／−3.311每秒）相比，恢复B物理运动已暴露稳定性缺口。因此单纯保持C阻尼不能修复该候选。两组分别选出的主增长根不是连续跟踪所得的同一模态证明；最大归一化残差低于1.8×10⁻¹⁴，所有实根和中性根保留。

这个局部结论仍不独立解释3.624s的首违规：该违规早于3.721s的C实际FD，旧保留C阻尼的非线性对照也曾同样失败。采样时序、慢支路、原生反馈和饱和的具体贡献还需分离；不能把局部增长直接归给某一个延迟或滤波项。下一步控制设计将同时约束B固定与B可动分支，所有原失败、原运动门和生产配置保持。

<a id="controller-modal-sensitivity"></a>

## 四分支局部敏感度：存在方向权衡，尚未推荐有限稳定参数

[固定局部敏感度分析](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-CONTROLLER-MODAL-SENSITIVITY-CONCLUSION-001.json)已完成。它只研究avg2／K500／Dc=.15的四个32kHz分支：保持500Hz时序，瞬时位置项为 `(1−h)e+h*previous_error`，基值h=.5；Maxwell基值Tm=.04s。这里h是前次误差的权重，不是积分步长。其他控制和物理参数未变。

先重建四张基值矩阵，与旧保存数组逐字节一致；复用已有两组左右特征向量，另补算缺失的两组。随后实际完成h±.001及Tm±.00004s的 **16个固定端点**，保存全部根和左右向量，核对模态匹配、残差、结构单位根及参数仿射关系，没有按某端点稳定与否提前结束。这里“完成”是分析流程完成，不是16项全部稳定。

[实际梯度汇总](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/controller-local-sensitivity-results001/GRADIENT-SUMMARY.json)如下。σ是所跟踪的非结构振荡模态增长率，不能把它当作删除单位根后的整机稳定结论。第二个参数坐标为 `log(Tm/.04)`，其导数等于 `.04*∂σ/∂Tm`，不是“每毫秒”的变化量。

| 固定分支 | 基值σ（/s） | ∂σ/∂h（/s） | ∂σ/∂log(Tm/.04)（/s） |
|---|---:|---:|---:|
| B固定、AC未接合、C主动D164 | −6.695139 | +15.781736 | +11.195826 |
| B固定、AC接合、C主动D164 | −2.846772 | −7.669297 | −0.312367 |
| B可动、AC接合、C禁能 | +27.486739 | +7.469613 | +7.659894 |
| B可动、AC接合、C主动D164 | +25.934367 | +6.912266 | +7.361818 |

因此，在这个基值的局部邻域，减小h或Tm会降低两个B可动分支所跟踪模态的增长率，却会提高B固定且AC接合分支的对应增长率。四行σ梯度的两列数值秩为2，列余弦约.917；这仅是声明坐标尺度下的局部敏感度关系，不是物理辨识、被动性或一组有限稳定增益。不能用一阶导数推算“过零参数”并替代完整根检查。

据此只选定 **保持h=.5、把Tm改为.007s** 的同四分支隔离分析。7ms远超本次±.04ms的导数邻域，因此下文实际重建候选矩阵，没有外推特征根或一阶梯度。

<a id="maxwell7ms-local"></a>

## Maxwell 7ms：J1四个局部分支通过，完整非线性首例仍失败

[J1四分支实际结果](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-MAXWELL7MS-LOCAL-CONCLUSION-001.json)已完成。K500、Km60、Dc=.15、h=.5及其余参数均不变；四张基值矩阵先逐字节回归，随后分别直接构造7ms候选矩阵并计算全部特征根。用已保存Tm±端点按 `β=Δ/(2Tm+Δ)` 的精确矩阵仿射关系交叉重建，最大相对无穷范数差约 **2.06×10⁻¹⁴**。这不是对特征根的线性外推。

| 固定分支 | 7ms主非结构模态σ（/s） | 频率（Hz） | 扩张根数／结构单位根数 |
|---|---:|---:|---:|
| B固定、AC未接合、C主动D164 | −8.350424 | 6.263303 | 0／1 |
| B固定、AC接合、C主动D164 | −2.285782 | 58.671214 | 0／0 |
| B可动、AC接合、C禁能 | −7.963535 | 22.974168 | 0／1 |
| B可动、AC接合、C主动D164 | −3.788152 | 58.775490 | 0／1 |

所有左右特征对残差、线性映射及命令时序检查通过，单位圆附近只有预期的结构平移根；没有删除未知中性根来取得通过。表中各组按增长率独立排序，不宣称新旧主模态具有连续跟踪身份。B可动/C禁能分支从原约+27.5/s扩张变为衰减，说明这个有限改变改善了先前遗漏的自由运动分支；B固定/AC接合的衰减余量则略减。

![Maxwell时间常数改变前后的四个局部频谱](assets/ac-reconnected-20261117/maxwell7ms-local-spectra001.svg)

[图源记录](assets/ac-reconnected-20261117/maxwell7ms-local-spectra001.sources.json)绑定全部模态数据；图仅显示声明的频率和增长率窗口，完整根已保存。实际弹簧支路是含avg2与raw Maxwell记忆的采样结构，不能用理想连续Maxwell的阻尼峰替代闭环检验。7ms同时把低频KmT从2.4减到0.42，尚未证明旧手持4–5Hz工况的性能。

[固定选择](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-MAXWELL7MS-NONLINEAR-SELECTION-001.json)只运行原先失败的上端刚面/J1零AC摩擦/phase0完整非线性工况，唯一控制变化为Tm=.007；原保护、C正常撤回/禁能、AB五秒ACTIVE观察及STOP均保留。独立源码的 **57项纯检查通过，旧avg2六份trace逐字节相同**，包括原rc2失败。首次构建在ROOT外层环境的生成头文件查找阶段中止，尚未调用编译器或模型；保留[准备失败记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-NATIVE-MAXWELL7MS-PREPARATION-FAILURE-001.json)，改用既有冻结R_ENV后在独立results002完成构建，控制器源码未变。

[7ms完整首例结论](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-NATIVE-MAXWELL7MS-FIRST-CONCLUSION-001.json)仍为 **3.624s已交付速度保护、rc2、STOP确认**，没有完成五秒ACTIVE释放观察。该固定候选不准入真机，也未扩展敏感性矩阵。局部根检查没有包含接触/间隙切换、量化、饱和及启停全过程，不能替代这项失败。

[相同保存窗口的比较](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-MAXWELL7MS-STRICT-TRACE-COMPARISON-001.json)进一步区分加载与瞬时释放：

| 模型真值指标 | avg2/T40ms | avg2/T7ms |
|---|---:|---:|
| 加载窗2.65–3.55s A速度RMS（rad/s） | 0.014867 | 0.022882 |
| 同窗相对位置3–80Hz RMS（mrad） | 0.086867 | 0.060904 |
| 同窗去趋势相对位置峰峰值（mrad） | 0.448229 | 0.426905 |
| 释放窗内C真值首次保存速度>0.5rad/s（s） | 3.6180 | 3.6180 |
| 3.620s C真速度（rad/s） | 0.619674 | 0.599647 |
| 3.620s慢弹簧账本力（Nm） | −0.592857 | −0.592587 |

这里的频谱来自固定0.9s、2kHz模型真值短窗，不是五秒真机验收谱。两例在3.620s仍应用C原生D164，之后才撤掉D；因此这次首越限不能归因于C已禁能。慢支路此刻仍保留约−0.59Nm的账本力，3.600–3.624s应用时序对齐的A名义耦合保持功为2.189／2.289mJ；它不含原生阻尼、codec残差或执行器滞后，不是电机实际功或被动性证明。所检查局部分支的增长模态已消除，但快速撤力时仍超速；随后保留永久FAIL的独立离线观察见下节，不能用保护后的滑行替代ACTIVE结果。生产仍为K500-only/T.04，物理计数 **118／108／125** 不变。

<a id="maxwell7ms-release-observation"></a>

## T7失败后继续观察：32／64kHz后期运动减小，速度失败保持

[独立诊断结论](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-RELEASE-MAXWELL7MS-OBSERVATION-ONLY-CONCLUSION-001.json)保留同一上端刚面/J1零AC摩擦/phase0输入与Tm=.007，只将五类有限观测越界记为永久FAIL后继续原时序；其他致命错误仍保留原停止/异常语义。**63项纯检查、关闭诊断的严格六trace逐字节回归、首违规前五份CSV及首guard事件一致**。诊断仍为 `rc2`、`original_protocol_complete=false`、`hardware_qualified=false`，不是候选通过。

32kHz诊断在3.624s首先记录C已交付速度越门；C按原计划3.720s请求FD、3.721s应用、3.722s新鲜禁能。随后AB保持完整五秒，8.722s正常STOP、8.723s应用FD，并完成至9.223s的原.5s禁能尾，末三类队列均空。[64kHz同源、同输入、同模型复核](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-RELEASE-MAXWELL7MS-OBSERVATION-64K-CONCLUSION-001.json)也完成相同时序、保留3.624s速度FAIL及rc2。`diagnostic_schedule_completed=true`只表示观察时序完整，不消除任何越限。

[完整比较002](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-MAXWELL7MS-RELEASE-COMPARISON-002.json)将旧T40与T7两档放在相同C fresh-off后的 `[3.722,8.722)s` ACTIVE窗中，未混入AB禁能滑行；[先完成的32kHz比较001](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-MAXWELL7MS-RELEASE-COMPARISON-001.json)保留。

| 模型真值的固定窗口指标 | 旧avg2/T40，32kHz | avg2/T7，32kHz | avg2/T7，64kHz |
|---|---:|---:|---:|
| 五秒相对位置3–80Hz RMS（mrad） | 243.787984 | 0.216236 | 0.215838 |
| 五秒去趋势相对位置峰峰值（mrad） | 740.261965 | 23.409480 | 23.126083 |
| 最后1s相对位置峰峰值（mrad） | 676.223890 | 0.442298 | 0.443399 |
| 最后1s A电机功，保存trace梯形积分（J） | 4.019769 | 2.1723×10⁻⁷ | 1.7148×10⁻⁷ |
| 最后1s B电机功，同上（J） | 3.397623 | 0 | 0 |

![保留失败的T40与T7释放诊断：完整五秒、晚窗和相同频谱口径](assets/ac-reconnected-20261117/maxwell7ms-release-comparison001.svg)

[图源记录](assets/ac-reconnected-20261117/maxwell7ms-release-comparison001.sources.json)绑定比较002及三份实际trace；上排T40与T7采用明确标注的不同纵轴尺度，下排另放大晚窗，不能只看曲线高度或晚窗判全程通过。

T7在32kHz全记录的A/B/C真速度峰分别为 **0.959039／0.839454／1.068996rad/s**，距各物理初值最大角位移为 **0.022032／0.019743／0.031811rad**；64kHz对应速度峰为 **0.945841／0.826435／1.068306rad/s**，最大角位移为 **0.021957／0.019077／0.031753rad**。两档观测账本都只有已交付速度门违规；位移、报告力矩、已交付native估计与发布前native估计均没有违规。这些未越限项不能抵消速度失败，也不把观测门变成连续物理硬界。五秒全窗去趋势峰峰值仍约23mrad，不能将很小的晚窗或带限RMS读成全程平顺、全部指标通过。

两档最后1s保存样本中，AC处于间隙的比例均为100%，B非零墙力、common headroom裁剪及A/B协议饱和比例均为0；这是保存样本统计，不是连续接触证书。C末窗速度分别约−0.003822／−0.003227rad/s，且FD后继续微漂，不能称为全系统静止。AB ACTIVE尾终点8.722s的C偏移分别为10.082／14.054mrad，整条记录9.223s末则为8.167／12.437mrad；晚窗RMS与峰峰值接近，不等于所有轨迹数值收敛。T7在这两次固定工况中未出现旧T40后期的大幅饱和运动；这与首段速度反冲失败并存，未证明所有初态、接触切换或参数下都稳定、被动。

频谱采用保存2kHz真值重采样至500Hz、五秒2500点、Hann Welch1000/500及逐段线性去趋势；功来自保存2kHz数据的有限窗梯形积分，不是完整物理步能量闭合。[慢shelf能量约束静态稿](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/VP-SLOW-SHELF-ENERGY-AND-RELEASE-DESIGN-001.md)及[本次观察补充](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/VP-SLOW-SHELF-ENERGY-T7-OBSERVATION-ADDENDUM-001.md)区分理想端口性质与实际采样/native回路；其中两种能量释放结构均未选定，没有控制实现或硬件动作。

<a id="maxwell7ms-j4-local"></a>

## T7惯量敏感性：J4四图完成，三个分支仍有扩张根

[J4实际结果](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-MAXWELL7MS-J4-LOCAL-CONCLUSION-002.json)只将A/C惯量共同×4，B的全部参数及控制器、延迟、墙/间隙分支均不变，采用32kHz物理步、500Hz控制。J1四张T7候选矩阵先逐字节回归，没有重算旧特征值；四张新J4矩阵及全部根均完成。J4仍是已有的惯量敏感性先验，不是新硬件辨识。

| J4固定分支 | 主非结构模态σ（/s） | 频率（Hz） | 扩张根数 |
|---|---:|---:|---:|
| B固定、AC未接合、C主动D164 | +3.601704 | 6.058358 | 2 |
| B固定、AC接合、C主动D164 | +4.668608 | 4.818346 | 2 |
| B可动、AC接合、C禁能 | +1.145708 | 27.913679 | 2 |
| B可动、AC接合、C主动D164 | −0.620742 | 28.243473 | 0 |

全部数值、线性映射及预期结构单位根检查通过，但前三个分支各有一对扩张根，故 `local_screen_passed=false`。J1后期运动减小不能推广到这个J4先验；本轮没有新的非线性运行或硬件准入，也不把根频率写成实际振幅/频率预测。

![T7在J1与J4下的局部谱比较，红色区域表示增长模态](assets/ac-reconnected-20261117/maxwell7ms-J4-local-spectra002.svg)

[图源记录](assets/ac-reconnected-20261117/maxwell7ms-J4-local-spectra002.sources.json)绑定已有全部根文件；图仅显示指定频率和增长率窗口，没有重新求根。每个条件的主模态独立排序，不表示跨惯量追踪同一根。

首版v1在[输入clock检查](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-MAXWELL7MS-J4-INPUT-CHECK-FAILURE-001.json)中止：保存JSON的轴键为字符串，内存继承对象为整数键。它发生在输出目录、新矩阵与特征根生成之前，**新M/eig数量均为0**，不是物理假设失败。v2只验证内存键集合并规范化JSON键，再比较完整clock值；[真实差分](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/maxwell7ms-j4-local-analysis-preparation/v2/V1-PARENT.diff)没有改变控制、参数、矩阵或判据。v1失败收据与v2的实际扩张结果都保留。生产与实际计数 **118／108／125** 不变。

<a id="dual-maxwell-local"></a>

## 双 Maxwell 固定候选：补充低频阻尼后仍未通过八项局部筛查

ROOT独立选择保留60/T7、再并联60/T40的一种固定结构，慢shelf及其DC500不变，高频名义刚度由72.5升为132.5。新增记忆同样使用raw误差Tustin更新，即时项仍为两拍平均；只修本轮新pending命令，不改已应用力或旧状态。新增增益设零时，八张旧矩阵完整块逐字节一致、右上列为零，独立新增记忆极点为39/41；随后[八项实际局部结果](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-DUAL-MAXWELL-LOCAL-CONCLUSION-001.json)全部完成根、左右残差和结构单位根检查。

| A/C惯量 | 固定分支 | 主非结构σ（/s） | 频率（Hz） | 扩张根数 |
|---|---|---:|---:|---:|
| J1 | B固定、AC间隙、C主动D | +7.561341 | 27.357495 | 2 |
| J1 | B固定、AC接合、C主动D | +3.767591 | 57.502466 | 2 |
| J1 | B可动、AC接合、C禁能 | +37.334178 | 26.234517 | 2 |
| J1 | B可动、AC接合、C主动D | +38.299059 | 27.280195 | 2 |
| J4 | B固定、AC间隙、C主动D | -7.286911 | 13.015267 | 0 |
| J4 | B固定、AC接合、C主动D | -1.981145 | 28.446650 | 0 |
| J4 | B可动、AC接合、C禁能 | +27.908518 | 27.372022 | 2 |
| J4 | B可动、AC接合、C主动D | +26.709748 | 27.250358 | 2 |

数值有效，但八项中六项局部筛查失败。J4固定B时原4–6Hz问题得到改善，B可运动时却出现更强的约26–27Hz增长；J1四个分支也都增长。这个固定候选关闭，没有接非线性轨迹或硬件，不把低频改善解释成总耗散保证。结果揭示此处单纯叠加慢Maxwell的代价，不证明所有双时间尺度结构均不可能。后续设计需明确最坏分支目标与高频代价，并使用新的A/C辨识数据约束物理先验。

<a id="maxwell-allocation-search"></a>

## 固定总 Maxwell 增益的有限分配搜索：23 个点均未通过

随后[独立选择的有限搜索](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-MAXWELL-ALLOCATION-SEARCH-SELECTION-001.json)保持总Maxwell增益60，将其分为 `K7=60(1−α)`、`K40=60α`，α在[0,1]内，DC500与理想连续高频72.5不变。A/C惯量1倍及4倍、B参数不变，每个点均检查上述四分支；算法按预定区间三分规则运行，没有因首个失败跳过其余分支。八个旧T7矩阵块和八个已失败双Maxwell矩阵回归通过，三个固定α见证点的直接矩阵满足仿射关系。

[实际结果](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/maxwell-allocation-search-results001/RESULTS.json)在约90.17s内完成23个点、184项搜索特征根计算及最佳点8项直接复核，共192项。23个搜索点的数值检查均通过，但没有一个点同时通过八项局部稳定筛查。最佳**已评估点**为α=1/6，即50/T7与10/T40；搜索最坏增长率仍为 **+2.602533/s**。这不是连续参数域的全局最优或无解证明。

![固定总Maxwell增益的八分支增长率](assets/ac-reconnected-20261117/maxwell-allocation001.svg)

图中的连线只连接已计算点，不是区间稳定性界。最佳点的直接重建给出以下主非结构模态；其全根匹配检查另有失败，不能将整张表标为最终数值验证通过。

| 固定分支 | J1 σ（/s）／频率（Hz） | J4 σ（/s）／频率（Hz） |
|---|---:|---:|
| B固定、AC间隙、C主动D | −15.176685／5.492836 | −0.383382／6.472783 |
| B固定、AC接合、C主动D | −2.388100／58.588777 | +2.575887／4.978487 |
| B可动、AC接合、C禁能 | −0.791338／22.514627 | +2.602533／27.694563 |
| B可动、AC接合、C主动D | −1.811601／24.260234 | +0.563566／28.004408 |

最终直接矩阵与搜索仿射矩阵的相对误差约10⁻¹⁷，左右特征向量残差、时序与结构单位根检查通过；但六个分支的全根集合匹配差超过事前10⁻⁸容差，故 **rc2、final_direct_verified=false** 保留。[已有结果诊断](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-MAXWELL-ALLOCATION-SAVED-INTERPRETATION-001.json)发现，超差匹配对均位于半径小于5.74×10⁻⁷的近零根群；八个主增长率的直接／仿射差均小于2×10⁻¹²/s。这解释了失败位置，没有放宽原容差、删根或重跑优化。该结构未推进非线性或真机；后续需同时处理慢弹簧能量和释放瞬态，而不能只增加某一频段的名义阻尼。

## 被动C流程验证与新观察到的B初值

真实父程序、监视器和独立审计的69项纯检查通过；隔离ROS域使用实际控制器二进制完成单脉冲、固定7.08s及五秒观察，末尾合成ABC禁能与子进程回收通过。隔离演练先后发现并修正准备快照过期、目标订阅RELIABILITY不兼容、独立审计将wire的`host_ns`误读为`host_time`。运行器已改用与实际发布者兼容的BEST_EFFORT订阅，序号缺口仍拒绝。审计只重放已有完整记录；其合成身份及无物理总线backend在显式私域副本中绑定，实际运行器没有私域绕过分支。见[完整私域结论](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-PASSIVE-C-PRIVATE-CONCLUSION-003.json)。

唯一一次真实流程启动在ROOT使能前检查被拒，尚未启动父程序、记录器或发送脉冲：B变为 **−328.9920290585067rad**，比原固定起点少一个compact编码格（0.381476mrad）。[独立只读复核](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-PASSIVE-C-ENTRY-READONLY-002.json)确认ABC仍禁能，A/C与原模型名义初值相同。新增这份实际初值的24例模型已全部完成，48项纯检查及一条旧被动C完整轨迹逐字节回归通过；新矩阵最大C位移例的64kHz检查也通过，C真值最大角位移约22.498mrad。真实入口只增加已观察的B相邻一格；v3共73项纯检查、原／新姿态完整文件合同及不变运行段的私域证据继承核对通过。这个使能前拒绝没有增加实际计数。

## 被动C的首次真实B单脉冲结果

[passive-C-Bpulse001](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-PASSIVE-C-ACTUAL-CONCLUSION-001.json)已完整完成，生产仍为K500/T.04、AC连接、C禁能。B额外+.3Nm、20ms后，在线及独立原始数据审计均确认后继零注入目标、MIT发送与匹配反馈，随后保持ACTIVE约 **5.037s**，固定7.08s结束并完成禁能尾。A/B各一个ENABLE，C的ENABLE／MIT／目标均为0；子进程全部回收，独立新鲜状态确认ABC禁能。

![真实B单脉冲的三轴compact位置](assets/ac-reconnected-20261117/passive-c-bpulse-actual001.svg)

A/C各只出现一个相邻编码格，位置范围均为 **0.381476mrad**。B距入场原点最大变化 **1.144427mrad**，该峰值发生在启动段，不能归于2s时的脉冲；完整ACTIVE位置范围为1.525902mrad，五秒尾只剩相邻两格。A/B报告速度峰值约0.08547rad/s、C约0.03663rad/s；这不是校准后的机械峰值保证。

五秒尾采用共同接收时间500Hz插值、Hann Welch1000/500及逐段线性去趋势，A/B/相对位置3–80Hz RMS分别约 **0.0494／0.0248／0.0549mrad**。响应接近compact量化格，这些小数值不能证明硬接触振荡修复或原低速工况验收。该次仍判为 **AC激励不足**；没有独立接触力测量，不能识别挡板材质或接触／脱离时刻。累计 **116次采集／107次完整采集／124次使能尝试**。

[已有原生角度逐帧复核](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/passive-C-Bpulse001/NATIVE-ANGLE-001.json)实际配对A80与B81各887组TX/RX；A另有全部887组typed精确对应，没有遗漏。五秒尾各625点，A80有7个不同读数、峰峰值0.231743mrad，B81只有一个读数。B81不变不能替代机械静止或刚度识别；两种寄存器通道未跨轴相减。C80没有请求或回复，明确记为缺失；C的compact反馈仍持续记录并通过禁能检查。分窗也确认B最低值最早在ACTIVE+31.635ms出现，2–2.2s脉冲附近的位置范围只有0.762951mrad。

## 同幅A脉冲的模型资格

为直接观察A/C入口，这一分支只将输入改为A+.3Nm、20ms，其余生产K500/T.04、ACTIVE+2s、固定7.08s、原门和C禁能不变；没有延长或增大输入。[新模型52项检查及旧B六份轨迹逐字节回归通过](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/passive-c-a-pulse-results001/ROOT-QUALIFIED.json)，同一组24个材料／惯量／摩擦／间隙假设全部完成，A撤回对应自己的MIT及反馈，五秒ACTIVE观察为5.058s。

[24例全记录真值最大角位移](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-PASSIVE-C-A-PULSE-MODEL-CONCLUSION-001.json)为A/B/C约 **8.484／1.281／22.364mrad**；包含STOP后尾段。原摩擦、间隙中心下，A移动约1.51–1.65mrad，C仍静止，不能承诺一次输入就能辨识联轴器。另选最大C位移例进行[64kHz复核](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-PASSIVE-C-A-PULSE-64K-CONCLUSION-001.json)，保持源码／输入／物理参数相同，原门通过、C最大位移约22.359mrad。对应A流程的75项程序及实际文件检查通过；第一次真实尝试在使能前中止，随后A002的实际结果单独记录如下。

## A侧首次尝试：启动订阅缺口，无使能

[passive-C-Apulse001](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-PASSIVE-C-A-PRESTART-FAILURE-001.json)在10s准备期限内未取得READY，父程序按原期限中止。原始记录确认没有START、ENABLE、MIT、目标或脉冲；独立审计通过的是失败记录完整性，`complete_motion_evidence=false`。记录器完整收到ABC控制回包41/41/26条，而独立监视器只收到0/41/26条；A的CAPS成功且新鲜，旧包过滤为0。因此缺口位于该监视器的A回包交付／回调之前，不能说电机没有回应，也尚不能唯一归因DDS、传输或调度。

监视器完成ABC停止及0.5s禁能尾，子进程全部回收，ROOT随后确认新鲜ABC禁能。另发现父程序的最终禁能观察器原本只在READY后启用：本次READY前失败使该字段缺失。它早于、且独立于后面的“无START所以无法评估完整运动覆盖”错误。随后[父程序v2的最小修正](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/passive-c-a-hardware-preparation/v2/PARENT-V1.diff)补齐READY前最终禁能观察和失败覆盖字段；这不处理A回包交付缺口，不将未执行运动改成PASS，也不放宽启动期限。原始失败保留。

随后[12s纯订阅诊断](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/caps-readonly-probe001/RESULT.json)没有发送执行器请求。A的RELIABLE深度256／4096订阅各收到相同12条成功CAPS；B两者各收到相同11条，首个请求在reader创建约43ms后收到，但两者均未闭合，后续正常。只能定位为订阅启动早期首轮缺口，不能证明是发现延迟或其他根因。本次没有复现A持续无回包，也没有调整QoS或启动门。当前rclpy没有每订阅匹配数接口，图中publisher可见性未冒充匹配证据。该失败阶段计数为 **117次采集／107次完整采集／124次使能尝试**；后来的A002成功也不消除这项历史未知。

<a id="passive-a002"></a>

## 被动C的真实A单脉冲：A002完成，仍未辨识AC

[passive-C-Apulse002结论](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-PASSIVE-C-A-ACTUAL-CONCLUSION-002.json)确认：生产仍为K500/T.04，A/B双边闭环运行，C全程电气禁能且AC机械连接；唯一A+.3Nm、20ms输入位于ACTIVE+2s，固定7.08s结束。后继零注入目标、A的MIT发送与匹配反馈闭合后，完整ACTIVE零注入观察为 **5.016826s**。在线流程与[独立原始记录审计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/passive-C-Apulse002/INDEPENDENT-AUDIT.json)通过，STOP、子进程回收及[新鲜ABC禁能复核](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/passive-c-apulse-inputs002/AFTER.json)闭合。原 `.5rad/s、.05rad、.8Nm` 观测门保持；撤除的是额外注入，之后仍有AB闭环与AC机械作用，不能称为自由释放。

![真实A单脉冲的三轴compact位置](assets/ac-reconnected-20261117/passive-c-apulse-actual002.png)

| 已交付反馈 | ACTIVE位置范围 | 速度峰值 | 报告力矩峰值 |
|---|---:|---:|---:|
| A | 1.144427mrad（3格） | 0.085470rad/s | 0.217338Nm |
| B | 0.381476mrad（1格） | 0.061050rad/s | 0.070818Nm |
| C | 0.381476mrad（1格） | 0.036630rad/s | 0.051282Nm |

A/B的native力矩估计峰分别约0.334554／0.100092Nm。表中是采样反馈与估计，不能作为校准后的机械峰值或力矩硬限幅。A响应已超过一个compact格，C仍只有一格变化；AC间隙相位、刚度、摩擦与新连接预载没有由此分离，也没有独立接触力证据。

[同一保存记录的原生角度复核](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/passive-C-Apulse002/NATIVE-ANGLE-001.json)得到A80的888组TX/RX与888组typed精确对应，B81有889组原始帧唯一相容配对，均无未配对或排除记录。各通道分别统计，A80的结果为：

| 窗口（相对ACTIVE） | A80峰峰值 |
|---|---:|
| 完整ACTIVE | 1.001358mrad |
| 脉冲前[1.8,2.0)s | 0.115395mrad |
| 脉冲附近[2.0,2.2)s | 0.885963mrad |
| 独立五秒观察窗 | 0.268936mrad |
| 该五秒窗的末1s | 0.192642mrad |

A80最大读数最早出现在ACTIVE+2.027158s；五秒窗含625点、8码，末1s含125点、6码。这些窗口按host接收时间划分，设备采样时刻未知。B81在上述各窗均为单码，五秒625点、峰峰值0；C80全记录没有请求或回复，明确为缺失，不能判作C静止。A80/B81/C80与各轴compact是不同角度通道，未跨通道相减，也未拟合机械刚度或力矩。上述小响应仍不足以确认AC传递参数、真实接触／脱离、材料或高K平顺性；A002不构成历史订阅缺口已修复或K20–K1000目标已完成的证据。累计 **118次采集启动／108份完成计划或有限记录／125次使能尝试**。

<a id="native-coordinate-read"></a>

## 禁能后的单次原生位置读回：B的p_m仍超MIT范围

ROOT在全轴禁能下，通过现有只读接口对B、C分别提交一次 `[80,81]` 有序、非同时采样的读取批次，再查询返回的operation ID；四项均为CONFIRMED、`fresh register readback`。保存的[只读结果](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/bc-position-readonly001/RESULT.json)为：

| 轴 | RID80 p_m（rad） | RID81 xout（rad） |
|---|---:|---:|
| B | −328.991943359375 | −329.0066833496094 |
| C | 5.216159343719482 | 5.253528594970703 |

B的p_m读回补齐了此前的单点缺口：它仍约−329rad，超出当前MIT位置给定的±12.5rad编码范围，不能用compact回绕值替代并宣布native P坐标可用。内部P比较器及跨圈规则仍未由这次读取验证；没有启用P、设零、写参数或重启。80/81是不同角度通道，其差值没有被解释为间隙、齿轮刚度或新连接预载。C80这一个禁能后读数也不补齐A002运动期间缺失的C80序列。

计数仅指脚本提交两批读、零写／使能请求，不是独立wire审计。读取短暂占用总线maintenance并改变主机维护状态；最初AFTER中的activity尚未恢复，原文件保留，随后[独立释放复核](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/bc-position-readonly001/AFTER-MAINTENANCE-RELEASED.json)确认三轴maintenance/activity均可用、phase/status均0且反馈新鲜。该只读动作不增加运动采集或使能计数。

<a id="a-only100ms-feasibility"></a>

## 独立A输入的可达性：能带动C，但当前小运动范围内仅8/12通过

为区分“输入仍在间隙内”和“已接合但C受静摩擦保持”，ROOT另选了一个**仅离线**的独立A输入：B/C禁能，A原生D解码为1，静止FF码2050抵消零速度给定的量化偏置；在计划1.0–1.1s增加82个FF码，对应约0.400488Nm的名义静止增量。计划共6.2s，脉冲后保持5.1s原生阻尼，再保留100ms neutral和FD应用后完整500ms尾。输入、先验与解释边界在[事前选择](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-AONLY100MS-FEASIBILITY-SELECTION-001.json)中冻结；这是局部零坐标条件研究，没有取得真实起点或硬件准入。

6组纯检查通过后，12个惯量／摩擦／间隙相位工况全部计算到计划终点和禁能尾，**8例通过、4例失败**。模型按全时段峰值事后判断原0.5rad/s、0.05rad、0.8Nm条件，没有模拟越限立即FD；不能用“计算完成”代替“保护条件通过”。新增的AC耦合力矩真值0.8Nm条件另行记录，12例最大仅0.449855Nm，它没有造成这次失败。见[运行结论](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-AONLY100MS-FEASIBILITY-CONCLUSION-001.json)和[逐例指标及峰值时刻](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-AONLY100MS-INTERPRETATION-001.json)。

| 条件组 | 结果 | 关键模型结果 |
|---|---|---|
| 原摩擦，J1/J4、三个间隙相位 | 6/6通过 | C真值位移1.175–13.835mrad，均大于两个compact编码格的尺度；不是实测反馈或AC辨识 |
| 零摩擦、J1、三个相位 | 0/3通过 | A速度峰0.576–0.595rad/s，C最高0.587rad/s；phase+1的C位移还达到60.683mrad |
| 零摩擦、J4、phase−1/0 | 2/2通过 | C位移约39.085/49.704mrad，后一例接近50mrad边界 |
| 零摩擦、J4、phase+1 | 失败 | C位移60.410mrad，峰值在模型5.4325s的启用静置段，不能只检查脉冲附近 |

![独立A脉冲的三例条件模型：完整角度轨迹与脉冲附近速度](assets/ac-reconnected-20261117/a-only100ms-feasibility001.svg)

图为保存的200Hz模型真值轨迹，表中峰值来自每个32kHz物理步；红线表示本次选定界限，灰带为禁能尾。[图源记录](assets/ac-reconnected-20261117/a-only100ms-feasibility001.sources.json)绑定原始输出。结果证明这个先验模型中的较强输入有辨识信息，但单纯去掉AB耦合、加大P0脉冲尚不能同时满足所有小运动条件。该固定输入没有执行真机，也未自动缩短或增幅重试；物理计数仍为118／108／125，生产控制器未变。

<a id="a-only-native-p69-feasibility"></a>

## A原生位置约束的有限往返：11/12通过，保持阶段失败仍阻止硬件准入

为约束P0输入后的滑行，ROOT[事前固定选择](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-AONLY-NATIVE-P-FEASIBILITY-SELECTION-001.json)了另一项仅离线研究：A原生P码1228（解码149.93895）、D码819（解码1），位置参考从56240到56309，共69码、26.321813mrad。9s计划为初始保持1s、五次多项式上升1s、高位保持1s、下降1s、返回位置后P保持5s，再执行100ms全neutral及FD实际应用后完整500ms尾。返回参考与P保持仍有主动位置约束，不能称为自由释放。

A的模型初位使用[禁能单次A80读数](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/a-position-readonly001/RESULT.json)8.95435905456543rad，使原生P按实际角度量级编码；B/C仍为局部零点且全程禁能，AC间隙相位及摩擦沿历史先验。只改变原12份模型的A初位，未把这一单点读数升级为真实三轴姿态、预载或固件P比较器资格。完整native力矩估计包含P位置误差、D速度误差与FF，原0.5rad/s、0.05rad、0.8Nm门以及独立AC耦合真值0.8Nm门均保留。

[7项纯检查与12例完整运行](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-AONLY-NATIVE-P-FEASIBILITY-CONCLUSION-001.json)得到 **11例通过、1例失败**。原摩擦J1/J4的六例均通过，C真值最大位移为2.046–24.218mrad；最小值来自J4、phase−1。这超过两个compact格的描述尺度，但不是C实际反馈可观测性的保证或AC辨识结果。零摩擦J4三例与J1的phase0/+1也通过；唯一失败为 **J1、零摩擦、phase−1**，rc2和完整尾段保留。

[保存轨迹解释](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-AONLY-NATIVE-P-INTERPRETATION-001.json)将该失败的首次A真值速度越过0.5rad/s限定在 **(4.665,4.670]s**，C在 **(4.915,4.920]s**；两者均在返回P保持期间。区间来自200Hz保存的逐步累计最大值。native估计在保存时刻4.865s已超过0.8Nm，但可能存在更早未保存的瞬时越界，不能将其称为精确首违规时刻。下表均按ENABLE请求为时间零点，峰值取自32kHz物理步摘要，位移均相对本轮固定初位。

| 失败例阶段及实际应用窗口 | A/C最大速度（rad/s） | A/C最大绝对位移（rad） | 解释 |
|---|---|---|---|
| 返回P保持，4.097–9.097s | 11.642722／5.186610 | 0.033141／0.032282 | 已有增长和超限；A电机力矩峰7.363178Nm，AC耦合峰6.290180Nm |
| 全neutral，9.097–9.197s | 12.294583／13.358860 | 0.443830／0.443883 | P/D撤除后位移继续增加，不能倒推此前保持段通过 |
| FD后500ms尾，9.197–9.697s | 9.486815／10.250587 | 2.671024／2.671065 | 全记录约2.671rad的最大位移出现在该滑行尾，不能称为P保持振幅 |

![固定A原生P69输入：保持阶段增长、独立禁能尾及原摩擦条件结果](assets/ac-reconnected-20261117/a-only-native-p69-feasibility001.svg)

[图源记录](assets/ac-reconnected-20261117/a-only-native-p69-feasibility001.sources.json)绑定实际结果与200Hz保存轨迹；这些曲线不是500Hz验收频谱。启动前段的量化FF偏置、被动C惯性及间隙穿越均保留，但未证明其中某一项是唯一失稳原因。模型按完整时序运行后判断峰值，越限后的轨迹不是实际保护立即STOP时的运动预测。11/12不能满足本次完整矩阵，该固定候选已关闭、没有硬件准入；没有删尾、放宽门或追加真机动作，生产和计数 **118／108／125** 不变。

随后[四项独立原生P局部分析](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-NATIVE-P-ENGAGED-LOCAL-CONCLUSION-001.json)固定A的P149.94/D1参考、C电机力矩为零和零摩擦，保留A内部速度分数延迟、力矩滞后及AC旧时刻力。这里没有双边控制器或avg2位置项，不能与上文约22–24Hz的双边分支混用。

| 原生A-P／C禁能的接合分支 | 32kHz主要振荡根 | 64kHz主要振荡根 | 全根结果 |
|---|---|---|---|
| J1 | +24.94730/s，69.39941Hz | +24.60088/s，69.40906Hz | 各有一对扩张根，无单位根 |
| J4 | −8.15113/s，11.64259Hz | −8.15651/s，11.64203Hz | 两档均无扩张根、无单位根 |

严格零摩擦且C禁能时，AC已接合且伸长非零的单面内部不存在静平衡；以上是该单面仿射动力学的平滑延拓／间隙边界外侧切线，未验证实际平衡点或覆盖间隙切换。J1的扩张说明仅减小启动扰动不能据此取得稳定资格，但它不证明phase−1独有失败的原因，也不预测非线性幅值、真机表现或32／64kHz非线性轨迹收敛。J4的局部结果同样不能代替完整工况验收。

<a id="native-p-boundary"></a>

随后[固定D1、P∈[0,500]的单位圆边界计算](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-NATIVE-P-BOUNDARY-CONCLUSION-001.json)按J1/J4×32/64kHz四组进行一次有限运行。P149.94处的四张基值矩阵逐字节回归、全部根的完整特征式G回代及行列式交叉核对均通过；但首组J1/32kHz的频率实根隔离尚未完成，就在 **890.0049s内部期限**结束，rc2。预设外部硬期限为900s，没有自动重试或切换算法。

[部分结果](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/native-p-boundary-results001/RESULTS.json)明确保留 `float_crosscheck_completed=true`，而频率隔离、临界增益分类与逐区间根数检查均未完成。没有完整临界P或稳定区间，不能据此选新P或给出硬件上限。[单位圆推导](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/VP-NATIVE-P-UNIT-CIRCLE-DESIGN-001.md)仍是可复核的数学方案，尚未取得所声明参数域的完整数值结论。

<a id="native-p410-local"></a>

## 独立P410有限检查：J1仍扩张，没有往返输入准入

ROOT另选固定A原生P码410（解码约50.06105）、D码819（解码1）、C禁能，完成[J1/J4×32/64kHz四项局部计算](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-NATIVE-P410-LOCAL-CONCLUSION-001.json)。旧P149.94四张矩阵逐字节回归通过；新P410四组全部根与数值检查均完成。这是独立的固定增益比较，不是重启单位圆全域隔离，也没有补齐前述超时留下的稳定区间。

| P410／D1／C禁能分支 | 32kHz主要振荡根 | 64kHz主要振荡根 | 扩张根／单位根 |
|---|---|---|---|
| J1 | +5.076208/s，67.534886Hz | +4.710266/s，67.549481Hz | 两档均2／0 |
| J4 | −18.397622/s，7.185709Hz | −18.397159/s，7.185533Hz | 两档均0／0 |

减小P后，J1增长率虽低于原P149.94，仍有扩张，`local_screen_passed=false`；不能因J4通过选择真实往返输入。零摩擦、C禁能单面延拓没有已验证静平衡的范围限制继续适用。此前[P410条件行程备忘](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/VP-AONLY-P410-TRAVEL-FEASIBILITY-001.md)以“四图若全通过”为前提，该前提现未满足；约30mrad准静态参考下界及另定义C行程上限的讨论仍只是条件约束，没有选R、码序列或时间，也没有修改旧P69失败、原门或完整neutral/FD尾。没有新的非线性或硬件准入。

<a id="native-p164-local"></a>

随后另行选定的[P164/D819四图](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-NATIVE-P164-LOCAL-CONCLUSION-001.json)已完成并通过局部检查，P实际解码约20.02442。J1在32／64kHz的主振荡根分别为 **−1.343044/s、66.979255Hz／−1.714900/s、66.995713Hz**；J4分别为 **−21.975613/s、28.385232Hz／−22.102147/s、28.384856Hz**。这四项数值不是完整增益边界，J1衰减余量有限；原单面延拓、零摩擦及无已验证静平衡的限制不变。

ROOT据此[另行固定一个12例非线性研究协议](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-AONLY-NATIVE-P164-120CODES-FEASIBILITY-SELECTION-001.json)：P164、D819、120位置码升程 **45.777066mrad**，同9s往返及返回后5s P保持，再100ms全neutral、FD应用后完整.5s尾；只有A使能。A固定原点位移门保持.05rad，C另定.075rad，速度.5rad/s、完整力矩.8Nm等门不变。旧Fs/g先验、净静态偏置理想抵消下，跨最远gap并推动C两个编码格的参考下界约40.18mrad，120码在纸面上有余量；A剩余行程预算却只有约4.223mrad，C的 `R+2g` 之外剩约7.814mrad，还需容纳实际超调、弹性和初始偏差。预ARM量化偏置及被动C滑行不能删除，几何余量不保证完整尾段。该固定协议的[实际32kHz结果](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-AONLY-NATIVE-P164-120CODES-FEASIBILITY-CONCLUSION-001.json)已完成8组纯检查和全部12例完整轨迹，12例均通过新协议原先选定的门。C新门不重判旧P69失败，也不构成物理批准。

## 当前范围

![B两端低力探测的角度、速度和电机报告力矩](assets/ac-reconnected-20261117/b-endpoint-candidates.svg)

图中黑色竖线为请求禁能时刻，角度以负向候选端为参考，虚线输入为码值对应的名义静止力矩。速度和力矩曲线来自已交付的电机反馈；其中的快速波动不能单凭这张图认定为实际手柄振幅，仍受估计和量化影响。[图源记录](assets/ac-reconnected-20261117/b-endpoint-candidates.sources.json)保留实际数据散列。

B物理模型不模拟真实提前停止时序或多轮历史坐标，不能用21例直接认定墙角。两轮低输入不确定结果、后两轮加载平台候选与B-local001的重复平台属于不同证据，均未识别刚面／硅胶面或材料参数。A/C旧K、间隙、阻尼仍只是新连接敏感性先验，C-lowd001及后续B/A小脉冲没有完成联轴器辨识。当前生产仍为K500-only、T.04；K20–K1000候选尚未部署，新工装接触释放验收仍未完成。最新物理计数为 **120次采集启动／110份完成计划或有限记录／127次使能尝试**；独立A原生P164反向120码往返完成并确认ABC禁能。此前被动C-A001的启动交付缺口原因仍未知。


[本次分项解读](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-AONLY-NATIVE-P164-120CODES-INTERPRETATION-001.json)给出A/C最大真位移 **46.548124／67.776301mrad**，最大真速度 **.119742／.128923rad/s**；A最大真电机力矩.341034Nm、完整native估计.355957Nm、AC最大耦合力矩.173569Nm。所有12例中C运动超过两个compact编码格；原摩擦六例最小C运动为 **10.179105mrad**。这是模型可观测性改善，真实C响应与新联轴器参数仍待验证。四个零摩擦phase0/+1案例的C位移超过旧.05rad门；新.075rad门在运行前已选定，不能以本次结果重判旧协议。

ROOT另选[两项64kHz检查](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-AONLY-NATIVE-P164-120CODES-64K-SELECTION-001.json)：J4零摩擦phase0对应最紧A行程，phase1对应最紧C行程。它们使用相同实际模型及CSV字节，只缩小物理积分步，保持真实preARM量化、全部时段秒数、原生/报告延迟、neutral和FD尾；两项实际64kHz运行均通过，另8组纯检查通过。[保存数据比较](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-AONLY-NATIVE-P164-120CODES-GRID-COMPARISON-001.json)确认模型/CSV字节相同，事件、命令、有效反馈时钟、阶段边界与计数一致。初始无效反馈的−1 tick哨兵分别按各自dt检查，不冒作有效时间相等。B/C始终禁能的模型不等于已完成B硬接触或双边全范围验证。


| 64kHz固定案例 | A最大真位移（mrad） | C最大真位移（mrad） | A行程余量（mrad） | C行程余量（mrad） |
|---|---:|---:|---:|---:|
| J4零摩擦phase0 | 46.547435 | 57.091695 | 3.452565 | 17.908305 |
| J4零摩擦phase1 | 46.514523 | 67.776052 | 3.485477 | 7.223948 |

两例峰位移的64−32差均小于.75µrad，但不能将其当作全轨迹误差：同刻保存样本中，phase0的A/C位置差最大.08736／.16266mrad，phase1为.13304／.21032mrad；C速度差最大.01733rad/s、AC力矩差最大.02925Nm。量化反馈也会相差一个编码格。完整新协议仍通过，差异小于这两例剩余行程、速度和力矩预算；这只是有限步长复核，不是全局收敛或真实模型已识别的证明。


<a id="native-p164-actual"></a>

## 独立 A 原生P164真实往返：已取得明显 C 响应

完成12项32kHz和两项64kHz有限模型后，ROOT使用相同CSV实施[A-nativeP164-120codes002](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/A-nativeP164-120codes002/result.json)。A原生P码164、D码819，参考升程120位置码、约45.777mrad；1s初始保持、1s五次平滑上升、1s高位保持、1s返回和5s返回位置保持，共9s。只有A使能，B/C禁能，A/C机械连接。返回5s仍有P控制，不称自由释放；生产双边控制器参数未改。

[独立保存数据审计002](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/a-native-p164-actual-audit-results002/AUDIT.json)确认一条A ENABLE、4504条A MIT（4502条P控制帧及两条准备neutral），B/C无ENABLE或MIT，真实位置指令码覆盖56240至56360。每条已发送P控制帧都有50ms内同源、已接受、相同码组的目标候选；相同保持值可能对应多个目标，因此没有伪称CAN逐序号确认。原始A/C反馈分别4911／4907条按接收时间和完整载荷精确匹配。

| 已交付观察或估计 | A | 被动C |
|---|---:|---:|
| 距原固定原点最大位移（mrad） | 29.755093 | 23.651484 |
| compact位置跨度（码） | 78 | 62 |
| 已交付速度绝对峰（rad/s） | .207570 | .207570 |
| 末段位置相对原点（mrad） | +10.299840 | −15.259022 |

A报告力矩峰为.383394Nm，事后按实际MIT及compact反馈计算的完整P/D/FF估计峰为.424707Nm，发生于START后约1.614s、FD之前。C禁能时的报告力矩不能视为C电机实际输出。有限原门内没有观察到违规；这些采样值不保证连续物理峰值。A/C最大接收间隔约5.162／5.801ms。

9s计划结束至原始FD TX为 **1.355ms**，至匹配的禁能反馈RX为 **1.964ms**，随后完整禁能尾 **500.194ms**；ROOT又独立确认ABC反馈新鲜、禁能、无控制占用。正常路径在源neutral后及时FD，没有刻意停留100ms。实际ARM为3.623ms，而原模型保守地设置约48ms预ARM、48ms ARM及100ms neutral；后续拟合应先重放实际时序，不能把这些输入差异吸收到机械参数中。

首次入口[actual001](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-A-NATIVE-P164-ENTRY-FAILURE-001.json)在记录器、流式生产者及ENABLE之前拒绝：运行器误继承C的超时配置合同。ROOT只修正为实际A的watchdog .2s、command_timeout .25s、feedback_timeout .1s，63项软件检查及实际模型文件合同通过后执行actual002；设备参数和原有本次撤除时限均未改变。首次入口不增加采集或使能计数。

保存数据审计v1另因漏掉合法预ARM阶段而失败：原始FC之后、首个P MIT之前仍有一次neutral输出。v2只将准备边界绑定至首个P，并核实原ENABLE/ARM 50ms期限；首次P之后仍不允许计划被neutral中断。[v1失败](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/a-native-p164-actual-audit-results001/AUDIT.json)及[v2差分](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/a-native-p164-actual-audit-preparation/v2/V1-PARENT.diff)保留，没有重复真实动作。当前C响应已明显超过量化格，具备进一步分析价值；实际间隙、摩擦、刚度及双边K500/K1000效果仍需后续验证。

<a id="native-p164-response"></a>

## 共时响应：可见反向空程与返回后的缓慢移动

[实际响应分析002](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/a-native-p164-response-analysis-results002/RESULTS.json)以各轴compact接收时间建立500Hz共同网格，每个插值点要求两侧实测夹持且间隔不超过8ms；4907个网格点均有A/C覆盖，其中9s计划为4500点。网格只是主机时间上的描述，不补充设备采样信息，也不保证连续峰值。

![独立A原生P164往返的共时A/C位置与反馈](assets/ac-reconnected-20261117/native-a-p164-actual002.svg)

高位保持时，A/C相对各自START读数的变化约为+29.755／−23.651mrad，共时和约+6.104mrad。A开始返回时，C大部分时间仍停在高位；随后共时和转为约−6.1mrad，两轴才逐步反向跟随。整个9s内该和的范围为−6.859至+6.721mrad。它显示明显的路径依赖，支持检验有效空程、摩擦和柔顺的组合；**13.580mrad范围不是已经辨识的机械间隙**，也不是轴端力或能量。

参考在4s已回到起点，但4–9s的P保持中，A/C又分别变化约6.485／7.214mrad，约6.8s附近可见一次共同位置变化。独立[A80曲线](assets/ac-reconnected-20261117/native-a80-p164-actual002.svg)也保留该移动；因此单靠compact量化不能解释这一整段变化。静摩擦、连接弹性及其他缓慢响应尚未唯一分离，未用一个静态刚度拟合全部轨迹。最后1s A80峰峰值为0.228882mrad；该短窗和125Hz通道不能排除约67Hz局部模态或替代双边接触释放验收。

A80共1126组原始TX/RX与typed事务精确绑定，其中1125条有效角度、1条在neutral期间完成但已注销的事务。注销事务单独保留，不进入有效角度、覆盖率或曲线；禁能尾A80缺失，C80全程没有请求或回复，compact则持续覆盖。初版响应分析把合法注销事务当作无法匹配而返回rc2；[原失败](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/a-native-p164-response-analysis-results001/RESULTS.json)保留，v2只补生命周期分类并维持完整来源、载荷与时序绑定。

原模型中A最大报告速度为.109890rad/s，实际A为.207570rad/s，提示需要在实际指令时序下检验预测；C模型的.128923rad/s是真值而实际.207570rad/s是报告通道，不能直接据其比例确定机械参数。下一项只用上升和高位保持段检查旧有效回差假说，返程及完整保持／禁能尾留作冻结参数后的预测；不从同一记录宣称已完成独立物理验证。

<a id="native-p164-play"></a>

## 旧全回差的单个运动学假说：正向接近，返程预测明显不足

ROOT预先固定总宽度 D0=2×10.704476=21.408953mrad，只研究一个率无关play模型：输入为实测A变化，输出预测−C变化，y←max(u−a,min(y,u+b))，其中b=D0−a。257个等距a只在1–2s上升与2–3s高位保持上评分，两段等权；0–1s只初始化状态。评分使用q=0.381476mrad死区，**q是固定评分容差，不是两通道相对START、插值及时序误差的完整物理界**。ROOT此前已看过端点和描述图，因此这是同次记录内的时间留出，不能称为独立盲测。

[实际计算](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/a-native-p164-play-hypothesis-results001/RESULTS.json)完成全部257点，网格间隔0.083629mrad，选择 **a=6.021268mrad、b=15.387685mrad**；没有声称连续参数最优。上升／高位保持的原始RMSE分别0.238173／0.082341mrad；上升仍有9.8%点超q，最大残差0.699452mrad，所以训练本身也不是全点评分通过。

![固定旧全回差的训练与返程预测](assets/ac-reconnected-20261117/native-a-p164-fixed-play001.svg)

冻结该参数后，模型状态从START连续延续，没有在返程或禁能时重置。模型预测C将一直停在高位，实际C则逐步回撤。3s至记录结束的3404个留出点全部有覆盖，**RMSE为6.223443mrad，最大残差8.474803mrad**；其中5s返回P保持的RMSE为6.416343mrad，禁能尾为8.438977mrad。未根据这些误差重选a、b、总宽度、延迟或比例。

这否定了“固定旧总宽度、所选初态与率无关近似”作为本次全程描述的充分性；它没有单独辨识真实机械间隙，也不能代替包含惯量、摩擦与柔顺的完整动力学重放。下面保持原12项物理先验，先区分旧保守调度和机械模型本身的影响。

<a id="native-p164-actual-tx-replay"></a>

## 原始总线指令重放：12项完成，输入时序差异已单独控制

[实际TX重放001](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/native-a-p164-actual-tx-replay-results001/RESULTS.json)保留原12份模型和计划文件字节，只替换虚拟电机的输入事件：真实4504条MIT、单次FC/FD及A查询帧按原始纳秒时间、行序直接进入同一生产解码与电机模型。相同32kHz时刻的多帧不合并，不额外添加旧1ms命令队列，也不在源NEUTRAL之后虚构零指令。反馈仍保留原合成1ms交付延迟；真实反馈不作为物理状态输入。

时间转换使用原始TX整数纳秒与固定原点binary64精确有理数，向上取32kHz时刻，离散误差小于31.25µs。这是输入边界假说，不是已测出的固件应用延迟。重放终点固定为实际记录结束，包含完整实际禁能尾；超过终点才应交付的合成反馈单独列出，没有为清空队列延长物理运动。

ROOT先通过旧8项及新6项纯检查；默认关闭新模式后，12例各3个原CSV共36份逐字节相同，12份完整摘要也全部相同。[补充选择](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-A-NATIVE-P164-ACTUAL-TX-REPLAY-SELECTION-ADDENDUM-001.json)修正了此前将此A单轴fixture误写成双边fixture六文件族的文字，原三份均保留检查。

12项重放全部完成固定输入与尾段，并通过原定A .05rad／C .075rad、速度.5rad/s和力矩／估计.8Nm等事后模型门。最大A合成报告速度为.134310rad/s，实际记录A为.207570rad/s，时序更正后仍存在差别。C只有模型真值及合成位置码，不能把它的真速度与实测报告速度直接当作同通道误差。这批通过不等于模型已准确复现实物，更不构成双边接触释放验收；生产配置和119／109／126计数未变。

[全部24条轨迹比较](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/a-native-p164-replay-comparison-results001/COMPARISON.json)已完成。每个通道使用自身START读数作为位移原点，A80另用首个有效读数；未优化时间偏移、角度偏移或挑选删去某一例。重放START的向上取整误差为6.540µs。200Hz保存真值只在相邻不超过5ms的点间作描述性插值，原32kHz峰值另列；A合成报告与实际compact分别保留各自交付／接收时间。不同STOP时序的尾段不作同状态解释。

| 实际TX重放先验组 | A合成报告对实测compact的9s位移RMSE | C模型真值对实测compact的9s位移RMSE |
|---|---:|---:|
| 原摩擦，6例 | 2.499–2.794mrad | 3.234–11.803mrad |
| 零AC摩擦，6例 | 11.723–11.854mrad | 15.472–21.822mrad |

这次有限输入下，原摩擦组更接近实测；它不证明旧摩擦系数正确，也不允许删除零摩擦鲁棒性测试。原摩擦六例在4–9s均预测A/C位置保持不变，实测该窗却分别变化约6.485／7.214mrad；A80同样保留该移动。旧／新时序下这项差异都在，单改调度不足以解释。下一步需要有约束的机械模型辨识和独立输入复核，不能把J、刚度、间隙、摩擦与延迟全部自由拟合。

完整图保留全部12例：[A合成报告](assets/ac-reconnected-20261117/native-a-p164-replay001-A_synthetic_report.svg)、[C真值与实测位置](assets/ac-reconnected-20261117/native-a-p164-replay001-C_truth.svg)、[A真值](assets/ac-reconnected-20261117/native-a-p164-replay001-A_truth.svg)、[A80独立通道](assets/ac-reconnected-20261117/native-a-p164-replay001-A80_vs_A_truth.svg)。

<a id="one-shot-release"></a>

## 单次慢弹簧卸载：内部力归零后仍越速，严格案例未通过

ROOT固定一个机制对照：原T7/K500/avg2/Dc015、J1零AC摩擦和原C轨迹不变，在既定3.600s撤力边界发出显式RELEASE。首次输出完全保持原值，成功按共同scale提交后才建立慢支路状态；随后仅允许该力随卸载或scale减小，零后不再充值。快支路、Maxwell、原生阻尼、时延和严格停止门保留。这不是自动检测用户撤力，也会失去释放后的慢支路静态刚度，因此不能独立满足全K范围目标。

[实际严格结果](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/native-one-shot-release-results001/RESULTS.json)之前，67项纯检查、默认关闭的旧六文件字节回归、开启后五个原CSV至cue的完整前缀及首次cue输出事件均通过。静态审查发现的新配置白名单遗漏在执行前修正，测试直接读取完整案例。唯一新模型仍在 **3.632s因C已交付速度.500611rad/s超过.5而FAIL**；旧T7为3.624s。新模型3.633s应用ABC禁能，3.634s确认，4.133s完成尾段，没有继续五秒ACTIVE观察或自动改为诊断长跑。

慢支路初始幅值为.583662Nm，名义储能0.349396mJ；状态在3.623s采样／3.624s控制提交时归零，对应A/B零慢支路帧分别于3.625／3.626s应用。归零只针对这一名义分量，原生P/D、快支路、Maxwell和电机滞后仍存在。2kHz保存真值中，A首次越.5出现在(3.6235,3.624]，早于A零慢分量应用；C在(3.6255,3.626]首次越界，晚于3.621s撤除C原生D。这些是保存样本包围区间，不是已记录的精确32kHz首次越界时刻。

名义理想正向释放功为0.349396mJ，而按旧源力保持计算的正功为0.464954mJ，离散保持缺额0.115558mJ；两者都不是实际轴端功。cue时已有AC物理储能1.032844mJ、墙储能0.007033mJ。逐物理步电机功、命令保持量与名义账本分开保存；每次advance确为一个物理积分步的检查为真。内部能量恒等式接近零不能证明物理被动，更不能证明速度合格。该方案未部署；继续检查撤除C阻尼与实际执行延迟的贡献。

[保存结果的三账比较](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/one-shot-release-comparison-results001/COMPARISON.json)进一步区分了能量来源：3.600–3.621s，A电机作功+0.269827mJ、C电机−0.848045mJ，AC储能下降0.998539mJ；随后3.621–3.624s，A电机又作功 **+0.373183mJ**、C仍为 **−0.087182mJ**，总物理储能反而上升0.283989mJ。C仍在制动而机构加速，不能把后续过程仅解释成C电机正向供能或初始AC储能耗尽。旧源保持、执行器尾响应与其余控制项尚未通过这一例单独分离。

![单次卸载的速度、控制器账本和模型物理功](assets/ac-reconnected-20261117/one-shot-release-comparison001.svg)

图中旧／新控制器只在共同STOP之前作直接比较；3.624s以后，两者已经处于不同的停止轨迹。新模型禁能后的0.5s中，A/C净位移仍为约−122.259／+137.106mrad，所有电机累计功不再增加，剩余动能通过AC间隙内滑行和接合交换；并未静止。[完整尾段图](assets/ac-reconnected-20261117/one-shot-release-full-tail001.svg)保留这段运动，不能把STOP确认当作机械停止。这里A/C为零摩擦假设；数值并非真机位移预测。

随后[固定选择有限C制动段对照](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-ONE-SHOT-C-BRAKING-RESEARCH-SELECTION-001.json)：仅在原正常撤力的100ms内保留D164，原3.720s FD请求不变；严格失败时立即发送真正全零请求及FD。它是独立研究协议，不冒称原生产sourceNEUTRAL合同。机械辨识另已[固定为两参数有限研究](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-ACTUAL002-CONSTRAINED-AC-IDENTIFICATION-SELECTION-001.json)，尚无新参数结果或部署。

<a id="one-shot-c-braking"></a>

## 单次卸载加有限C制动：32kHz通过，64kHz失败，不能准入真机

[32kHz研究案例](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/native-one-shot-c-braking-results001/RESULTS.json)通过72项纯检查、默认关闭九文件字节回归，以及3.621s首次C制动实际应用之前的轨迹／控制／能量前缀核对。正常撤力只改变C指令的D字段，原P/V/Kp/FF请求和原3.720s FD截止时刻保留。50条D164帧于3.621–3.719s应用，3.721s C禁能、3.722s确认；A/B继续完整5s，8.722s请求停止，8.723s禁能，9.223s完成尾段。没有触发原运动门，研究协议通过；原生产sourceNEUTRAL资格仍为假。

| 全记录、逐物理步真速度峰 | 32kHz | 64kHz |
|---|---:|---:|
| A（rad/s） | .499882760 | .735859786 |
| B（rad/s） | .067250972 | .050566351 |
| C（rad/s） | .468474795 | .761830967 |

32kHz的A峰距离.5门限仅 **.000117240rad/s**。保持全部输入、物理参数、控制参数、时钟和门限不变的[64kHz复核](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/native-one-shot-c-braking-64k-results001/RESULTS.json)仍通过原72项纯检查，却在 **3.624s因C已交付速度.500611rad/s触发FAIL**。原始协议记录确认：此前只应用两条正常D164帧；3.625s先应用唯一真实全零C帧，再按FIFO应用FD，同刻ABC禁能，3.626s确认，4.125s完成完整停止尾。没有FD后的MIT，也没有延长为五秒ACTIVE观察。表中64kHz峰包含停止后的机械滑行，不能全部归为主动控制阶段。

[保存轨迹比较002](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/c-braking-step-comparison-results002/COMPARISON.json)显示，两个计算在RELEASE前已分离：A首个不同输出码出现在1.018s，B在1.019s；共同STOP前C的1812个发布帧全部相同。至3.6s之前，A/B/C位置差最大约.445／.582／.503mrad，速度差最大约.0849／.0659／.0807rad/s。因此不能把差异仅归于3.621s新制动段。编码反馈、间隙／接触切换与积分误差怎样相互作用，还需进一步区分，尚未证明数值收敛。

![相同C制动方案的32与64kHz差异](assets/ac-reconnected-20261117/one-shot-C-braking-step002.svg)

64kHz的2kHz保存真值中，C首次越.5出现在(3.6175,3.618]，早于3.621s新制动应用；A在(3.621,3.6215]。慢力状态采样归零为3.621s，较32kHz早2ms，但未避免越速。这些包围区间只描述保存样本，未伪称精确全步首次越界。图中的完整尾段保留不同STOP结果，不作为同停止状态下的单因素比较。

仅32kHz具备C禁能后的完整五秒窗口：500Hz共同模型真值、Hann Welch1000/500、线性去趋势下，相对位置3–80Hz RMS为.060624mrad，原始／去趋势峰峰值为.526692／.525698mrad。B在该窗不动，C仍有21.812mrad位置范围；不能把相对平顺读成三轴静止，也不是硬件验收。64kHz缺失该主动窗口，不计算或填补其五秒指标。

结论是**当前单例32kHz通过没有得到步长复核支持**，该方案未部署，不增加真实动作计数。显式RELEASE、释放后失去慢支路DC刚度等原局限也仍在。保存分析001曾误用较早的C禁能时刻划分ABC全部禁能阶段，形成空窗口；002只修正为三轴禁能应用时刻的最大值，原失败分析回执保留，两次模型运行未重做。

[原始首分叉追踪](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/c-braking-first-divergence-results001/FIRST-DIVERGENCE.json)进一步核实，标准化后的收发／采样／应用时钟全部相同。首个反馈码差为1.018s的A位置56241／56240，速度和力矩码当时相同；同一1.018s控制更新使用1.017s共同采样，误差分别为.190738mrad和0，使Maxwell请求分别为−.00428843Nm和+.00000317Nm，共同scale均为1。随后A/B的FF出现一个码差。AC正储能接合已在约.851s发生，后续接合时刻在首码差之前已有16–94µs差异；B墙首次接触则为1.209656／1.203109s，晚于首码差。它支持“微小物理离散差跨过编码阈值后被闭环放大”的解释，但尚未唯一分离积分、内环离散和接合切换，也不证明编码器或编码程序有缺陷。

<a id="constrained-ac-identification"></a>

## 受约束AC模型辨识：训练段改善，仍不能解释返回后的缓慢移动

[固定研究已完成](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/native-a-p164-constrained-ac-id-results001/FINAL.json)：25项纯检查通过，12项默认关闭重放的36个CSV及完整摘要与旧结果一致；486个网格案例和36个全AC零摩擦鲁棒案例全部完成原输入与尾段、通过既定运动门。总计534次模型运行，没有额外重试、扩大参数域或新的真实动作。通过运动门不代表模型与实物相符。

每个J1/J4与初始phase−1/0/+1条件分别评估9×9点：半间隙g从0到旧10.704476mrad；C静摩擦、库仑摩擦和黏性摩擦一起乘sC，从0到2。A原摩擦、AC刚度165.525Nm/rad、AC阻尼及全部执行器／编码／时序先验固定。网格sC=0只去掉C摩擦，另36例才去掉A/C全部摩擦。参数选择使用[1,2)、[2,3)、[3,4)三段等权、A80与Ccompact两轴等权的位移MSE；A80与C各保留自身原点，不拟合时间或角度偏移。

| 固定条件 | 选定半间隙g（mrad） | C摩擦比例sC | 旧点→选定点的训练√MSE（mrad） | 返回P保持A80／C误差RMSE（mrad） |
|---|---:|---:|---:|---:|
| J1，phase−1 | 2.676119 | 1.5 | 8.654 → 1.123 | 4.483／2.230 |
| J1，phase0 | 5.352238 | 1.5 | 2.763 → .700 | 5.284／5.890 |
| J1，phase+1 | 4.014179 | 2.0 | 5.677 → 2.208 | 5.172／8.184 |
| J4，phase−1 | 2.676119 | 1.5 | 8.470 → 1.236 | 4.066／2.478 |
| J4，phase0 | 5.352238 | 1.5 | 2.761 → .762 | 5.865／6.414 |
| J4，phase+1 | 4.014179 | 2.0 | 5.962 → 2.220 | 5.511／8.606 |

旧点指同一条件、同一评分口径的g=10.704476mrad、sC=1；不能与此前9s合成反馈RMSE混比。六组是各自有限网格的最小点，未选择“真实J/phase”。两个phase+1最小点落在sC上界；g=0时三相位的几何偏置退化，三组评分也完全相同。结果不能解释为已唯一测得新的机械间隙或摩擦。

[六组选择已先冻结](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/native-a-p164-constrained-ac-id-results001/FROZEN-CHOICES.json)，再计算[4–9s及禁能尾的回顾检查](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/native-a-p164-constrained-ac-id-results001/RETROSPECTIVE.json)。其中五例在4–9s预测A/C完全不动，余下一例只预测约.017／.030mrad变化；实测同口径A80峰峰值为6.451mrad、Ccompact为7.214mrad。整个actual002记录之前已被查看，因此这里是回顾性开发与内部检查，不能称为独立盲验证。A80在禁能尾缺失，保持缺失，不补值。

这项研究改善了上升、高位保持和返程段的拟合，却仍未描述随后数秒的慢移动。当前不能仅替换g/sC后宣称仿真已校准，也不能据这些有限运动通过放行高K接触试验。后续需要不同方向／保持输入来检验冻结预测，并区分尚未建模的状态和时间依赖；原误差与边界最小点均保留。

![全部六个条件、486个评分点和已冻结的选择](assets/ac-reconnected-20261117/constrained-AC-ID001-six-training-surfaces.svg)

保存结果的[六组完整预测与实测](assets/ac-reconnected-20261117/constrained-AC-ID001-six-frozen-trajectories.svg)和[4–9s慢移动及残差放大图](assets/ac-reconnected-20261117/constrained-AC-ID001-returned-hold-structural-mismatch.svg)均保留全部条件和同类共用纵轴。绘图直接使用已冻结的原点、分数和回顾残差，没有重新拟合或选择。新一次禁能只读取得A RID80=8.964784622192383rad，最近参考码为56268；已选择准备反向120码、10s往返的有限模型检查，尚未执行新的真实运动。

[保持段力矩描述](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/actual002-hold-effort-results001/RESULTS.json)检查了4–9s的2500条A反馈：每条之前最近的原始MIT均为同一个`P位置56240 / V2047 / Kp164 / Kd819 / FF2050`码组。4–4.5s与8–9s的报告力矩中位数分别约−.27595／−.19780Nm，同条native位置／报告速度计算的完整P/D/FF估计分别约−.26279／−.17876Nm。位置误差减小时，两者均减小，恒定参考期间的慢移动并非新参考阶跃。分析窗口是在查看轨迹后选的描述窗；报告力矩未经轴端校准，估计也未使用固件内部延迟速度，差值不用于识别额外力、否定内部动态或证明摩擦原因。


<a id="native-reverse120-feasibility"></a>

## 独立反向120码输入：112个模型通过，准备不同工况的预测检验

[固定124次执行](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/native-a-reverse120-feasibility-results001/FINAL.json)已完成：26项纯检查通过，12个旧actualTX案例的36个CSV及完整摘要与旧结果一致；随后112个新案例全部完成输入和禁能尾、通过既定运动门。输入为A原生P164/D819，位置码56268→56148→56268，行程45.777mrad；1s初始保持、1s负向五次曲线、2s远端保持、1s返回和5s返回P保持，总10s。B/C电气禁能，C通过AC连接被动运动。

56个物理条件交叉两种明确结束假设：100ms零目标后FD，或计划结束直接FD；都保留1ms指令延迟和FD后500ms尾。条件含三组冻结g/sC、J1/J4、新初始间隙相位−1/0/+1、全AC零摩擦、旧参数，以及有限±.2Nm初始弹性预载。预载和初速零是敏感性假设，未视为实测不确定性上界。新相位不继承旧训练记录的相位标签。

| 全112例最大量 | 模型峰值 | 原门限 |
|---|---:|---:|
| A真行程 | .0466704rad | .05rad |
| C真行程 | .0690675rad | .075rad |
| A真速度 | .374981rad/s | .5rad/s |
| C真速度 | .215427rad/s | .5rad/s |
| A完整native估计 | .499591Nm | .8Nm |

36个名义案例的C在计划1–5s内均跨越至少46个模型compact格，超过预先设定的4格描述目标；这不保证实际传感覆盖或模型精度。按A行程、C行程、全部可用速度及完整native估计选择的四个边界案例，已完成[真正64kHz复核](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/native-a-reverse120-feasibility-64k-results001/FINAL.json)。派生源将物理／native／报告积分步长减半，500Hz发令、200Hz保存、各1ms队列、阶段和停止秒数保持；26项32kHz纯检查、12旧＋4新案例的完整摘要和48个CSV字节回归、6项64kHz纯检查及4个64kHz运动门均通过，总20次运行。该模型准备阶段没有增加真机动作；随后已完成下述反向120码实际检验。

[保存时序与轨迹比较](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/reverse120-step-comparison-results001/COMPARISON.json)四例全部通过命令字节／有效时钟／阶段／尾段合同，每例有2140个共同200Hz真值样本。全步峰位移差最大约3.39µrad；但J1零摩擦、正预载例的同刻A/C位置差达.628／.939mrad、速度差.0763／.0843rad/s，峰值接近不能等同整条轨迹收敛。名义最大native估计案例的同刻A/C位置差约6.88／2.56µrad。四个有限检查没有扩展为全部112例的收敛证明。

[独立预测合同](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-A-NATIVE-REVERSE120-INDEPENDENT-PREDICTION-CONTRACT-001.json)已在新真实数据之前冻结：18条名义整轨迹各自评估四个阶段，A80与C保留各自原点，禁止拟合时间／角度或按阶段更换最佳模型。每轴每阶段RMSE≤两个位置格、最大误差≤四格是本次工程筛查标准，不是传感器精度或高K验收指标；有效覆盖至少95%，A80/C最大有效采样间隔分别20/10ms。运动门、预测准确性和最终双边接触验收保持分别报告。


<a id="fixed-wire-diagnostic"></a>

## 固定原始发送流诊断：闭环放大是32／64kHz分叉的重要来源

[两次诊断](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/native-c-braking-fixed-wire-replay-results001/RESULTS.json)将原32kHz案例在3.624s之前实际发送的5437条ABC帧，按原发送／应用时刻分别输入32／64kHz模型。电机内部P/D、延迟、物理状态和反馈仍实时计算；主机控制器同时计算，但它的新输出仅作旁观记录，不替换这批固定帧。原CASE/MODEL、全部观测门不变。每档80项纯检查通过；32kHz的八个CSV前缀及全部5437个应用事件逐字节复现原记录，包含B在3.623s发送、3.624s才应用的在途帧。

[保存比较](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/fixed-wire-comparison-results001/COMPARISON.json)使用相同2kHz保存真值，不拟合或插值；共同物理窗口为0–3.624s：

| 32／64差异 | 原闭环各算各自输出 | 两档固定同一原始发送流 |
|---|---:|---:|
| A最大同刻位置差 | 1.788594mrad | .008465mrad |
| B最大同刻位置差 | .581606mrad | .002328mrad |
| C最大同刻位置差 | 1.531446mrad | .008791mrad |
| A最大同刻速度差 | .214452rad/s | .003120rad/s |
| C最大同刻速度差 | .307852rad/s | .002622rad/s |

![固定发送流前后的步长差异](assets/ac-reconnected-20261117/fixed-wire-diagnostic001.svg)

固定流下，64kHz主机旁观输出仍有A370／B300帧与实际固定帧不同，首差仍为1.018／1.019s；这些输出未施加到电机，轨迹差显著缩小。3.624s保存真速度，原64kHz的A/C为−.503803／+.708768rad/s，固定流64kHz为−.497085／+.402569rad/s。这支持微小离散／编码差经主机闭环输出被放大的机制；内环离散、摩擦及接合切换仍在运行，不能将剩余差异唯一命名为机械积分误差，也不证明实物模型准确。

两档都按诊断计划在3.624s停止，3.625s应用真实C零帧及ABC FD，3.626s获得禁能确认，4.125s完成尾段。两档在停止之前都没有触发原观测门，随后均在 **3.634s因已交付速度越限FAIL**；全记录C真速度峰约.598471／.596650rad/s，行程约.225300／.226314rad，来自停止后的滑行。原完整释放协议被有意截断，`completed=false`／`protocol_complete=false`／rc2保持，不能将“诊断记录有效”称为控制通过，也没有五秒ACTIVE窗口或硬件资格。

初版保存检查器以send<STOP筛选，在“同一tick先发正常帧、后由机械门STOP”的路径可能漏审已发帧。独立[v2检查](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/fixed-wire-checker-results002/64000.json)改用实际发送旁路记录、已消费计数和原始应用事件三方闭合，并保留原32kHz字节门；现有两份记录重新检查均通过，物理运行未重做。两例实际均在固定截止停止，没有触发该早停角，但仍用修正后的检查结果支撑完整发送流结论。


<a id="native-reverse120-actual"></a>

## 反向120码真实检验：10s输入与禁能尾完整，原始帧审计通过

[实际记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/A-nativeP164-reverse120-001/result.json)执行预先冻结的10s方案：A原生P164/D819、位置码56268→56148→56268，1s初始保持、1s负向五次曲线、2s远端保持、1s返回和5s返回P保持。AC机械连接，只有A使能，B/C电气禁能；没有修改电机寄存器、生产控制器或坐标。该次增加一次采集、一次完成的有限记录及一次使能尝试，累计120／110／127。

[独立原始帧审计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/a-native-reverse120-actual-audit-results001/AUDIT.json)确认A有1条FC、5000条P控制MIT、2条准备零目标和1条FD；B/C没有MIT或使能帧。来源、目标、实际发送及反馈逐层闭合；准备零帧没有混作计划P段，也没有在source NEUTRAL之后补发正常P帧。

| 实测描述量 | A | C（被动） |
|---|---:|---:|
| 距固定原点最大变化 | 35.096mrad | 33.951mrad |
| 最大报告速度 | .256410rad/s | .158730rad/s |
| compact位置码跨度 | 92格 | 90格 |

A报告力矩峰为.378510Nm，用同条报告位置／速度与最近原始P/D/FF计算的完整native估计峰为.377370Nm。报告力矩未经轴端校准，估计未使用未知的固件内部速度，均不解释为实际接触力。

计划结束后约1.041ms发出FD，约1.548ms得到匹配的禁能反馈；此后记录完整.500136s禁能尾。在线检查及独立审计均通过，[最终复核](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/a-native-reverse120-inputs001/AFTER.json)确认ABC反馈新鲜、phase/status均0、无控制租约。最终绝对位置为A 8.953282667、B −328.992029059、C 5.223066093rad。

独立模型评分使用真实采集前已冻结的18个完整条件与四阶段标准。首版[评分失败记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/reverse120-independent-prediction-results001/PREDICTION.json)保留：最后一条RID80在NEUTRAL前发送、FD后返回，已明确标为invalid/retired；评分器额外要求退休回复必须早于FD而中止。这条事务的请求到回复仍在原20ms预算内，也没有重新使能。修复仅限退休生命周期边界，invalid仍不进入角度、覆盖率或误差；模型与评分阈值不变。在线与原始帧通过尚不代表模型预测或双边接触验收通过。


<a id="native-reverse120-prediction"></a>

## 独立预测检验完成：数据合格，冻结的18个条件全部失败

[v2评分](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/reverse120-independent-prediction-results002/PREDICTION.json)完成全部18个完整条件，**0/18通过**，返回rc2。5项合成生命周期检查通过；v2只将已注销回复的闭合边界改为同一录制结束之前，原20ms请求至RX预算、原始载荷／来源／epoch匹配及invalid排除均保留。1251组A80原始TX/RX与typed事务完整匹配，其中1250条有效、1条退休；两轴四阶段的有效覆盖和最大间隔均合格。因此本轮失败来自模型误差，不能归咎于漏采样或此次解析错误。

固定标准为每轴每阶段RMSE≤.762951mrad且最大误差≤1.525902mrad，任一条件须八组同时通过。下表只是18个模型的描述范围，不能按阶段拼接最优模型：

| 阶段 | A80 RMSE范围（mrad） | Ccompact RMSE范围（mrad） |
|---|---:|---:|
| 1–2s负向输入 | 1.784–3.410 | 1.730–7.937 |
| 2–4s远端P保持 | 4.813–8.059 | 4.679–16.464 |
| 4–5s返回 | 3.891–6.165 | 4.077–14.938 |
| 5–10s返回P保持 | 4.372–6.297 | .582–7.260 |

![18个预先冻结条件与独立实际记录](assets/ac-reconnected-20261117/reverse120-independent-predictions001.svg)

远端保持阶段，A/C实测运动幅度均大于全部名义预测；即使将18条曲线包络各放宽四个位置格，两轴该阶段仍有0%实际点落入包络。返回保持期间，实测A80/Ccompact全窗变化分别为3.408／3.433mrad，主要集中在5.0–约5.3s的残余收敛，之后接近固定平台；**不能称为整个5s持续爬移**。这与上一条正向记录在保持期的慢移动应分别解释。

![全部条件的分阶段误差](assets/ac-reconnected-20261117/reverse120-prediction-errors001.svg)

上一条记录中调小间隙、增大C摩擦得到的训练改善，没有转化为本次反向输入的合格预测。新记录的起点和机械历史也不同；当前18条件不含已测得的预载，无法据此唯一断定方向摩擦、残余弹性预载或内环偏差。冻结预测失败保留，后续使用已有其他先验作事后描述也不能改写本次结论。它限制了模型可用于定量预测的范围，并不证明K500/K1000在所有控制结构下不可能实现。


### 已有38个其他条件的事后描述：摩擦和预载有影响，尚无整条解释

[有限事后比较](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/reverse120-posthoc-saved-description-results001/POSTHOC.json)只使用已保存的38个其他物理条件，每个选直接FD结尾，不将另一结尾重复计数。原18份评分中逐项相同的实际时间／位移直接复用，锚点和四阶段不改；没有新增模型、拟合、排序或PASS判定。

| 已有条件族 | 条件数 | 各完整条件的最大分阶段RMSE范围（mrad） |
|---|---:|---:|
| A/C摩擦同时为零 | 18 | 18.753–28.871 |
| 旧间隙先验，原／零摩擦 | 12 | 10.002–35.693 |
| 旧间隙与固定±.2Nm初始弹性预载 | 8 | 6.947–33.851 |

零摩擦时，A远端平均有符号误差约−10mrad、C约+5–19mrad：两轴都从原名义模型欠行程变为过行程，后续返回仍明显失配。预载正负兄弟也会显著改变C响应，但预载族与名义族同时有间隙／摩擦差别，不能将跨族改善唯一归于预载。误差符号取各轴model−actual，A/C运动方向相反，跨轴平均可能抵消，因此不能将其当作实际力矩偏置。

[模型结构静审](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/VP-NATIVE-P-HOLD-STRUCTURE-AND-DISCRIMINATION-001.md)确认当前Coulomb静摩擦与无记忆间隙弹簧存在完全停住的吸收区；MIT路径没有模拟积分。模型可以有有限残余滑移，不能在驱动不变且完全锁住后自主蠕变。两条真实记录仍不足以唯一选择方向摩擦、预滑／黏弹、角度负载或内环偏差；本轮不再扩展间隙／摩擦网格。


<a id="bounded-repayment-tdpc"></a>
## 39. 有界能量偿还阻尼首轮：加载阶段提前失败

**新增有界能量偿还阻尼未通过仿真。** 固定新案例在32／64kHz分别于1.740／1.756s加载阶段超速停止，早于原T7对照；两档各92项纯检查及关闭功能的九文件回归通过，但不代表控制效果通过。完整禁能尾段保留，尚无五秒释放窗口，没有新真机动作。后续去量化单变量诊断也在1.748s加载阶段失败，单独去除PC速度量化不足以修复；100项检查及原九文件回归通过。生产仍K500/T.04、三轴禁能。见[完整控制律、曲线及失败分析](bounded-repayment-tdpc-20261118.md)。



<a id="b-upper-slow102"></a>

## 40. B侧慢速加载与卸载：两个位置通道可观测

[完整报告](b-stop-load-release-20261118.md)：一次10秒B-only慢速加载／卸载完成，独立原始数据审计通过。紧凑位置与B81加载中位数分别增加2.670／3.082mrad，卸载后均向基线返回。保留完整2秒禁能尾，A/C始终禁能；没有材料或真实接触刚度识别，也未完成高K双边验收。真实计数更新为121／111／128。


<a id="ac-quasistatic-cp82d32"></a>

## 41. A/C慢速回线：有限测试完成，模型负载分配仍有失配

[完整报告与曲线](ac-quasistatic-path-study-20261118.md)：P82/D32候选八个模型完整通过，随后一次26秒A/C加载、反向与卸载在线及独立原始审计通过，启动摘要的字典快照缺陷已披露并以原始事件闭合。A/C报告速度峰约.134310/.231990 rad/s，完整两秒禁能尾通过，三轴禁能。原生位置显示正向A/C位移约−7.252/+9.142 mrad，最终主动保持约+.729/−10.067 mrad；不能用单个端点选择间隙模型。真实计数122／112／130，生产配置未改，全K目标未完成。


<a id="t7-c26-screen"></a>

## 42. T7双边与C-P82/D32缓慢载荷的16例筛查

2026-11-18：固定16模型及独立原始审计已完成，12例包含完整26秒输入、真零MIT100 ms及C-off后的5秒A/B ACTIVE，4个J4零摩擦例保留C行程门失败。窗口评分显示K1000／J4／原摩擦／硬挡板仍有约3 Hz振动，释放后相对RMS .638201 mrad超过.5门；K500六个完整例在所选两窗满足原六数值门。没有新增真实运动或部署，计数仍122／112／130。完整条件、全部失败、曲线、工具修复及资格边界见[T7报告](t7-k500-k1000-contact-screen-20261118.md)。
