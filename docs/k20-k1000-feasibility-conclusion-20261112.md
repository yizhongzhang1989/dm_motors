# K20–K1000 双边控制可行性结论

日期：2026-11-14。**已有低速真机振动仍未解决，没有满足K20–K1000全范围平顺要求的可交付配置。** 一次有限检验的未解析不构成普遍不可能证明。

**FS1八次模型尝试已完成，四个FS1均提前拒绝，未取得模型资格。** K500旧／AF在0.042／0.040 s、K1000旧／AF均在0.024 s因投影FF无严格生产编码夹区间停止；前缀没有完整来源、风险或性能窗口。四个新H0的来源／11项风险／完整0.20反向释放通过，旧K500／K1000最差4 Hz带0.316489／0.308094 mrad仍超原0.300门，AF两例六项通过。见[§145](k20-k1000-control-20261110.md#145-fs1八次模型尝试完成四个候选均提前拒绝2026-11-14)。

**有限终止点诊断现已完成，固定FS1实现关闭。** [保存结论](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/full-storage-feasibility-preparation/model-preparation/ROOT-TERMINAL-CONCLUSION-001.json)记录一次rc0、四条失败前缀独立重放通过；A投影均越界，约10⁻¹³的表示界与排除0的两轴位移系数区间说明不是近零表示或浮点舍入拒绝。32760次单轴编码检查确认：三个终点在相同预测时域内不可偿，去掉完整native force门仍不可偿；仅K500／AF有可偿反事实编码，但接近原力矩门且从未发送或测试，不证明后续稳定。这些能量数值属于模型名义账本，不能当作实测物理J；模型诊断不确定真机振动根因。

原性能处理rc1／未完成、FS1整体unqualified与四组比较不可用保持，没有图或减振结论。本版不重试，没有选择新控制器、模型或硬件；当前具体缺口是独立输出侧测量、内环与固件语义依据及后续完整范围验收，K20–K1000目标仍未完成。

**FS1完整储能方案已完成一次有限纯检查：784017项检查、0失败。** 3007条正常历史中，22270次正常提案全部可用、1871次真实改变FF线码；191次carry与13365次数值表示不确定均不算能量通过。2970条适用静态短窗通过只沿用Q／Q2数值尺度，不覆盖原长保持或物理静态资格，见[§144](k20-k1000-control-20261110.md#144-完整储能有限纯检查通过八模型仅作源码准备2026-11-14)。

**仅FF码路线的六模型已完成，M0与PDM1均按预选双内环门关闭。** 六例完整来源、严格残差／实际应用身份、11项风险及原完整0.20反向释放全部通过；旧内环H0／M0／PDM1的最差4 Hz带为0.309382／0.317422／0.308122 mrad，均超过原0.300门，且两候选各有指标恶化。AF下两候选的六项绝对门及不恶化比较全部通过，但不能抵消旧内环失败，见[§143](k20-k1000-control-20261110.md#143-仅ff码六模型完成两个固定候选按双内环判据关闭2026-11-14)。没有选择新节点、私域或硬件。

有限纯检查实际14,408,878项／0失败，H0／M0旧静态保持通过；PDM1仍有50／63条历史未过原Q/2纹波门。半格反例的提交误差和为0，按1／3 ms与3／1 ms保持却分别均值+／−0.001221 Nm。这些名义软件量和较小FF均值不构成真实力矩、被动性或减振证明；旧内环66 Hz与AF 8—20.5 Hz仍不匹配实测27／34 Hz。

此前A侧位置／FF联合编码真机的六项平顺性及0.20释放到速失败保持，固定设置关闭（[§138](k20-k1000-control-20261110.md#138-a侧联合编码真机来源通过平顺性与本次释放条件未通过2026-11-13)）。VF20双轴四模型虽通过风险／0.20释放，旧内环最差4 Hz带仍失败、滤波加延迟内环六项通过，收益依赖假设；本次抵消检验的四模型风险通过同样不是固件相消或真机减振证明（[§141](k20-k1000-control-20261110.md#141-速度码ff四模型风险通过性能收益仍依赖内环假设2026-11-13)）。

累计78次完整真机采集／91次使能；三轴禁能、STOP闭合，原core／S19与C反馈原配置（Cfalse）保持，旧恢复义务闭合。

前一版模型结果保持：**第一版慢支路B模型原型已正式否决，没有进入真机；当时累计74完整／87ENABLE，S19／Cfalse恢复闭合、三轴禁能。** 两个固定模型均完整执行，但都违反原全轴速度、B巡航方向和报告速度三门，六项平顺性全部失败；lag1158的原释放数值判据也失败。最低代理余额为−0.016191／−0.128023，最大完整编码FF跳变约0.357／1.211，原风险结果与账本欠债分别保留。保存的H基线用同一编码反馈评分后，主相对峰为65.5 Hz且两项平顺性失败；新B的34–34.5 Hz不是模型复现实机机制的证据。见[正式否决](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/candidate-no-injection-preparation/slow-branch-model-preparation/ROOT-CONCLUSION-001.json)与[第116节](k20-k1000-control-20261110.md#116-命令功诊断完成第一版慢支路模型被否决2026-11-13)。

此前无激励正向真机结果保持：**无激励正向候选已完成21.6秒／STOP，当时累计74完整／87ENABLE；完整来源和长短窗工作点通过，六项平顺性全部未通过，原完整释放为false。** A轴释放前OLS为−0.3153997944 rad/s，幅值超过原0.315上限；本次方向配置正确，不是负向评分遗漏，原门不放宽。三轴均无持续增长，A/B/C在0.60／0.55／0.55秒确认停稳，B/C到速通过；这些单项不能抵消A到速失败。相对3–80 Hz RMS为1.043022 mrad、25–38 Hz为0.664329 mrad、最差4 Hz带0.640497 mrad（起点9.5 Hz），相对谱峰11.5 Hz。S19／Cfalse已恢复、三轴新鲜禁能；总体性能和K范围仍未通过。见[正向最终资格](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/candidate-no-injection-preparation/positive-execution-preparation/ROOT-QUALIFICATION-001.json)及[第115节](k20-k1000-control-20261110.md#115-无激励正向来源通过双向平顺性均未通过2026-11-13)。

前次负向两模型及软件五组pure／私域54、62项通过，模型C端点约−20～−22 mrad未全入盒，但该次实际三轴入原common；名义起点、历史间隙及负载假设不等于实际端点保证。真实入盒及完整释放通过仍不抵消六项平顺性失败。

同一ffeb／Dh0.25零注入双向真机来源通过、六项平顺性均失败的事实保持；正向入口common通过，终点仍只描述，不新增性能门。[有限命令功诊断](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/candidate-no-injection-preparation/command-work-diagnostic-preparation/ROOT-INTERPRETATION-001.json)已完成，两方向四个固定时延下完整弹簧和host阻尼项的长窗净代理功均为正，但总FF受方向、量化和假设时延影响；未计native Kd、C轴或实际作用时刻，不构成物理净功／被动性证明。连续慢支路 C2 的两次预选模型现已执行并在无联合候选时结束；构建／六组pure通过，但未获得完整窗口资格。nominal此前成功选择的α始终为1，lag1158仅5行受限；已有正余额及发送连续性不能保证后续持续可行。旧H／第一B评分直接引用保存对象，未重读或重算旧轨迹。随后撤力预留C3的构建／六组pure通过，两模型各执行一次、均因预留不足提前终止；路径和调用数核对一致，原node未改、无硬件准入。此前受限α仅9／10行，不提供减振或保持K1000性能结论；冻结当前输入时可付出的撤力路径没有保证后续观测变化后的持续可行性。[固定末端诊断](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/candidate-no-injection-preparation/exit-reserve-model-preparation/terminal-transition-diagnostic-preparation/diagnostic001.json)现已完成，只使用每例三个control和一个前置anchor；两已知成功步完整编码验证通过，最终未发送映射才被重建。旧退出路径的下一α=2/3不是承诺命令或预支付资金，新映射的α下界已>.82；复用旧完整wire又会保留旧vref和基线，属于未经执行的另一控制行为。ROOT随后按[固定主动软化A选择](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/candidate-no-injection-preparation/ROOT-ACTIVE-SOFTENING-MODEL-SELECTION-001.json)（SHA `04fb28e6…63435d`）完成两次新模型尝试。映射为e+α(y−e)，α0是直接K1000、α1是原H整形；g为相对direct基底的完整编码软化修正，退出软化回directK1000，不等于撤去总弹簧或低力状态。构建／三组新pure通过，原C3六组未重跑；两模型均在0.55秒提前结束、全程已选α=1，未得到完整性能分数。[唯一保存评价](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/candidate-no-injection-preparation/active-softening-model-preparation/evaluation001.json)正常完成，旧H／第一B／C2／C3对象原样复用，未重读或重算旧轨迹。ROOT正式关闭本次A与既有B预算变体，不事后调预算或替换原门，也不否定所有能量方法。[S12固定实验](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/candidate-single12-phase-id-preparation/ROOT-CONCLUSION-001.json)现已结束：新5组pure及构建通过，四模型完整21.6秒、来源／编码通过，但原32 kHz全轴真速度≤0.8门全部失败；未进入node／private或硬件阶段，不调振幅重试。模型未计算FRF或振动评分，原三频物理未解析结果保持。[Wave固定版](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/wave-spring-model-preparation/ROOT-CONCLUSION-001.json)也已按事前pure门关闭：编译通过，13／14个21.6秒编码保持通过；K1000负八码变化后的静态误差超过原一Q门，后半峰峰值／漂移／共同偏置仍通过，无异常。该有界偏置不等于无界漂移或物理K失败；四plant模型未构建或运行，没有风险或性能结果。随后按[独立直接位置IIR选择](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/ROOT-WAVE-REFERENCE-MODEL-SELECTION-001.json)（SHA `602e8a65…778874`）完成[唯一pure执行](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/wave-reference-model-preparation/ROOT-PURE-RESULT-001.json)（SHA `e08db7599cdddf6be92aea45be09f7c3d32c763a9161fb04490b91aca51274a4`）：rc0、5组与14个21.6秒保持全部通过，473194步独立理想映射对照完成，输入未变。原参数与Q／Q2门保持；β仅audit、不反馈内部状态，一致初态的理想等价不扩展成旧编码反馈实现等价或物理被动性。随后构建／41项主依赖通过，但四个plant模型均在0.570—0.578 s按原命令约束提前终止；[保存前段诊断](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/wave-reference-model-preparation/partial-diagnostic001.json)（SHA `34ce9d07…4f8f43`）复现全部已提交命令和首次拒绝，成功编码残差小于一Q仍不能阻止明显动态增长。[ROOT正式结论](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/wave-reference-model-preparation/ROOT-CONCLUSION-001.json)（SHA `313cffb2…c78393`）拒绝固定WR进入硬件，不重跑同版或放宽门。完整11门、平顺性、同步与释放均未评分；不能由这些模型认定真机11.5／34 Hz的唯一机制。其后按[固定保存分析选择](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/control-design/highres-slow-state/ROOT-SAVED-ANALYSIS-SELECTION-001.json)（SHA `a6002604…477022`）完成两旧D065方向各11—13 s及两半窗分析；[结果](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/control-design/highres-slow-state/saved-tail-analysis001.json)（SHA `9731d371…bc385b`）为rc0／声明计算完成、原输入未变，各例500个A−B事件及1008项wire核对，无观察到的来源问题。host_time事件等权、原origin不消偏的A−B correction均值为+0.140424／+0.311238 mrad，半窗变化+0.007752／+0.018111 mrad；单更新仍约0.88 mrad，plus消费年龄可达20 ms量级。它们不是独立物理真值或新性能资格，不能直接作为力修正，也不修复WR。[ROOT解释](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/control-design/highres-slow-state/ROOT-INTERPRETATION-001.json)（SHA `0b00b5fe…340320`）保留这些测量边界。随后按[固定pure选择](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/ROOT-HIGHRES-SLOW-PURE-SELECTION-001.json)（SHA `30e27e3e…5aa17a`）完成[唯一pure执行](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/highres-slow-preparation/ROOT-PURE-RESULT-001.json)（SHA `9ae2d005…ecc7d4d`）：编译／执行均rc0、六组全部通过，184次同坐标fullwire parity与6002次正负偏置双轴完整wire检查完成；13项连续坐标平移仅为算术界，不声称wire平移普遍一致。之后[正式模型选择](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/ROOT-HIGHRES-SLOW-MODEL-SELECTION-001.json)（SHA `e55394db…91ce7d8`）固定一个38 µrad格点／硬件绝对坐标float32／独立8 ms缓存profile和原nominal／lag1158两个21.6 s正向模型。原compact、physics、nativeD与数值门保持，分开sample／query／TX／RX／consumer时钟；它们是未识别firmware的测量假设。两例随后各执行一次，完整21.6 s、模型来源及原11项风险门全部通过；[唯一模型汇总](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/highres-slow-preparation/model-preparation/model-run001/RESULTS.json)（SHA `52c54eb8…050ac91`）保存changed_inputs=[]。ROOT已完成[固定性能评价](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/highres-slow-preparation/evaluation001.json)（SHA `20457aad…862bef`），复用原编码反馈与窗口，旧H评分对象原样引用、没有重读旧轨迹。两场景均保留A轴3–80 Hz与相对最差4 Hz带失败，相对振动RMS略增，固定原点12 s同步RMS近乎不变；名义场景原完整释放由通过变为失败，额外延迟场景仍通过。[正式结论](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/highres-slow-preparation/ROOT-CONCLUSION-001.json)（SHA `2e354cb2…4500e`）关闭固定方案并拒绝硬件，不自动调整增益、测量profile或数值门。ROOT随后完成一次固定A/C滤波／延迟结构对照：只代入旧独立辨识的四字段、复用原H且不加高分辨率慢通道。两例各一次完整21.6 s，来源、11项风险门、六项平顺性及原完整释放全部通过；[保存评价](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/ac-filter-delay-structure-preparation/evaluation001.json)（SHA `fe31a9f4…9a9439`）确认原捕获origin一致，旧H对象直接引用。相对RMS由0.478／0.481变为0.076／0.105 mrad，谱峰由65.5变为33／32.5 Hz；B释放尾段p95仍高于旧H，结果不全向同一方向变化。[ROOT结论](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/ac-filter-delay-structure-preparation/ROOT-CONCLUSION-001.json)（SHA `b7cc2218…7c941b`）将其限定为模型结构敏感性，不作控制改善、真机验证或唯一根因结论。新预测幅值仍远低于真实0.863／1.043 mrad，旧模型、真实失败与HR关闭均保持。随后ROOT完成既有H双向命令流式导出，两例通过且普通A/B MIT的Kp码全0；[导出汇总](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/ac-filter-delay-structure-preparation/forced-replay-preparation/export001/RESULTS.json)（SHA `bfd9d959…828bb7`）不提供风险或性能资格。t0保持目标未知仍保留；保存启动解释只在初始禁能及固定1 ms作用时延假设下确认真实中性MIT先于FC覆盖该未知。固定四回放随后全部完整执行、无fault；[唯一评价](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/ac-filter-delay-structure-preparation/forced-replay-preparation/replay-evaluation001/RESULT.json)（SHA `28407940…a22283`）完成且输入未变，没有重评旧硬件验收。实测A/C 34.5 Hz，旧模型65.5／65 Hz、滤波加延迟模型6.5／11.5 Hz；后者A/C与A−B频带残差较小，但A−B全窗残差RMS更大，旧A/B偏置相消也不能作为旧模型更真实的依据。两结构B释放预测偏差相同，为+27.765／−141.104 mrad，属于模型误差而非真机跟踪误差。[正式结论](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/ac-filter-delay-structure-preparation/forced-replay-preparation/ROOT-REPLAY-CONCLUSION-001.json)（SHA `3bd6eaa9…ba8deb`）保留模型不充分；每轴1—2个状态不一致距假设FC／FD时刻0.733 ms以内，不证明实际时延。此处为四回放结束时的阶段结论；随后两次C禁能A单端口模型与首次实测见[§129](k20-k1000-control-20261110.md#129-c禁能a单端口两模型通过有限风险硬件仅进入源码准备2026-11-13)和[§130](k20-k1000-control-20261110.md#130-a单端口实测完整结束实际工作点未匹配模型2026-11-13)。实测来源／停机完成但实际工作点不同；后续实际命令审计与两次固定回放准备见[§131](k20-k1000-control-20261110.md#131-a单端口实际命令审计通过固定回放尚在准备2026-11-13)，K20–K1000目标仍未完成。

**r0取得完整来源与原完整释放结果，没有取得平顺性或成对相位资格。** [原性能结果](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/candidate-phase-id-preparation/execution-preparation/bounded-audit-preparation/PHASEID-r0-plus-001-analysis001/ORIGINAL-PERFORMANCE.json)保留全部主动注入能量及原门：相对3–80 Hz RMS为1.137749 mrad，25–38 Hz为0.737666 mrad，最差4 Hz带0.667232 mrad（频带起点10.5 Hz），相对峰峰值7.949192 mrad；六项均false。完整释放通过不能抵消这些失败，也不能从含激励数据推断相对无注入旧N0的减振收益。实际资格与恢复见[ROOT汇总](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/candidate-phase-id-preparation/execution-preparation/ROOT-r0-QUALIFICATION-001.json)及[第110节](k20-k1000-control-20261110.md#110-候选r0首次真机来源与完整释放通过平顺性六项未通过2026-11-13)；原N0的B停稳及五项平顺性失败不改写。

事前bias六模型全部通过原风险门及三轴预测盒，仍未保证物理入盒。固定窗描述中C初始／保持末／释放末位置中位数为4.018630／4.015959／4.018248 rad，回弹约2.289 mrad；保持末报告转矩−0.236874 Nm，A/B反力报告随动。旧低速模型没有充分覆盖耦合静态负载与卸载过程，不能唯一归因C摩擦；设备转矩遥测也不是独立轴端载荷真值。后续固定Kp50直接目标原common的18模型及实际定位均已完成；这些假设场景和一次定位通过不构成唯一模型辨识，common与原门不变。micro模型仅约0.492 mrad余量、旧审计OOM及其精确有界内存修复均保留为历史证据。

**三轴禁能下的C链路30秒主窗＋固定2秒尾窗已完整执行、分析并恢复原S7/Cfalse。** 当次0 ENABLE／0 START，当时累计66完整／78ENABLE。14996份主集合的15个时序区间均完整对应、全文件问题0；host RX到被动observer消费p95为0.509266352 ms、最大5.279211971 ms。该分母仅覆盖已进入driver记录的反馈；完整性不等于入口前无丢包、ACTIVE截止时间通过、旧S7根因确认或振动消除。新diagnostic来源与历史S7全源码等价仍未证明。见[唯一分析](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/c-pipeline-timing-preparation/analysis-preparation/executor-preparation/analysis001/RESULT.json)及[第104节与分段图](k20-k1000-control-20261110.md#104-禁能c链路观察完整闭合不能外推active或旧s7根因2026-11-12)。

**C反馈年龄首因的局部时序已闭合，延迟责任仍未确定。** 原guard使用count331313，测量年龄11.05187 ms；下一份count331314在guard前已被独立wire及feedback记录器观察，控制器在guard之后才消费。约6.690 ms的host RX间隔和4.955 ms的RX到控制器消费时间分别保留，不能唯一归因为设备、队列、DDS或调度。固定窗口内25／25份C feedback已与精确RX时间戳和CAN解码字段唯一对应；这项局部证据不提供完整source或性能资格。见[局部诊断](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/return-execution-preparation/c-first-cause-preparation/analysis001/RESULT.json)、[wire补充](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/return-execution-preparation/c-first-cause-preparation/WIRE-SUPPLEMENT-001.json)及[第103节与时间线图](k20-k1000-control-20261110.md#103-局部c时间线解释年龄首因链路责任仍未确定2026-11-12)。

[bias最终恢复](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/bias-return-model-preparation/execution-preparation/FINAL-RESTORATION-001.json)确认三轴原20 ms新鲜度、健康禁能、绝对位置有效及模式1／500 Hz，S19 STOP确认，C周期反馈恢复；恢复0 ENABLE／0 START，S19／Cfalse义务关闭。owner原rc1及首次归档路径绑定失败分别保留，后续只读闭合与完整审计另有保存记录，原门限未改。

候选native0.805＋host Dh0.25的四个固定波形模型、node构建／五组纯测及两组私域已闭合。normal r0的54项、原C断流r1的62项检查通过；最初启动配置拒绝及缺trace分析失败保留，v2只明确两轴绝对名称和三项inactive extra参数零值，复用同一node binary，假数据和guard不变。[controller准备资格](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/candidate-phase-id-preparation/controller-preparation/ROOT-CONTROLLER-QUALIFICATION-001.json)明确physical_execution_admitted=false；private host非零行只证明fake输入下的逻辑身份，不是实机减振或相位证据。详见[第102节](k20-k1000-control-20261110.md#102-负向定位因c反馈年龄中止候选节点完成两组私域验证2026-11-12)。原DIRECT N0完整释放／背景失败不变。

两个确定性相位仍固定5.5／12.5／34.5Hz、12秒六个2秒块、A／B相反最多6码。[估计器七项合成测试](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/candidate-phase-id-preparation/estimator-preparation/ROOT-PURE-001.json)已通过；[有限测量规则](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/candidate-phase-id-preparation/estimator-preparation/RULES.md)保留真实tick时间和原同tick滤波差速。r0、r1现均取得来源合格记录；固定成对估计已执行一次，三个频点全部未解析，未提供物理LFT支持。两次全窗直接复响应离散度通过不代表各分段及邻频门通过，也不能把两条确定性记录当总体置信区间。 执行／source适配器的[四项纯检查](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/candidate-phase-id-preparation/execution-preparation/ROOT-PURE-001.json)也已实际通过，physical_actions=false。

## 结论与适用范围

**已经检测到低速空载时的周期波动；目前没有满足 K20–K1000 全范围平顺要求的可交付配置。** K500、K1000 已分别进行了有实际行程的自由施力和低速双边真机试验。部分修改降低了某些波动指标，但尚无候选同时通过平顺性、同步、规定速度释放及完整工况覆盖。因此，不能把界面可以设置 K1000、程序完整运行或最后能停下来称为目标达成。

固定12.5 Hz及C优先读取的软件、私域和模型证据保留。独立DIRECT的完整计划／原codec／六项新几何风险及唯一common已完成，模型峰值0.7645591864<0.8，1.158ms仅为假设；随后真实N0完整运行21.600175秒，原source／AB-C侧车／uptime通过，但实测结果未取得背景或性能资格。

三轴释放前到速均通过，无持续增长，A/C停稳；B在原5秒内未确认连续0.5秒停稳，末半秒报告速度p95 0.06105006105>原0.05。六项平顺性仅A通过，A/B/相对3–80 Hz为0.450293／0.631489／0.939873 mrad，相对峰峰值5.084100 mrad，原短窗主峰11.5 Hz。历史32项通过不豁免原失败。最终source_qualified=true、fullrelease/background/N0_reference=false，不重跑N0或直接进±，也不放宽释放门，见[第97节](k20-k1000-control-20261110.md#97-direct-n0来源通过b停稳与五项平顺性未通过2026-11-12)与[最终闭合](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/n0-closure-preparation/analysis001/RESULT.json)。

以下为此前阶段的历史汇总，当时累计74次完整有限真机采集／87次ENABLE；无激励负、正向均完整来源通过且六项平顺性全部false。负向释放经透明方向补充通过；正向释放因A到速幅值超原上限而false，三轴随后停稳不豁免该门。r0/r1含激励来源／释放通过及成对三频点未解析、旧N0及第112节partial失败均保持。有限命令功诊断、第一B、C2及撤力预留C3模型尝试均已结束；第一B正式否决，C2／C3各有两次partial且拒绝真机，无完整窗口性能分数。实际控制器未改；固定末端诊断及主动软化A两次partial均已结束，A亦拒绝真机。本次A与既有B预算变体关闭，原预算和全部门未改；单12.5 Hz／18码四模型完整但真速度门全部失败，固定S12已关闭，未进入node／private／硬件；wave固定版已因一例静态保持精度失败关闭，四plant模型未构建／运行；WR独立位置IIR pure实际5／5组、14／14保持通过，四模型却均提前终止，保存前段诊断完成后固定WR已拒绝硬件；完整风险／性能未评分，原门不变。高分辨率两旧尾段保存分析已完成；有细分码与较小半窗变化，也保留原偏置、约0.88 mrad异步跳变及消费年龄。高分辨率慢通道六组pure及两模型来源／11项风险门通过，但两项平顺性失败均保留，名义模型完整释放退化，固定方案已关闭并拒绝硬件。原H的A/C四字段滤波／延迟结构对照现已完成，两模型来源、风险、六项平顺性与原完整释放均通过；控制器未改，预测变化仅说明模型结构敏感，不授硬件资格。新旧模型及真实失败并存，HR关闭不变。双向真实命令导出已通过、普通A/B MIT Kp码全0；未知启动目标仅在固定时延／禁能假设下由真实中性MIT于使能前覆盖。四个固定回放及一次评价现已完整结束，但两模型仍未匹配实测；A/C残差改善不替代A−B全窗与B释放预测偏差，完成不授原验收或硬件资格。当时后续仅审查C失能／主动C与被动耦合接口，尚未选新模型或硬件；K20–K1000目标仍未完成。

当时的[无激励正向最终恢复](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/candidate-no-injection-preparation/positive-execution-preparation/FINAL-RESTORATION-001.json) SHA `418470e8894331c46c108cd0924f0744df06c05568db612de068b56c2b3d2e86`已闭合：A PID1096480／start259400785、B PID1097142／start259400888、C PID1117847／start260346565，broker PID934039，S19 PID1117641／start260342871；保存manifest SHA `1ea4141aca8fa731ad9fcb4a5893b2a0caed64b7916e5ab5e30bfd37d22dfb05`。三轴新鲜禁能、STOP确认、C周期反馈和S19恢复，两项义务关闭。

随后[固定三窗描述](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/reported-velocity-comparison-preparation/analysis001/REPORT.md)支持禁能前／耦合尾／禁能后原释放p95为0.03663／0.06105／0.03663 rad/s；两个禁能窗虽有个别超0.05样本，p95仍未超门，不能称禁能p95也失败。报告位置范围约1个映射LSB／1个LSB／0不证明物理静止或唯一原因。源码版本与原结果已闭合保留。

随后Dc=0.4、local=0.005、native Kd请求0.805／wire659的[两个模型结果](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/dc040-model-preparation/model-run001/RESULTS.json)均只失败于B原尾段RMS<0.05：nominal为0.06741274446、假设额外延迟1.158ms为0.05707743060 rad/s；全程速度峰及其余十门通过仍不能抵消。该constant D040不上机，原失败保留，见[第98节](k20-k1000-control-20261110.md#98-三窗记录区分速度超限d040两模型被尾段rms排除2026-11-12)。

新增[保存模型尾段诊断](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/dc040-tail-diagnosis/RESULT.json)在固定五秒内得到B及A−B模型真值速度峰约5.40／5.20 Hz，B的0–10 Hz Hann谱功率占比约73.38%／70.41%；原半秒风险门没有重算或更换，未知native-D内部力矩也没有推定。ROOT[仅模型选择](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/ROOT-HOST-DAMPING-MODEL-SELECTION-001.json)为native0.805加host差模Dh0.25，使用原8ms滤波速度的nominal及假设延迟[两模型保存结果](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/host-damping-model-preparation/model-run001/RESULTS.json)现均通过原11门：B原末半秒真速度RMS为0.008161425725／0.008312758960 rad/s，逐控制步host核验、五组纯测和构建／40依赖均完成。首次编译失败保留；候选node构建、纯测和两组私域已完成，当时无真实电机部署；后续首次r0真机结果见第110节，早期模型记录，见[第100节](k20-k1000-control-20261110.md#100-低native阻尼加主机差模阻尼通过两固定模型实机相位仍待评估2026-11-12)。该架构已有[已有HOST_P0_OPTIONS限制](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/control-design/HOST_P0_OPTIONS.md#3-separate-native-damping-from-host-differential-damping-only-after-phase-identification)，相位／时延与被动性边界未解决，不构成收益结论，另见[本次静态设计限制](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/host-damping-model-preparation/DESIGN.md)；见[第99节](k20-k1000-control-20261110.md#99-d040尾段以低频为主主机差模阻尼仅进入模型准备2026-11-12)。

该结论针对当前装配、接口和已试方法，不是“任何算法在这套硬件上都不可能”的证明。B 轴没有实体止挡，也没有独立校准的机械端口力矩，因此没有真实硬接触或物理刚度1000 Nm/rad的验收结论。自动数据不能代替最终的人工触感复核。

## 直接回答振动是否被测到

在0.3 rad/s持续运动中测到约33–40 Hz的明显相对运动，K500/K1000的A/B相位接近反向。其他工作点还出现约6.5、11.5和19–20.5 Hz分量。手握后不易感到可能与附加阻尼、负载或机械约束有关，但本次没有用受控人手负载证明唯一原因；高速时人的感觉不同也不能代替频谱测量。

独立B轴、A/C禁能、无双边反馈时仍出现随速度移动的周期分量。因此不能将全部波纹归咎于双边弹簧自激。电机侧高分辨读数与紧凑反馈均保留主要频率，排除了“仅由紧凑位置编码台阶产生”的解释，但它们不是独立物理传感器，尚不能排除共同编码器误差。输出侧传感器的时序和有效动态也不能假定等同电机侧。

## 关键实测证据

单位为mrad。下表来自各自事前固定的评分窗口；不同候选的整形、阻尼或起点不同，不作单参数因果比较。

| 实测配置／工况 | 相对位置3–80 Hz RMS | 去趋势峰峰值 | 结论 |
|---|---:|---:|---|
| K200，高频极限75，0.3 rad/s，关闭补偿 | 1.555 | 7.842 | 未通过 |
| K500，高频极限50，0.3 rad/s | 1.251 | 7.012 | 未通过 |
| K1000，高频极限50，0.3 rad/s | 1.174 | 6.142 | 未通过 |
| 500 Hz K1000／高频25长记录参考 | 0.717 | 4.889 | 仍未通过 |
| 同轮Half阻尼候选 | 0.688 | 4.142 | 仍未通过，完整释放也失败 |
| 1 kHz同名义增益工况 | 0.852 | 4.858 | 描述值；平顺性失败，RID81来源门未通过 |
| 新独立DIRECT N0 | 0.940 | 5.084 | 来源通过；五项平顺性及B停稳失败，不是合格背景 |
| 原平顺性上限 | 0.500 | 3.000 | 各次均需满足 |

K500/K1000在C请求0.8名义Nm时都有约0.26–0.27 rad实质行程，相对角差RMS分别约0.961/0.842 mrad。这个输入带来实际运动，优于只看静摩擦范围内几个编码码的“同步”；但两次控制参数并不完全相同，不能由数值差异证明K翻倍的独立收益。详情与原记录链接见[完整报告第2节](k20-k1000-control-20261110.md#2-k500-与-k1000-的实测结果)。

最新参考和Half候选仅A轴单项平顺性通过，其余五项未通过。Half的B释放前速度0.27977 rad/s低于预定0.285下限，因此没有执行预定合格配对比较。两者完整12秒、未去均值的固定起点同步误差RMS约0.691/0.703 mrad，不能用部分频带下降宣称总体同步改善。见[完整报告第65节](/home/robot/Documents/dm_motors/docs/k20-k1000-control-20261110.md)及[当前摘要](k20-k1000-current-summary.md)。

1 kHz新工况完成原21.6秒运动、记录和STOP，六项平顺性仍只有A一项达标。完整12秒固定起点同步误差RMS为0.922 mrad；它与旧500 Hz记录不是合格配对。输出编码器RID81最大RX间隙20.015939 ms超过原20 ms门，导致来源和完整释放正式资格不可用；原始5秒零输出及末半秒安静仅保留为描述，不能称为释放失稳或正式通过。另有一项C频带噪声超过原历史上限。当前1 kHz方案不推广，门限不放宽，详见[完整报告第84节](k20-k1000-control-20261110.md#84-真实1-khz工况完整执行但平顺性与来源资格未通过2026-11-12)。

## 为什么提高名义K没有直接解决问题

1. **设置值不等于同步带宽。** 当前研究配置为 `Keff(s)=25+975/(1+0.5s)`，静态名义系数1000，高频趋于25，慢支路达到90%约需1.15秒。它利用频率整形降低高速反馈作用，代价是变化中的实际刚度和相位不能用“1000”一个数字描述。
2. **采样、量化和内部动态同时参与。** 紧凑位置步长约0.3815 mrad，纯K500/K1000乘一个码分别是约0.191/0.381名义Nm的弹簧指令差；这只是未经整形的计算尺度，不是本机实测端口力矩。内部速度响应、主机延迟与机械模态还会改变闭环相位，简单增加阻尼或滤波没有获得可靠的全工况收益。
3. **机械端口与电机坐标不同。** A/C重新固定后的条件空程约0.0214 rad，单侧压紧时条件刚度约165.5名义Nm/rad。不能把A/B软件系数直接称为手柄端刚度；这些机械估计也不是独立力矩标定。
4. **接口存在具体边界。** MIT共享参考结构需要原生Kp=2K，在Kp≤500编码范围下只能到K≤250。差模前馈结构不受这一同样的K上界，但仍受前馈范围、阻尼范围及真实动态限制。当前连续坐标已超MIT位置命令范围，不能直接把取模位置交给原生位置弹簧。

## 已尝试的应对及结果

| 方法 | 已完成的证据 | 当前决定 |
|---|---|---|
| 高频刚度降低、慢支路加长 | 真机部分指标降低，仍不达标，响应变慢 | 不称为全频高K方案 |
| 本地／耦合阻尼重新分配 | 部分改善；另一些候选振动增大或释放不合格 | 不推广失败候选 |
| 共同速度反馈整形 | 仿真通过；真机相对振动反而增加约18.7% | 已关闭 |
| 单纯降低到K25 | 真机波动仍超限，运动同步误差显著增大 | 不能作为本目标的修复 |
| 预测、超前和带通反馈 | 独立预测或条件模型失败，噪声／延迟敏感 | 未批准部署 |
| 空间周期前馈 | 独立B单一工况有局部收益，迁移到双边条件未通过 | 不直接移植补偿表 |
| 反馈处理与记录链路修正 | 减少已发现的积压／观察问题，完成新的有限记录 | 不等同于消除机械波动 |
| 主机及A/B升至1 kHz | 原轨迹完整执行，仍有五项平顺性失败且RID81间隔超原门 | 不推广，不为补15.939微秒差重复同一运动 |
| 两轴共同恒定前馈负载N29 | 0.5秒和唯一后续1秒撤除均在两个既有模型中使A/C超过0.8 rad/s；两份N0与旧基准逐字节一致 | 这两个N29波形不上机，路线关闭；无私域或真机新增 |
| mode4本地位置环 | 2 mrad微步无可辨目标位移；20 mrad能力对照已有7.63 mrad位移，但约0.35秒因速度超门停止 | 本轮支线关闭，不放宽阈值重跑 |

已有基线与候选模型没有准确复现主要实机频率、相位和局部复响应。因此仿真用于排除部分候选和验证程序，不用于把乐观稳定边界直接批准为实机K上限。不能通过修改摩擦或挑选某个模型让结果变好后宣布验证成功。

共同负载路线共完成六次模型执行。1秒撤除时A峰值仍为0.9835／0.9720 rad/s，C为0.8346／0.8350 rad/s；撤除后和末段安静不能抵消全程超限。该结果排除的是本轮两个固定N29波形，不是所有恒定负载或控制结构的普遍不可能性，见[完整报告第87节](k20-k1000-control-20261110.md#87-固定1秒撤除仍未过模型速度门n29波形路线关闭2026-11-12)。

近期研究已覆盖采样无源性、能量罐、MPC、波变量、预测和空间波纹补偿，检索记录包括2026年文献。它们提供可研究结构，但往往会改变实际阻抗或参考位置，且需要模型、内环或端口能量等条件。没有实现和验证的论文方法不能当作本机已解决。全文／摘要访问范围、DOI和适用限制见[研究综述](high-stiffness-research-20261110.md)。

## 完成目标还缺什么

预定的K20/50/75/100/200/300/500/750/1000、双向0.1/0.3/0.6 rad/s各三次、规定速度释放、长测和人工触感验证尚未完成。现有代表性工况已经有失败，不能跳过它们直接给全范围通过结论。

后续路线应以改变证据条件为前提：确认固件模式4在当前连续坐标下的执行语义及实际增益关系；在独立验证段核对内环模型；若继续物理刚度或能量证明，需要独立校准的输出力矩与位置／时序证据；若进行硬接触验收，需要实际止挡。机械空程和柔度也应在改动后重新辨识。新增固件、传感器或机械方案属于新的实施范围，不能以当前报告替代其验证。

最新两份独立复核确认：同速改变Kd时，机械转矩波纹与编码误差经D产生的运动可以给出相同复响应比；跨速度只有在可信的响应约束下才有条件判别力。官方精确型号手册和公开固件资料确认了V_BW及两侧编码器校准功能，仍未披露实际估速路径。三轴版本已只读复核，A/C与B的sw原始值不同，但没有足以选择升级文件或证明校准失效的依据，见[完整报告第88节](k20-k1000-control-20261110.md#88-原生d测量路径复核尚不能区分力矩扰动与编码误差2026-11-12)。

已询问现场可用独立测量工具，答复尚待取得，[下一步测量证据计划](k20-k1000-next-evidence-plan.md)保持。CSTART到速失败及新DIRECT N0的B停稳失败分别保留；独立common不追认旧失败，也不授予新背景资格。当前不重跑N0或直接继续±，三窗描述已完成且constant D040已被两个模型尾段RMS排除；尾段描述已完成，native0.805+host Dh0.25两模型现已通过，已进入新相位诊断的隔离源码与估计器准备，实机相位及准入仍待闭合，原释放结果保持。本次baseline负向定位已因C mask8中止、未到common，见第102节。工具答复不是全部工作的硬依赖；没有选择升级或校准，也没有振动或全范围通过结论。

## 历史有限能力对照与当时恢复

POSITIVE20-001预先选择一次4秒、+20 mrad后返回的平滑轨迹，原四PI、0.1 rad/s指令速度字段和10%电流比例；A/C保持禁能。新独立位置／速度守卫为35 mrad／0.2 rad/s，原反馈时效和停止规则保持。17项必要纯检查通过，随后仅执行一次真机试次。

B在约0.35秒时报告速度0.207570 rad/s，触发0.2 rad/s守卫并停止；此时位置相对起点已变化约+7.62951 mrad。35个目标已发布、末accepted/applied水位均达到35；179条原生帧的增量与停止后全量核对一致。FC至首FD约0.351106秒，新反馈禁能确认完成。因此模式4并非完全不响应，但完整往返没有完成，事前固定的两个末段评价窗均为空，结果是**未取得能力资格**。0.1速度字段的正确编码不能当作实测速度的硬界，也不能仅凭这次超门确定固件或速度估计的唯一原因。见[本次报告](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/input-priority-control/mode4-safe-runtime/hardware-preparation/POSITIVE20-001/REPORT.md)与[固定分析](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/input-priority-control/mode4-safe-runtime/hardware-preparation/POSITIVE20-001/DIAGNOSTIC-001.json)。

原始失败不改写，本轮mode4支线按事前选择结束。没有通过扩大速度门或再次提高电流来换取通过结果。原四PI、模式1、TIMEOUT4000、V_BW100，以及原启动限幅0.05 rad/s／1%和500/500/125配置均已恢复；[恢复后独立读回与禁能确认](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/input-priority-control/mode4-safe-runtime/hardware-preparation/caps10-preparation/restored001-baseline001/RESULT.json)通过。当时三轴禁能，A/C与S19程序保持；总线/B仍装载隔离研究程序，未把失败候选写入生产默认配置或Flash。最后两项试验及恢复的详细证据见[完整记录](k20-k1000-control-20261110.md)。

在上述mode4支线之后，1 kHz阶段累计64完整／74ENABLE；LF125提前停止增加一次ENABLE，CPRI使能前拒绝未增加，CSTART完整记录增加1／1，DIRECT N0再增加1／1；第102节负向定位提前中止增加0／1，当时合计66／78。[该次负向定位最终恢复](/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/low-frequency-probe-001/c-priority-repair/direct-reference-preparation/return-execution-preparation/FINAL-RESTORATION-001.json)曾闭合当次恢复义务，movement_complete和common_start_reached仍false。随后remaining、micro、bias、PD50和候选r0各增加1／1，达到71／83；第111节部署拒绝不增加计数，第112节return002提前取消增加0／1，r1完整采集再增加1／1至72／85，无激励负向与正向候选各增加1／1，当时74完整／87ENABLE。r0/r1来源及原完整释放通过，成对估计已执行但三个频点未解析；无激励负向完整来源及经方向补充的释放通过，正向完整来源通过而原释放到速失败，两方向六项平顺性全部失败。计数包括诊断与定位，不是性能通过次数；最终目标仍未完成。
