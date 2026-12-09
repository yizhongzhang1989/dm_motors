# 已保存实测记录的命令感知预测对照（2026-11-18）

**当前 command-aware 预测器不具备部署依据。** ROOT 完成三组纯软件检查和一次固定离线回放，八条状态历史均完成，`rc0`，没有数值或历史失败；但三个有本轴命令的“记录／轴”组合，在 2 ms 和 4 ms 两档预测中，command-aware 的整记录 RMSE、MAE、P95 绝对误差和峰值绝对误差全部大于 no-command 对照。A 单轴记录中始终禁能的 C，两种状态预测完全相同。软件执行成功不能写成预测改善或控制资格通过。

本轮只读取已保存数据，没有新的物理模型轨迹、设备动作或控制器部署。真实计数仍为 **122 次采集启动／112 份完成记录／130 次使能尝试**；ABC 禁能，生产 b38 的 K500／T.04／Dc.65 未改，高 K 双边目标未完成。

固定输入是 `A-nativeP164-reverse120-001` 和 `AC-quasistatic-CP82D32-001` 两份已通过独立原始数据审计的记录，各取 A、C。每个轴分别保持 command-aware 和 no-command 两条历史，共八条；每条历史同时给出两档预测，因此下表有八个“记录／轴／预测时距”组合，不能把它们叫作八次实机或八个新闭环模型。

四种方法都使用相同因果可见的 compact 位置。command-aware 额外使用本轴完整实际 MIT 字节及 FC／FD；no-command 使用同样的时钟、位置创新和参数，但把电机力矩贡献恒置零，由未知负载加速度状态解释运动。ZOH 保持最新已知位置；CV 使用 no-command 最新一次创新后的速度从最新 RX 标签外推。没有调参、拟合、预测值量化或按结果选择方法。A 单轴记录的 C 没有本轴 MIT／FC／FD，且本轮不显式输入另一轴命令或 AC 耦合模型，因此两种状态预测相同是这个消融结构的预期结果，不能据此认定 A 的命令对机械相连的 C 没有影响。

下表为完整记录的 **RMSE，单位 mrad**。F 是 command-aware，N 是 no-command；数值转写自保存结果，未重新评分。

| 记录 | 轴 | 时距 | F | N | ZOH | CV |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| A reverse120 | A | 2 ms | 0.857934 | 0.123279 | 0.126936 | 0.120900 |
| A reverse120 | A | 4 ms | 1.080217 | 0.142354 | 0.150138 | 0.133752 |
| A reverse120 | C（禁能） | 2 ms | 0.144299 | 0.144299 | 0.174541 | 0.172807 |
| A reverse120 | C（禁能） | 4 ms | 0.155286 | 0.155286 | 0.187932 | 0.179906 |
| AC26 CP82D32 | A | 2 ms | 0.115865 | 0.073213 | 0.089485 | 0.091603 |
| AC26 CP82D32 | A | 4 ms | 0.136486 | 0.078688 | 0.091672 | 0.095190 |
| AC26 CP82D32 | C | 2 ms | 0.401218 | 0.105799 | 0.113170 | 0.118006 |
| AC26 CP82D32 | C | 4 ms | 0.497009 | 0.117033 | 0.118020 | 0.124629 |

![两份完整记录中四种方法的 2 ms／4 ms 报告位置 RMSE](assets/ac-reconnected-20261117/command-shadow-rmse.png)

图由 ROOT 直接绘制上述保存结果，没有重算模型或预测。[SVG](assets/ac-reconnected-20261117/command-shadow-rmse.svg)／[PDF](assets/ac-reconnected-20261117/command-shadow-rmse.pdf)。

峰值误差也没有被平均值掩盖：reverse120 的 A，F 在 2／4 ms 分别为 11.614430／14.425746 mrad，N 为 1.073479／1.277203 mrad；AC26 的 C，F 为 5.294244／6.608382 mrad，N 为 1.535669／1.716795 mrad。完整 MAE、P95、峰值、带符号偏差及 compact 格单位都保留在下列 `RESULT.json` 中。本轮未自动将 N、ZOH 或 CV 提升为控制器候选。

所有方法共享每个候选点及评分资格。每轴第一次因果可见、完整 raw／typed 匹配的 status0 观测初始化后，固定等待 0.5 s；不在反转、NEUTRAL、FC 或 FD 处重新暖机。评分保留暖机后完整记录、实际禁能尾及其后仍被记录的片段。分母是暖机后的共同候选数，以下“变码点”表示未来标签的任一插值端点码不同于最新已知码，不表示独立真实运动测量。

| 记录／轴 | 时距 | 评分点／候选点 | 覆盖率 | 共同评分中的变码点 |
| --- | ---: | ---: | ---: | ---: |
| A reverse120／A | 2 ms | 5219／5255 | 99.3149% | 920 |
| A reverse120／A | 4 ms | 5220／5255 | 99.3340% | 1011 |
| A reverse120／C | 2 ms | 5206／5253 | 99.1053% | 1855 |
| A reverse120／C | 4 ms | 5197／5253 | 98.9339% | 1930 |
| AC26／A | 2 ms | 14782／14956 | 98.8366% | 1448 |
| AC26／A | 4 ms | 14784／14956 | 98.8500% | 1497 |
| AC26／C | 2 ms | 14475／14579 | 99.2866% | 2221 |
| AC26／C | 4 ms | 14456／14579 | 99.1563% | 2244 |

reverse120 的 A／C 分别匹配 5507／5504 条观测，暖机排除 252／251 条；AC26 的 A 为 15217 条 typed 中匹配 15208 条，9 条未匹配被明确计数，C 匹配 14830 条，暖机分别排除 252／251 条。余下未评分点来自超过 4 ms 的标签插值括点间隔或记录末端没有未来标签，不是某一种方法自行缩小评分集合。四个“记录／轴”的每条状态历史分别发生 1415、0、5894、6784 次迟到事件回放；所有历史的 `history_failures` 均为 0，`FAILURES.jsonl` 为空。

原计划阶段只按未来 **RX 标签时间**相对保存的 `result.start` 分组，不把源计划时刻当成实际命令应用或设备采样时刻。以下列出全部原计划阶段的 RMSE，单位为 **compact 格**（一格为 25／65535 rad，约 0.381476 mrad）；每格表项为 **F／N**。reverse120 的 C 两方法逐项相同，故只写共同值。暖机可能裁去初始阶段的一部分。

| reverse120 阶段（源时间） | A，2 ms：F／N | A，4 ms：F／N | C，2 ms：F=N | C，4 ms：F=N |
| --- | ---: | ---: | ---: | ---: |
| 初始 P 保持 [0,1) s | 0.042680／0 | 0.053787／0 | 0.321548 | 0.324054 |
| 负向五次轨迹 [1,2) s | 2.214814／0.501498 | 2.805283／0.607021 | 0.540903 | 0.630878 |
| 远端 P 保持 [2,4) s | 0.214294／0.222996 | 0.219829／0.233840 | 0.275345 | 0.275226 |
| 正向返回 [4,5) s | 3.347579／0.642782 | 4.216765／0.788831 | 0.463661 | 0.551882 |
| 返回后 P 保持 [5,10) s | 0.760257／0.255167 | 0.845036／0.264616 | 0.384183 | 0.393063 |

| AC26 阶段（源时间） | A，2 ms：F／N | A，4 ms：F／N | C，2 ms：F／N | C，4 ms：F／N |
| --- | ---: | ---: | ---: | ---: |
| 初始保持 [0,1) s | 0.026474／0 | 0.030492／0 | 0.126830／0.105711 | 0.134622／0.101352 |
| 升正 [1,5) s | 0.438360／0.262795 | 0.522080／0.294806 | 1.204197／0.295973 | 1.479295／0.325330 |
| 正保持 [5,7) s | 0.418494／0.165722 | 0.508658／0.168441 | 0.293128／0.299146 | 0.308970／0.316034 |
| 正到负 [7,15) s | 0.398574／0.263159 | 0.467656／0.282444 | 1.163737／0.389800 | 1.436676／0.443694 |
| 负保持 [15,17) s | 0.150358／0.138418 | 0.158113／0.147854 | 0.402899／0.353885 | 0.444572／0.364509 |
| 返回零附近 [17,21) s | 0.206935／0.210112 | 0.207860／0.214747 | 1.187067／0.224315 | 1.469911／0.235493 |
| 双轴 ACTIVE 保持 [21,26) s | 0.009964／2.19714e−6 | 0.012229／2.57828e−6 | 0.128393／0.037877 | 0.159429／0.043592 |

三个阶段存在小幅 RMSE 例外：reverse120 的 A 远端保持、AC26 的 A 返回零附近、AC26 的 C 正保持，两档 F 的 RMSE 都略低于 N，但这些阶段的 **MAE 都更高**，不能写成该阶段全面改善。AC26 最后五秒仍是双轴主动保持，并非自由释放。静止报告码上的零或极小误差只说明能预测同一报告值，不能解释为相同量级的真实位置精度。

禁能尾也保留在整记录中，以下仍为 **RMSE，compact 格，F／N**：

| 实际保存的禁能尾 | 2 ms | 4 ms |
| --- | ---: | ---: |
| reverse120／A，约 0.5 s | 8.284827／0.077822 | 10.439706／0.135723 |
| reverse120／C，约 0.5 s | 0.183972／0.183972 | 0.208865／0.208865 |
| AC26／A，约 2 s | 0.274108／0.038618 | 0.347371／0.035413 |
| AC26／C，约 2 s | 2.158040／0.061513 | 2.712787／0.081003 |

![完整记录的 2 ms 预测误差，灰色区域为保存的禁能尾](assets/ac-reconnected-20261117/command-shadow-whole-record-errors.png)

横轴是未来报告 RX 标签相对原源计划开始的时间；未评分点留为空缺，不补值。此图保留完整 2 ms 误差序列，灰色区域标出实际保存的禁能尾。[SVG](assets/ac-reconnected-20261117/command-shadow-whole-record-errors.svg)／[PDF](assets/ac-reconnected-20261117/command-shadow-whole-record-errors.pdf)。两图及其输入、绘图源的 SHA 见[图来源清单](assets/ac-reconnected-20261117/command-shadow-sources.json)。

此外，preplan、计划结束至完整禁能尾开始、posttail 三类保存片段也没有删除。计划结束至尾开始只有 3–5 个共同评分点；reverse120／A 的 4 ms 在其中出现 MAE 较小而 RMSE 仍较大的混合结果，不能拿这个极短段替代完整尾。AC26／C 在 posttail 的 F／N 差异已在约 1e−14 rad 的浮点残差量级，不构成物理改善证据。所有分段的逐方法点数和指标均保存在原结果中。

本次失败范围是“固定 actuator 先验、固定未知负载加速度估计与固定时延假设的组合，在这两份报告位置记录上没有获得整体命令增益”。ramp 与撤驱附近的误差可能涉及命令模型、负载状态分配及模式／时序误差；现有评分没有唯一分解这些原因。没有据此校准真实力矩、辨识 AC 联轴器、认定某个摩擦或惯量角点为当前装置，也没有证明命令信息对其他因果估计结构无用。

**内部状态日志诊断已完成，原预测与评分没有改变。** ROOT 保持原算法、参数、输入、时钟及评分资格，对同样八条历史作一次带日志的回放；整份 `PREDICTIONS.csv` 与原文件逐字节相同，各轴的评分、排除点和预测器计数对象也完全相同，诊断 `rc0`。日志固定覆盖三个有命令轴各自条件 FD 生效时刻前 100 ms 至后 200 ms，并区分 live 状态的应用／迟到回放与 forecast 副本。保存摘要含 1374 对事件前后状态，没有新增参数变体、物理模型轨迹或设备动作。

日志直接展示了这个冻结预测器内部的一条错误链：驱动期间，估计电机力矩 `τ_model` 与折算负载项 `J·a_load` 大体抵消；模式转为禁用时电机力矩清零，负载加速度仍保留，因而内部净加速度 `a_net=τ_model/J+a_load` 突变。下表来自各 lane 首个记录到的 live 内部启用→禁用应用，包含迟到回放上下文；**力矩和加速度全部是离线预测器状态，不是测得的物理量**。

| 记录／轴 | 内部撤驱事件 | 撤驱前 τ_model（Nm） | 撤驱前 J·a_load（Nm） | 内部 a_net 前→后（rad/s²） |
| --- | --- | ---: | ---: | ---: |
| reverse120／A | status0 位置观测，迟到回放 | +0.229650 | −0.228363 | +0.400232 → −71.010521 |
| AC26／A | 假定 FD 应用 | −0.013189 | +0.015278 | +0.649545 → +4.750672 |
| AC26／C | 假定 FD 应用 | +0.087059 | −0.100202 | −4.462747 → −34.024862 |

reverse120／A 的 status0 在所选有效时钟上早于假定 FD 应用 1.493165 ms；该观测的位置创新只把 `a_load` 从 −71.010352 修正至 −71.010521 rad/s²，清除电机力矩后，原抵消关系随即消失。因此不能把这例写成“FD 才首次清力矩”。AC26 的两个 FD 前后则没有位置创新，`a_load` 原值保持，q／v 也未重置。后续迟到消息会重复应用同一 FD，保存日志保留这些上下文；日志中的应用次数不代表真实设备重复禁能次数。no-command 在相同事件后仍保持很小的内部净加速度：三项依次约 −0.012478、6.93e−11、2.03e−6 rad/s²。

这些证据确认了本次离线预测器中“先学习抵消驱动力的负载项、撤驱后仍保留该项”造成虚假预测加速度的计算机制，并与前述禁能尾预测误差一致；它们不证明真机出现 −71 rad/s² 加速度，也不证明先前真实接触振荡的起因。`J·a_load` 不是标定后的摩擦或外部反力，报告位置及其量化也不是独立轴端真值。原整记录失败、不部署现预测器的结论保留；没有据此选择自动清负载状态、修改参数或新控制器。

因果和量化边界须与结果一起阅读：观测可见时刻是 raw 记录器回调和匹配 typed 回调二者的较晚值，TX 可见时刻取 raw 回调；命令生效取实际 TX acquisition +1 ms，观测有效时刻取 RX acquisition −1 ms。两个 1 ms 都是条件假设，并非实测 firmware 延迟界。每次预测只知道当时已可见的命令和状态，保留已经可见、尚待假定生效的 TX；迟到事件在固定 100 ms 历史内回放，不改写已经输出的预测，也不读取后续计划或 FD。各位置均在与 MIT P 一致的 native 坐标内，未把 absolute_position 直接代入 P 项。

运行前单独冻结的模式说明允许已可见 compact status 修正 shadow 内部 enable 估计：status0 清内部电机力矩；q、v、未知负载加速度和速度历史继续保留并作通常位置创新，status1 可更新内部 enable。它不产生任何设备使能命令。预测目标是 `decision+h` 的未来 RX 标签位置，条件隐状态计算至 `decision+h−1 ms`；评分标签由相邻已保存 compact 位置离线线性插值得到，括点宽度至多 4 ms，不外推。小于一格的误差可以来自对量化报告及其插值的预测，不能等同于真实轴端精度、设备延迟辨识或闭环稳定性。

可复核的冻结文件如下；本文仅静读这些保存结果并转写表格，没有重新执行软件检查、评分或模型。

| 文件 | SHA256 |
| --- | --- |
| [选择合同](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-COMMAND-AWARE-SHADOW-SELECTION001.json) | `6aa727dd608966d32a08b60c4945b2378ca4e513d89fe6755650f43304121231` |
| [运行前模式说明](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-COMMAND-AWARE-SHADOW-MODE-CLARIFICATION001.json) | `ed5441cb23573cc5627f8e448872e7925a51f7cb6c89b163156162d50cdad097` |
| [软件来源索引](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/command-aware-shadow-preparation-v1/SOURCE-SHA256.txt) | `a104ec8c5d445fd6ce2be72f65e2f14bcec7d28a7824f14dcda8635f40d216dc` |
| [完整方法](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/command-aware-shadow-preparation-v1/METHOD.md) | `434cf50c648f1b89d969251e3b2177d716c4f64e5f56cb4a148e430391cbe450` |
| [三组纯检查回执](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/command-aware-shadow-execution001/PURE-RUN.json) | `0f19e1d02eb9a193df2ba8bf46a4fe889ab1cb717437874bfe8d5d9385e73122` |
| [ROOT 完成回执](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/command-aware-shadow-execution001/FINAL.json) | `73884c728f83b8247320e530d846d8f775ce10d60f525ab44652e691a76ac147` |
| [完整指标与覆盖率](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/command-aware-shadow-results001/RESULT.json) | `da129fa5dacbb6ab5e3f34684e2dab63f3b1e18dce99cd6985124464f4188c6e` |
| [全部预测与排除点](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/command-aware-shadow-results001/PREDICTIONS.csv) | `a9c1a537aa8fa7e8b3ab4578d6b518dae117f55f147b95efbd70e261ecd8b96b` |
| [ROOT 本轮结论](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-COMMAND-AWARE-SHADOW-CONCLUSION001.json) | `deaa12b9ab1c0f7b0b1a1788e3fcbb7cac5060f54c9c2ff4c9a0658a2f88699c` |
| [图来源清单](assets/ac-reconnected-20261117/command-shadow-sources.json) | `9aa3de59955a4365847487eec9b848ae337449d62d638f2bcf8878b7bc96d3b2` |
| [状态日志诊断选择](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/ROOT-COMMAND-SHADOW-STATE-LEDGER-SELECTION001.json) | `70ab2ba058efe16a190238e25cbd9626820afb90a79b46cd4c5424342e25d0c5` |
| [日志诊断与完整回归回执](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/command-shadow-state-ledger-results001/DIAGNOSTIC.json) | `09af844249c837a90105d93563673882a2ecea2b2e8db94e5254d69cc13bae4c` |
| [内部状态平衡摘要](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/command-shadow-state-ledger-results001/STATE-BALANCE-SUMMARY.json) | `d5de80578e2fabc7bde7f96de571b816d89c5ae7b3995e7b3108c38464bfcea6` |
| [完整事件前后状态日志](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/command-shadow-state-ledger-results001/STATE-LEDGER.jsonl) | `46df7a77815925487ec2eecf813f5b028f9ae6f88e1209ddb896d9ae4af825c7` |
