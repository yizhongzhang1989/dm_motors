# I_BW 电流环参数：训练与独立输入真机对照

更新：2026-11-17。**I_BW 从1000改为2000，确实改变了本机命令到运动的响应，但没有证明K1000双边控制已可用。** 训练与独立输入均观察到明显的响应增益增加及相位提前；仅用训练数据冻结的动态模型，比仅增益模型更好地预测新频点，但仍不能称为“带宽翻倍”或“执行时间常数减半”。实验结束后已恢复1000，A/B/C均禁能。

## 接口与实验条件

厂家将I_BW（RID24）定义为电流环增益／响应带宽参数，float可写范围[100,10000]、默认1000，没有公布数值到实际极点的换算关系。它不同于速度滤波参数V_BW（RID32）。本轮实读B的I_BW=1000、V_BW=100、CTRL_MODE=1；改变I_BW时，V_BW和模式保持不变。VBus寄存器实读0，但电机及驱动正在供电，因此该读值不能作为真实母线电压或电压稳定性的证据。厂家与接口原文见[接口核查](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/INTERFACE-EVIDENCE.md)。

只驱动自由B轴，A/C禁能，B的MIT Kp=Kd=0。每段输入9秒：1秒零请求、7秒多正弦（含两端渐入渐出）、1秒零请求；频率8/17/31/43 Hz，500 Hz发送。实际输入以CAN TX的五字段编码及主机发送返回时间为准；该时间不是固件应用时刻，也不把计划波形当作实际执行。位置分别采集紧凑反馈和独立RID81输出编码器，保留各自接收时钟；设备内部采样时刻未知。

新监督工具逐条检查送达的B反馈，固定报告速度阈值8 rad/s、相对使能前位置的行程阈值1.5 rad。异常先提交DISABLE，再清理发送程序并确认新鲜禁能反馈。12项纯对象故障注入检查通过；本轮实际越界也走通了该路径。阈值约束的是所采样的主机终止条件，不是连续物理峰值保证。

## 五段实际记录

| 输入幅值 | I_BW | 结果 | 最大报告速度 rad/s | 最大相对行程 rad |
| --- | ---: | --- | ---: | ---: |
| 原训练输入，单分量0.6 Nm | 1000 | 9秒完整、记录合格、停机确认 | 6.874 | 0.2945 |
| 同上 | 2000 | 5.431秒出现速度越界，提前中止；停机确认 | 8.339 | 0.2407 |
| 原输入的75%，单分量0.45 Nm | 1000（A1） | 9秒完整、记录合格、停机确认 | 4.896 | 0.2556 |
| 同一75%输入 | 2000（B） | 9秒完整、记录合格、停机确认 | 5.995 | 0.3983 |
| 同一75%输入 | 恢复1000（A2） | 9秒完整、记录合格、停机确认 | 4.603 | 0.1873 |

表中Nm为协议名义请求单位；速度和行程是保存反馈的样本极值，包含清理尾段。第一轮2000的首个越界速度为8.266 rad/s，随后采样峰值8.339 rad/s。实际DISABLE TX在主机锁存越界后约1.010 ms出现，以该DISABLE TX为起点，再过约2.365 ms出现新鲜禁能反馈；这两个时差不等于轴物理停稳时间。[失败前缀完整描述](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ROOT-FAILED-B2000-PREFIX-DESCRIPTION-001.json)保留原失败，没有对该前缀作截短频响拟合。

75%输入是独立的新一轮选择：仅把原CSV力矩列逐项乘0.75，其他列、时间、相位和时长不变，速度／行程阈值不变。三段全部重新采集，没有混用第一轮的1000基线。新CSV SHA256为`d25f0ef39b18b9f2da61e7797c8e1fdf3d50dba1bac647e481b059c646bf7a31`。

上述训练阶段增加5次启动采集，其中4段完整、1段越界前缀，以及5次使能尝试；当时累计91次启动采集、90段完整记录、104次使能尝试。两轮临时2000均已独立写回1000并读回，未保存Flash、执行FE或改变S19配置。[最后恢复读回](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-preparation/B-RESTORE1000-001.json)及[末次独立恢复核验](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-preparation/ROOT-FINAL-RESTORED-001.json)分别记录寄存器恢复、结束后的再读回和三轴禁能。

## 独立输入验证：三段采集与固定分析完成

随后采用预先存在的独立输入，频率为11/23/37/47 Hz，原分量幅值0.65/0.55/0.65/0.55 Nm、相位1.7/0.2/2.4/0.9 rad。仅将该CSV的力矩列乘0.75，其他列逐字保留；新CSV SHA256为`071223359dec6649d26c267aaa0e82c60255b534d01926a3f34a61a224efbd0b`。输入相位和分量幅值也不同，归一化频响不能消除可能的波形非线性。沿用9秒时长、B-only Kp=Kd=0、8 rad/s与1.5 rad保护、2–7秒分析窗口。

| 条件 | 采集与停机 | 最大报告速度 rad/s | 最大相对行程 rad |
| --- | --- | ---: | ---: |
| I_BW1000（A1） | 完整、记录合格、停机确认 | 3.675 | 0.2781 |
| I_BW2000（B） | 完整、记录合格、停机确认 | 4.432 | 0.2213 |
| 恢复I_BW1000（A2） | 完整、记录合格、停机确认 | 3.382 | 0.3788 |

三段均未触发保护。第一次启动命令在输出父目录检查处返回2，尚未进入ROS或设备流程；补齐目录后才进行上述A1，失败命令及修正回执均保留，不计为使能或采集。本轮新增3段完整采集、3次使能；累计**94次启动采集、93段完整记录、107次使能尝试**。本研究共6次I_BW RAM写入，均为2000／恢复1000的三对操作。最后独立读回I_BW1000、V_BW100、CTRL_MODE1，三轴禁能；[末次核验](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-validation-preparation/ROOT-FINAL-RESTORED-001.json) SHA256为`1cc5e6f4abc8354f42da2ad401ae09ce5ca170208706bf0901848284b4fe7b61`。

独立记录通过同一固定分析的全帧五字段、RID81 TX/RX、来源及完整性检查。紧凑位置Q/U的结果如下；两个1000比较端点仍不是置信区间。

| 频率 Hz | 2000相对两段1000的幅值增加 | 相位提前 | 恢复1000／初始1000幅值比 | 恢复相位差 |
| ---: | ---: | ---: | ---: | ---: |
| 11 | 30.2%–30.3% | 3.27°–3.92° | 1.0010 | +0.65° |
| 23 | 34.8%–35.8% | 5.97°–6.84° | 1.0073 | −0.88° |
| 37 | 46.2%–50.1% | 4.89°–5.28° | 1.0270 | +0.39° |
| 47 | 51.4%–61.6% | 9.01°–9.16° | 1.0673 | +0.15° |

报告力矩T/U也增大约26%–47%，恢复后的幅值比约0.988–1.001。但高频观测仍有分歧：47 Hz的RID81返回幅值比1.3266、相位差+44.88°；紧凑通道该点也有6.7%返回幅值变化。报告速度相对紧凑位置导数的比值，在2000／初始1000的37/47 Hz分别为0.941/0.898。因此不能把高频紧凑位置结果当成已由多路精确交叉确认的物理响应。

独立轮紧凑位置残差RMS为15.32/5.69/5.94 mrad，RID81为15.04/6.52/6.53 mrad；全部回归满秩、条件数约4.7，仍有明显非谐波运动和工作点变化。实际U逐段从发送帧积分，未假定三个请求表相同就等于实际输入完全相同。[独立轮完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-validation-preparation/ANALYSIS-RESULT-001.json) SHA256为`e02b61827ba903c306c2197fab895150f3b85f56a527452428ea8190126f5dac`，来源见[实际输入清单](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-validation-preparation/ANALYSIS-INPUTS-001.json)。

## 训练模型预测独立频点：动态描述优于仅增益

为避免用新数据反过来调整解释，只用原训练组8/17/31/43 Hz的紧凑位置Q/U拟合。各频点取`R=G2000/((G1000,A1+G1000,A2)/2)`，先对两个基线作复数平均；它不同于直接平均两条幅值比。拟合四族全部保留：实增益g、g加相对纯延迟、g加一阶超前／滞后、及两者组合。使用相同等权复数平方误差，固定参数盒及1/3/9/27个起点，共40次有限优化，不根据验证误差追加优化。

拟合源、评价源、参数与11/23/37/47 Hz预测已在独立响应分析之前冻结。这一选择发生在独立采集已完成、但仅查看保护和记录资格之后，不冒称全部试验开始前已完成模型注册。后续评价只比较保存预测，没有重新拟合。

| 模型族 | 训练复数RMSE | 独立频点复数RMSE |
| --- | ---: | ---: |
| 仅实增益 | 0.14820 | 0.21215 |
| 增益＋相对延迟 | 0.07497 | 0.14534 |
| 增益＋一阶超前／滞后 | 0.03972 | 0.09394 |
| 增益＋一阶超前／滞后＋相对延迟 | 0.03479 | 0.10339 |

RMSE是无量纲复响应比的误差，既不是位置振动幅度，也不是减振百分比；没有设置显著性或动力学通过门。动态族在这一固定预测准则下优于仅增益，支持“变化包含可预测的相对动态形状”这一有限解释。参数最多的模型训练误差更低、独立误差却高于三参数模型，不能只按训练拟合优度增加复杂度。

![训练与独立波形的相对响应及冻结预测](assets/high-stiffness-20261116/ibw075-independent-prediction.png)

图中R使用复数平均基线，与前面的B/A1、B/A2表定义不同。曲线仅连接四个保存的验证预测点，没有连续频率求值或重新拟合；[SVG版本](assets/high-stiffness-20261116/ibw075-independent-prediction.svg)可独立查看。

三参数模型为`R(s)=1.23235*(1+0.00524146*s)/(1+0.00417681*s)`。37/47 Hz的实测R幅值为1.481/1.564，预测为1.394/1.430，仍有偏差；47 Hz的幅值残差−0.1336、相位残差−2.92°。四参数模型则用约7.880/6.744 ms及−0.204 ms相对延迟得到另一组描述。这些参数不分别等于两种设置下电流环的物理时间常数。负相对延迟也不能直接作为能读取未来输入的执行块。

[冻结训练预测及全部起点](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-validation-preparation/TRAINING-PREDICTIONS-001.json) SHA256为`3fc226ee155d77f4dd20ccfee1d084a883f84b221681fc6c155ca00a798113bb`；[无重拟合独立评价](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-validation-preparation/HELDOUT-EVALUATION-001.json)为`14cfef786ce60b68b52e8dc8cfba8072c384ff4988dd2d704d53a50fa564a26b`。[事前固定方法](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-validation-preparation/RELATIVE-RESPONSE-MODEL-METHOD-DRAFT-001.md)与[工程解释](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-validation-preparation/RELATIVE-PREDICTION-INTERPRETATION-001.md)给出参数盒、优化限制及可辨识性边界。


## 原训练组75%对照的固定频点结果

分析预先固定为2–7秒，采用原辨识器的8阶Legendre趋势与1–60 Hz正余弦回归，只报告四个激励频点。输入U来自实际CAN TX力矩的零阶保持积分；分别计算两路位置Q/U、报告速度V/(jωQ)及报告力矩T/U。全帧五字段、RID81原始float、精确TX/RX对应、采集完整性和文件哈希检查通过。分析不拟合τ，不自动判定动力学或高K通过。

下表为紧凑位置Q/U的复比值。区间只是分别与A1、A2比较的两个结果范围，**不是置信区间**。

| 频率 Hz | 2000相对两段1000的幅值增加 | 相位提前 | 恢复1000／初始1000幅值比 | 恢复相位差 |
| ---: | ---: | ---: | ---: | ---: |
| 8 | 26.4%–29.7% | 3.58°–3.92° | 1.0263 | −0.34° |
| 17 | 28.5%–31.4% | 4.85°–6.93° | 1.0225 | −2.08° |
| 31 | 34.1%–39.2% | 6.34°–10.63° | 1.0380 | −4.29° |
| 43 | 35.4%–40.7% | 4.96°–5.37° | 0.9624 | +0.42° |

![固定75%输入下的两路位置响应复比值](assets/high-stiffness-20261116/ibw075-aba-response.png)

图中连线只连接四个测量频点，不表示已经辨识出整个频段的连续模型。[SVG版本](assets/high-stiffness-20261116/ibw075-aba-response.svg)可独立查看。

报告力矩T/U在2000时也增加约22%–43%，恢复后幅值比约0.998–1.011。8/17 Hz的RID81位置响应方向与紧凑位置一致。报告速度相对紧凑位置导数的比值，在2000对初始1000的8/17/31 Hz比较中约0.998；因此“只是报告速度显示变快”不足以解释全部结果。但报告力矩并非独立电流或轴端力矩传感器，不能据此给出精确物理力矩增益。

## 结论的边界与对高K的意义

高频RID81的返回重复性明显较差：31 Hz返回幅值比1.188、相位差+7.91°；43 Hz返回幅值比0.869、相位差−23.35°。不能拿这一路高频变化当作高精度交叉确认。紧凑位置拟合残差RMS在A1/B/A2分别为22.35/6.17/7.12 mrad，RID81也存在相近量级残差。回归满秩且条件数约4.7，只说明该数值问题没有明显病态，不代表系统线性、频点精度高或残差就是比值的不确定度。

训练及独立轮的工作点和运动漂移并不完全相同，摩擦、机械非线性、有限窗口以及观测时延仍可能影响比较。两轮新激励与各自返回记录，加上冻结模型的独立预测，支持**I_BW对命令到运动／报告力矩的响应存在可复现的增益和相对动态效应**；尚未唯一分离电流环增益、力矩执行τ、纯延迟和观测链。仅8–47 Hz的八个受激频点有本次证据；回归使用1–60 Hz基函数不等于获得了该频段全部响应，更不约束高K可能依赖的更高频行为。

因此不能保持“执行增益恒为1”的旧假设、把全部变化强行解释为τ下降。按厂家描述，MIT合成扭矩送入I_BW配置的电流环；若本次FF上的变化同样作用于P/D合成扭矩，则K与D的有效标度也可能改变，本轮P/D=0尚未直接验证这一点。相位提前不单独构成双边稳定性保证。本轮没有增加K500/K1000双边通过证据，I_BW保持原值1000。

仿真接口核查还发现，现有模拟器RID24只保存和读回，不参与执行动力学；直接把模拟寄存器改成2000不会模拟本次效应。其`actuator_gain`作用于MIT P/D/FF合流后的完整请求，纯FF试验未证明P/D同样变化。本轮相对模型若乘到旧B执行通道，通常成为两极一零，不能把拟合分母4.177 ms直接替换旧模型的3.324 ms。只能改变B，也不能将其复制给A/C；坐标、时序、机械耦合和原保护均仍需保留。[真实源与模型接入分析](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-validation-preparation/MODEL-CHANNEL-FEASIBILITY-BASE.md)记录了这些限制。本阶段实际执行的是相对响应拟合和独立预测检验，没有伪称已经执行了更新后闭环仿真。

增益增加本身也不是稳定性改善。例如在明确限定的对称两轴说明模型中，若g同时乘受控刚度和阻尼，特征式为`τJ s³+J s²+gD_eff s+2gK`，严格稳定条件仍为`D_eff>2Kτ`，g相消；物理阻尼、实际单侧改变及其它动态不在这个推导内。[共同增益推导](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-validation-preparation/COMMON-GAIN-ROUTH-BASE.md)不构成本机稳定性判定。

**本轮完成的结论是：I_BW值得作为执行通道的辨识因素，但2000目前不构成高同步、低振动的控制修复或推荐配置。** 既有高K模型和真机失败仍然有效，K20–K1000全范围目标尚未验收；这不是对所有未来方案的不可能证明。当前没有由这四种模型支持的新高K真机候选，也不继续扩大I_BW扫描来寻找表面上的通过。后续若使用该路径，需要约束候选真正依赖的频段、观测时序及通道不确定性，并在相同有效回复力下证明闭环收益；仅追加一个更乐观的τ不满足这一要求。

固定分析的[完整结果](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-preparation/ANALYSIS-RESULT-001.json) SHA256为`bc83beb872aa6ad17f9f95d2056934470ce6b0cfc191ae3778ed1b9a6fd46f94`；[输入清单](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-preparation/ANALYSIS-INPUTS-001.json)、[实际运行回执](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-preparation/ROOT-ANALYSIS-001.json)、[源与结果窄审](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-preparation/SAVED-ANALYSIS-REVIEW.md)及[工程解释](/home/robot/.ros/dm_motor_optimization/20261116-resume/current-loop-bandwidth-investigation/ibw075-preparation/ENGINEERING-INTERPRETATION-001.md)保留复核依据。
