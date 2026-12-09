# 高刚度双边控制：文献核查与方法选择（2026-11-10）

这份文献记录服务于同日的 K200/K500 仿真与真机研究。K 是本项目关节坐标中的名义弹簧系数，单位 Nm/rad；论文中的 N/m、N/mm、笛卡尔刚度和其他机构的参数不能直接换算成这里的 K。

检索使用 Crossref、OpenAlex 和 arXiv 的公开接口，包含 2023—2026-11-10 的近期记录，并追溯相关基础工作。原始响应、获取时间、PDF 和提取文本保存在 `/home/robot/.ros/dm_motor_optimization/20261109-resume/high-stiffness-stage18/literature/`。这是有明确访问范围的相关文献调查，不声称穷尽所有最新论文。以下区分已读全文部分、已核实摘要和仅检索到的条目。

## 已核实的近期工作

| 工作 | 本次读到的证据 | 对本机有用的结论与限制 |
|---|---|---|
| Roberts、Moore、Colgate，*A New Expression for the Passivity Bound for a Class of Sampled-Data Systems*，IEEE TRO，2024，[DOI](https://doi.org/10.1109/TRO.2024.3433869) | 题名、作者、摘要；开放获取标记存在，但出版社 PDF 请求返回 HTTP 418，没有读到全文 | 明确把采样、虚拟环境传递函数、时延和操作者无源性不足纳入阻尼界。不能把简单无延迟标量公式直接当作本机的稳定性证书，也不能把有延迟的主动 D 视为无延迟物理阻尼。 |
| Mudhangulla、Rajarajan、Anubi，*Passive Stability and Adaptive Control of Teleoperated System using Wave Variables and Predictor Techniques*，2024，[arXiv:2408.07878](https://arxiv.org/abs/2408.07878) | 下载全文；阅读波变量、预测器方法和实验章节 | 波变量结合操作者端 Smith 预测和远端最小加加速度预测。实物是驾驶座舱与 F1/10 遥控车，主要验证速度响应及 0、0.5、1 s 附加网络时延。它支持“预测应处理时延”的方向，但不是本机毫秒级电流/速度内环、高关节刚度接触实验。 |
| Piccinelli、Muradore，*Linearized Virtual Energy Tank for Passivity-Based Bilateral Teleoperation Using Linear MPC*，IEEE TRO，2025，[DOI](https://doi.org/10.1109/TRO.2025.3554447) | 核实元数据与摘要；没有获取可读全文 | 线性化能量罐、能量共享与线性 MPC，用于两个七自由度机械臂装配。可借鉴“预测性能目标受能量约束”的架构；本次没有复现其控制器或声称继承其证明。需要可验证的端口能量、状态模型、不确定度和实时求解时间。 |
| Almasalmah 等，*Passivity Filters for Bilateral Teleoperation with Variable Impedance Control*，ICRA，2025，[DOI](https://doi.org/10.1109/ICRA55743.2025.11128576) | 核实摘要；HAL 下载端返回反爬 HTML，未取得全文 | 通过优化整合无源性滤波、时域无源性和被动设定点调节。稳定时可能改变原始阻抗或参考位置，因此需要同时报告有效刚度、位置漂移和同步误差，不能只报告用户设置 K500。 |
| Zhou、Paik、Atashzar，*Encoding Biomechanical Energy Margin into Passivity-based Synchronization for Networked Telerobotic Systems*，2025-11-07，[arXiv:2511.04994](https://arxiv.org/abs/2511.04994) | 下载全文；阅读摘要、引言及实验设置/结果 | TBPS² 使用经辨识的人体能量裕量改善无源同步的漂移。实验为两名操作者分别握持两端，1000 Hz，网络时延为 100+20sin(t) ms，手部无源性裕量下界 6.8 Ns/m。当前无人握持的自由 B 轴和 C 伺服驱动工况没有这项已辨识人体耗散，不能借用该数值或把论文的同步结果移植为本机证明。 |
| Gong，*A Passivity Criterion for Event-Triggered Communication Control of Manipulator for Bilateral Teleoperation Systems with Time-Varying Delays*，2026-03-20，[DOI](https://doi.org/10.1109/ICAACE69793.2026.11508873) | 核实题名、日期、作者和摘要 | 采样式事件触发通信、时变时延稳定性判据，摘要提供的是仿真验证。它没有给出当前电机、编码器或耦合器的 K 上限；本机已采用 A/B 到达即处理反馈，继续减少通信量也不自动改善内环相位。 |
| *Implementation and Experimental Analysis of Impedance Control Strategies for Haptic Teleoperation in Oil and Gas Environments*，2026-06-07，[DOI](https://doi.org/10.1115/OMAE2026-182279) | 核实题名、日期和摘要 | 摘要讨论三自由度触觉机构、关节/任务空间补偿及奇异位形转矩尖峰；摘要中明确呈现的是初步仿真比较。不能根据标题中的 Experimental 把它计作已核实的高刚度真机成功证据。 |
| *Adaptive Robust Model Predictive Control for Bilateral Teleoperation*，IROS，2023，[DOI](https://doi.org/10.1109/IROS55552.2023.10341847) | 核实摘要；HAL 下载端返回 HTML，未取得全文 | 管束 MPC、集合成员参数估计和最小均方更新处理不确定性；摘要验证为仿真。适合指导本机将 A 轴未辨识内环与轴系动态作为不确定度，而不是用一次拟合的最优参数消除它们。 |

另检索到 DOI `10.1109/TOH.2026.3740279`，但当时只有年份级日期等有限信息，未据此作“截至本日最新已发表结果”的核心论据。

## 基础依据

- Lawrence，1993，*Stability and transparency in bilateral teleoperation*，[10.1109/70.258054](https://doi.org/10.1109/70.258054)：四通道结构与稳定性/透明性权衡。本次核实摘要。位置同步、力反射准确度、操作者感到的阻力应分别评价。
- Hannaford、Ryu，2002，*Time-domain passivity control of haptic interfaces*，[10.1109/70.988969](https://doi.org/10.1109/70.988969)：无源观察器累积端口能量，无源控制器引入所需耗散。本次核实摘要；其特定装置的刚度/时延数值不作为本机上限。
- Niemeyer、Slotine，*Stable adaptive teleoperation*，[10.1109/48.64895](https://doi.org/10.1109/48.64895)：核实题名和 DOI，作为波变量脉络。初始猜测的另一 DOI 被元数据核查判为无关，未采用。
- Colgate、Schenkel，1994，*Passivity of a class of sampled-data systems: application to haptic interfaces*，[10.1109/ACC.1994.735172](https://doi.org/10.1109/ACC.1994.735172)：核实文献身份，说明采样虚拟弹簧必须考虑离散能量。没有据此为含延迟、滤波、饱和和间隙的本机宣称一个严格 K 上限。
- Notomista、Cai，2021，*A Safety and Passivity Filter for Robot Teleoperation Systems*，[arXiv:2102.08630](https://arxiv.org/abs/2102.08630)：下载全文并阅读方法/仿真及结论。QP 同时处理无源性与集合约束，验证对象为二阶系统仿真。本次没有添加用户禁止的速度/转矩/行程自动停机条件。

## 方法取舍与实际探索

1. **先确认内部动态能否改善。** 本次真实改变 V_BW 的 RAM 值，以相同多正弦输入、不同训练与验证频率测量响应；每次独立读回，未写 Flash。不能把寄存器数值直接代入模拟器作为已辨识带宽。V_BW 提高还增大静止速度报告噪声，必须一起评价。
2. **比较现有本地与分布式阻抗。** 模拟生产版 differential_torque、native、shared_reference 三条控制路径。shared_reference 的原生 Kp=2K，在 MIT Kp≤500 的协议中只能到 K≤250；native K500 可编码，能编码不代表稳定。
3. **因果位置误差提前补偿。** 离线原型只使用已经收到的同一采集时刻位置及其历史差分，形成带一阶滤波的误差变化率，再计算提前后的弹簧误差。扫描 60 组 K、D 和提前时间，没有找到稳定点。它只是低阶预测/相位补偿原型，不是上述论文 Smith、MPC 或无源控制器的复现。
4. **对端速度滤波与驱动源隔离。** 另扫描0.5、2、20 ms滤波常数，并以零 C 轴 P/D、保留实际 A/C 轴系的脉冲响应检查主动 C 伺服是否主导结论。速度滤波既影响噪声，也改变共同运动时的阻力与相位，不能仅按“越快越同步”调整。
5. **对延迟和模型误差保留不确定范围。** 单独考察更快主机路径、更快转矩响应、更短内部速度延迟，以及提高带宽后的条件模型。某个乐观模型能稳定 K500，只能说明该动态条件下存在候选区域；如果邻近模型失稳，就不能把那个点直接部署为通用解。
6. **无源控制与 MPC 的后续门槛。** 用实际端口能量约束控制，有机会保持稳定并减少漂移，但实际输出转矩、转矩观测延迟、执行器耗散和模型误差都要进入能量账本。当前主机估算 PD 转矩与滤波后的电机转矩报告都不等同于即时、校准后的机械端口力。只约束命令能量，不足以证明含内环延迟的物理装置无源。需要单独验证，并报告调节后的有效刚度及同步带宽。

本研究的判断标准是同样输入下的实际同步误差、收敛、速度覆盖、输出与记录质量。降低有效增益而让界面仍显示 K500，不算实现用户要求的高同步性能。

完整的276例仿真、44轮真机采集、较大力矩重复对照及最终运行配置见[可行性报告](high-stiffness-feasibility-20261110.md)。另有16例关闭摩擦和额外黏性助力的离线对照，仍未解决测试范围内的K500振荡。所有数量均为完成的研究采集/计算数量，不是高刚度性能通过数量。

## 低速周期波纹的补充检索与适用条件

后续独立B恒输入试验发现约720/840/960次每报告坐标圈的分量随速度移动，于是补查空间周期扰动与编码器误差方面的工作。原始Crossref/OpenAlex响应、取得时间及网页正文保存在`/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000/literature-spatial-ripple/`。这些检索不等于穷尽全部近期论文；真实测试结果见[K20–1000研究报告](k20-k1000-control-20261110.md)。

| 来源 | 已核实的内容 | 对本机的启示与限制 |
|---|---|---|
| Tsurumoto、Ohnishi，*High-Bandwidth Iterative Learning-Based Torque-Sensorless Ripple Decomposition and Feedforward Compensation for PMSMs*，IEEE/ASME TMECH，2026，[DOI](https://doi.org/10.1109/TMECH.2026.3680877) | Crossref题名、作者及2026年8月期次；OpenAlex给出2026-04-21日期及摘要。全文PDF请求返回HTTP418，未读到全文 | 摘要描述先在多种恒速条件下用高带宽迭代学习取得抑制信号，再分解与电流有关的角度映射和与电流无关的齿槽映射，最后前馈补偿，并报告实验。它支持跨速度辨识多个来源的方向，不能据此认定当前500 Hz主机、未知内部相位、报告转矩和编码器误差满足其条件，也未复现其算法或结果。 |
| *Computationally Efficient Methods for Cogging Torque Identification and Compensation in BLDC and PMSM Motors*，EDPE，2025，[DOI](https://doi.org/10.1109/EDPE66853.2025.11224072) | 核实元数据和摘要；检索另有同题DOI末尾11224213，OpenAlex将该查询归到11224072，保留这项索引差异；未读全文 | 摘要通过q轴电流和FFT构造角度转矩图，并在进入电流PI环前加入补偿；核实的验证是MATLAB/Simulink仿真。当前MIT接口没有开放这种固件内电流环注入位置，不能把其波纹降幅当作本机真机可达值。 |
| [ODrive anticogging官方文档](https://docs.odriverobotics.com/v/latest/guides/anticogging.html)，本次取得完整网页 | 阅读准备、双向多速度迭代标定、位置相关前馈和限制章节；这是另一款控制器的工程文档 | 明确要求稳定的速度环和跨重启不任意漂移的角度参考，提醒位置延迟／误差会使前馈降低稳定裕量。可借鉴标定与验证思路，不能把其参数或固件功能直接应用到DM电机。 |

本机首先需要区分输出运动与电机侧测量误差。0x50高分辨率`p_m`仍来自电机侧编码器，不能作为排除该编码器周期误差的独立证据；0x51`xout`是另一个输出侧读数，仍须核验它的带宽、时序和有效分辨率。已经尝试用首轮数据拟合固定角度位置误差表，并在后续不同速度／阻尼记录上保持幅值和相位不变；该预测没有通过。因此当前没有部署角度补偿，也没有把位置误差图直接当成转矩扰动图。

后续若建立空间前馈，需要同时处理角度相位的跨会话连续性、不同速度的动态相位、电流／负载依赖、正反向与释放、执行时延和量化，并在独立记录上验证。重复轨迹上学习得更平滑与任意人手运动下保持有效K及平稳性是不同结论。
