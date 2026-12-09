# A/C 重连、B 双面挡板：双边控制实测（2026-11-18）

A/C 机械相连，C 是自动加载轴；A/B 是双边控制轴。以下是同一上端附近的接近、加载和反向卸载。B 的另一侧挡板未进入本轮行程。没有独立接触力传感器，因此“达到挡板位置”指编码器几何见证，不能区分刚性面和硅胶面，也不等同于测得接触力。K 单位为 N·m/rad，表中的 K500/K1000 是静态名义值。

**结论：**九个指定 K 档的有限接触/释放真机试验均已有完整通过记录。最终带对称限力的方案在所测加载保持段，K20/K500/K1000 的 A/B 角差中位数分别为 9.155/0.763/0.763 mrad；本次数据未显示 K1000 相比 K500 带来进一步可分辨的中位数改善。优先把 K500 作为下一轮人工触感及动态同步的对照。它仍是实验参数，不是已验收的任意负载或高速工作模式。

## 最终候选：同一连续控制律的仿真与九档真机结果

`continuous_margin064_v1` 是本轮范围覆盖最完整的实验配置。它使用带低频记忆的对称弹簧，低误差时的静态斜率为指定 K；K≤300 时高频斜率为 35，K300–500 线性增加至 50，之后保持 50。τ 在 K≤500 时为 0.5 s，到 K1000 时线性增加至 1.5 s。公共弹簧力矩经 `0.64 tanh(F/0.64)` 后反号发送，本地原生阻尼和独立完整力矩 0.8 N·m 硬门不变。**它不是大位差下仍保持直线刚度 K 的理想弹簧。**

固定仿真起点、相同波形和原门限下，209 个 K、每点八个模型工况，1,672/1,672 完成并满足两窗六项指标。以下九档是**这一同一控制律**的真实完成记录；各档的转角和 C 波形均在该次运行前按当时真实起点另外筛查。RMS 为 A−B 相对位置 3–80 Hz RMS，PP 为去趋势峰峰值，单位 mrad。

| 静态 K | 实测编号 | GO 末 5 s RMS / PP | C 禁能后 5 s RMS / PP | 加载保持段绝对同步误差中位数（mrad） |
|---:|---:|---:|---:|---:|
| 20 | 002 | 0.113 / 0.972 | 0.115 / 0.770 | 9.155 |
| 50 | 005 | 0.061 / 0.712 | 0.103 / 0.775 | 7.248 |
| 75 | 004 | 0.071 / 0.800 | 0.023 / 0.381 | 3.243 |
| 100 | 004 | 0.072 / 0.795 | 0.106 / 0.737 | 5.722 |
| 200 | 005 | 0.061 / 0.676 | 0.024 / 0.695 | 1.144 |
| 300 | 007 | 0.116 / 1.067 | 0.066 / 0.398 | 0.381 |
| 500 | 006 | 0.107 / 0.867 | 0.079 / 0.702 | 0.763 |
| 750 | 003 | 0.065 / 0.850 | 0.036 / 0.387 | 0.381 |
| 1000 | 005 | 0.085 / 1.134 | 0.064 / 0.388 | 0.763 |

[九点非线性方案汇总、每档实际参数、原始 CAN 审计、两窗六项结果及终止记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/nine-point-margin-physical.json)。每档有一条完整审计通过，并非三次、双向、全速度域的重复性验收；中途拒绝或停机的试次另存。全表最差释放窗相对 RMS 约 0.115 mrad、最差 PP 约 0.775 mrad，低于对应原门限 0.5 和 3.0 mrad。加载保持段 K20 到 K500 的中位数从 9.155 降到 0.763 mrad，约 12 倍；两端点高 K 的中位数相同，约为两个位置编码单位。数据没有证明 K1000 在快速操作下比 K500 更同步。以下历史方案对照解释为什么选取这个候选。

最终非线性方案的 280,110 个真实 A/B 力矩请求也已按反馈到达顺序、同时间插值、滤波记忆和 tanh 力矩函数独立重算：最大绝对力矩差 0、前馈编码差异 0，实发增益比例均为 1。释放 5 s 内相对 20–200 Hz RMS 为 0.029–0.153 mrad。末 0.5 s 报告速度绝对值 95% 分位在各档均为 0.03663 rad/s。这些是本次慢速释放的额外检查，不代表 13.2 rad/s 的正式释放。[新控制律九档目标回放](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/nine-margin-target-replay.json) · [宽带与末半秒结果](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/nine-margin-broadband.json)。

![最终方案：九档真实同步误差、峰峰值及密集模型筛查](assets/ac-reconnected-20261117/nine-point-margin-hardware-and-dense.png)

## 线性整形方案：真机结果与失败边界

| 增益与试次 | 26 s 波形末 5 s：相对位置 3–80 Hz RMS / 去趋势峰峰值（mrad） | C 禁能、A/B 保持闭环后 5 s：同两项（mrad） | 协议 |
|---|---:|---:|---|
| K20，016 | 0.071 / 0.928 | 0.071 / 0.400 | 完成；独立原始帧审计通过 |
| K500，005 | 0.107 / 0.982 | 0.007 / 0.360 | 完成；独立原始帧审计通过 |
| K1000，002 | 0.082 / 1.817 | 0.062 / 0.778 | 完成；独立原始帧审计通过 |

相对位移等于 A、B 各自相对启动位置的转角差。振动使用固定共同采样网格（500 Hz，2500 点）、线性去趋势及原 Welch 设置（1000 点窗、500 点重叠）；仅比较完整窗口，无外推或补窗。分别检查 A、B 和相对 3–80 Hz RMS、相对最差连续 4 Hz 频带、25–38 Hz 和去趋势峰峰值。波形末 5 秒仍有加载变化，不能替代释放后 5 秒。上述数值来自编码器反馈，不能排除编码分辨率以下的振动或等同于人手的感受。

在每次 GO 后第 7–8 秒的加载保持段，读取控制器实际发布的 A/B 位置误差，每次各 50 个样本。绝对误差中位数：K20 **7.630 mrad**，K500 **0.381 mrad**，K1000 **0.381 mrad**。这个区间内两个高 K 设置都明显小于 K20；本组数据没有证明 K1000 比 K500 更同步。两个高 K 的中位数约等于一个位置编码步长。试次起点与接触状态并非完全相同，也没有独立标定的静态外载，不把这个比值当作刚度标定。

![K20 实测：各轴行程、B 到候选挡板的距离及同步误差](assets/ac-reconnected-20261117/real-k20-contact016.png)

K20／K500／K1000 三次成功记录的 C 中性 CAN 帧保持时间分别为 **100.99／102.68／101.62 ms**，随后是 C 禁能、A/B 保持闭环的完整五秒和两套独立证据链的三轴禁能两秒。三次试验均在 0.8 N·m、0.5 rad/s、0.05 rad 保护范围内。完整协议、加载和释放窗分别判定；一次成功不覆盖其它增益、速度、手握状态或另一面挡板。

K500、K1000 的旧保存审计各把一个采样判成了“提前撤力”：位置的 CAN 接收时刻分别在结束前 0.694／0.522 ms，但上层消息里的目标状态在驱动处理时已改变。修订审计只识别最后一个控制周期内的一帧，要求在途位置包仍是使能态、原始线上未提前出现中性或禁能帧；同时核对预定时刻后的唯一源 NEUTRAL 请求、匹配的成功回复、原始中性保持和实际禁能。原审计失败和修订判据都保留。K1000 首次试验在实际禁能尾丢失新鲜证据，与这个单帧判别是两个问题，首次试验仍不通过。

![K1000 实测：上端接近和反向卸载](assets/ac-reconnected-20261117/real-k20-contact-K1000-002.png)

下表把最关键的通过记录与未通过的早期记录分开，供复核数据量级（mrad）。

| K | 窗口 | A / B 的 3–80 Hz RMS | 相对最差 4 Hz 带 RMS | 相对 25–38 Hz RMS |
|---|---|---:|---:|---:|
| 20 | C 禁能后 5 s | 0.071 / 0.000 | 0.020 | 0.030 |
| 500 | C 禁能后 5 s | 0.000 / 0.007 | 0.002 | 0.003 |
| 1000 | C 禁能后 5 s | 0.057 / 0.029 | 0.017 | 0.025 |

0.000 表示该窗口编码器数值在所示精度内未测出变化，不表示物理运动严格为零。频谱数值与刚度标定分开；本工装仍没有独立反力或力矩传感器。

## 控制律与仿真

直接提高 K 和提高低频刚度是两种不同的控制律。当前高 K 候选使用
`K(s) = K_HF + (K_DC − K_HF)/(1 + τs)`。A/B 原生位置增益为 0、原生速度阻尼为 1，耦合阻尼为 0；本次候选不含 Maxwell 支路，也不使用摩擦补偿。K500 取 K_HF=50、τ=0.5 s；K1000 取 K_HF=50、τ=1.5 s。误差阶跃发生时，最初以约 50 的系数响应，随后在误差持续存在时趋向名义 K。这个设置以较慢的力建立过程换取了高增益下的可用性，不能用于声称快速操作等效刚度为 1000。

保持相同起点、C 波形、0.8 N·m 完整力矩门、0.5 rad/s 速度门及 0.05 rad 行程门，对直接弹簧进行 9×8 个 32 kHz 模型试次。八个工况是 A/C 惯量（原值/4 倍）、A/C 摩擦（原模型/零摩擦）及上端接触刚度（200/20000）的组合；它们不是八次实物重复。结果如下：

| 直接 K | 20 | 50 | 75 | 100 | 200 | 300 | 500 | 750 | 1000 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 全程完成 / 8 | 8 | 6 | 6 | 4 | 1 | 0 | 0 | 0 | 0 |

K500 的直接弹簧触发完整原生力矩估计或真实速度门，K1000 的八个案例均触发力矩门；这只否定该设置。在相同起点上加入频率整形，K500（50 / 0.5 s）与 K1000（50 / 1.5 s）各自八例均完整运行，并在两个窗口都满足六项波动指标。把 K500 换到另一个实际起点直接重放相同输入时，两个低摩擦高惯量案例越过行程门；保留加载峰值，把反向卸载峰从 +134 调为 +105 个力矩码，再按实测起点重设 C 位置参考，才恢复八例通过。每次实际增益运行前按当时的起点重新筛查。

一个九点范围调度的模型筛查也已完成：`K_HF=min(50,max(15,0.25K))`，`τ=max(0.5,0.5+(K−500)/500)`。在该起点所有 72 例均完成接触、卸载和停机；按两个窗口全部六项计算，K20/50/75/100 分别是 4/8、4/8、4/8、6/8，K200/300/500/750/1000 是 8/8。低 K 的失败保留，九点也不能替代连续范围或原规定的速度、重复数和长时验收。

另一次低增益对照在相同加载和起点下改变了本地阻尼。在 K50/75/100，将高频刚度固定为 35、τ=0.5 s、本地阻尼为 1，三档分别在八例中全部完成且通过两个窗口的六项指标；改变本地阻尼未能使 K20 的八例都通过。该筛查只是选取中间档实测参数；换起点可能改变结果，尤其是硬限位附近。见[低增益参数对照](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/low-gain-fix/SCORED.json)。

## 对照：九个指定增益的线性整形接触／释放记录

以下是每个增益选取的一次**完整通过**记录；前述失败试次均保留。每行都经过当前起点的八工况模型筛查、独立源/原始帧审计和两个固定窗口的六项数值检查。不同起点可能使用不同反坡幅度，不能把各行视为同初始条件下的受控参数辨识实验。

| 静态 K | 高频 K | τ (s) | GO 末 5 s 相对 RMS / PP (mrad) | C-off 5 s 相对 RMS / PP (mrad) | 加载保持段误差中位数 (mrad) |
|---:|---:|---:|---:|---:|---:|
| 20 | 20 | — | 0.071 / 0.928 | 0.071 / 0.400 | 7.630 |
| 50 | 35 | 0.5 | 0.122 / 1.068 | 0.024 / 0.383 | 8.202 |
| 75 | 35 | 0.5 | 0.078 / 1.008 | 0.026 / 0.385 | 6.104 |
| 100 | 35 | 0.5 | 0.069 / 0.977 | 0.083 / 0.763 | 3.433 |
| 200 | 35 | 0.5 | 0.099 / 1.294 | 0.085 / 0.767 | 0.763 |
| 300 | 35 | 0.5 | 0.100 / 1.002 | 0.010 / 0.729 | 0.381 |
| 500 | 50 | 0.5 | 0.107 / 0.982 | 0.007 / 0.360 | 0.381 |
| 750 | 50 | 1.0 | 0.111 / 0.793 | 0.033 / 0.375 | 0.381 |
| 1000 | 50 | 1.5 | 0.082 / 1.817 | 0.062 / 0.778 | 0.381 |

[九点机器可读汇总：逐点的实际参数、两个窗口的六项判定、使能/停机时序和原始证据入口](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/nine-point-physical.json)。两次退出时外层脚本观测到进程标识变化，保留其原错误；精确 PID 后来已确认不存在，独立停止证据另外核实。不用退场脚本或 HTTP 回应代替原始 CAN 禁能证明。

完成这项试验不等于验证了全部工况：它未覆盖双向规定低速平台、每档三次重复、动作速度最高 13.2 rad/s 的释放、301.24 s 连续运行、同一外载下的标定或人手确认。13.2 是**速度**，不是转角；本轮 0.05 rad 行程和 0.5 rad/s 速度保护不可直接用于这些协议。

## 中间增益实测进度

- **K50（高频 35，τ=0.5 s）**：[控制和监视流程均完成](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-shelfK50-contact26-001/result.json)，释放窗相对 RMS 0.095 mrad、峰峰值 0.789 mrad。由于 C GO 的起始边界沿用了 GO 前约 15.9 ms 的双边状态（gain_scale=0），[保存审计未通过](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/full-audit-K50-001/result/AUDIT.json)。不把这一轮标为原始帧完整通过。
- **K75（高频 35，τ=0.5 s）**：[实际记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-shelfK75-contact26-002/result.json)。完成 26 s 和 C 禁能；释放后约 3.61 s，独立监视器最后匹配的 C 禁能采样年龄达 21.03 ms，未满足原 20 ms 门，因此没有完整 5 s 评分。记录器同段原始 C 反馈最大间隔约 4.00 ms，不能代替监视器实时证据。
- **K100（高频 35，τ=0.5 s）**：[完整记录、原始审计与分窗口评分](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/mid-018-K100-trial/RESULT.json)通过。释放窗相对 RMS 0.083 mrad、峰峰值 0.763 mrad。
- **K200、K300**：不能用端点或一次九点仿真代替硬件结果。以 K100 试验后的新起点复核，在 K200 的两个低摩擦工况及缩小加载后 K300 的一个工况中，完整原生力矩预测仍触发保护。这些配置没有放行。[当前起点、缩小加载的逐例结果](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/range-anchor019-L125/RESULT.json)。

- **K750（高频 50，τ=1.0 s）**：[真机记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-shelfK750-contact26-001/result.json)。完成加载、中性保持和 C 禁能；释放后 4.18 s，监视器的原始禁能包年龄达到 20.12 ms，按原门限停机，不能给出完整的 5 s 释放评分。

以 K750 试验后的新起点复核 K200/K300，高频 25 降低了运动越限风险，但两档各只有 6/8 满足两个窗口的波动要求；高频 35 或 45 时，两档各 8/8；高频 60 或 75 又各有两个工况触发运动保护。取高频 35、τ=0.5 s、本地 D=1 的隔离节点完成 19 个控制回归和阶跃/保护检查、10 个通信端点检查。K200 [首轮真机](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-shelfK200-contact26-001/result.json)运行至 C GO 后 12.243 s；监视器使用的 C 原生位置样本年龄达到 20.053 ms，触发停机，尚无释放评分。见[模型原始结果和按工况六项评分](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/mid-020-varied/SCORED.json)。

K750 复测 002 已完整通过。新增的只读 RX 接收进程保留原始时间戳、载荷和原监视器判定；在禁能被动对照中逐包匹配 7,498 条记录，在本次运动/停机监护中交付了 63,702 条顺序完整的 IPC 记录并正常退出。不能由一次运行保证实时性，但本次双尾和独立审计均通过。释放窗相对 RMS **0.033 mrad**、峰峰值 **0.375 mrad**。[完整记录和原始证据](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/dispatch-750-002/RESULT.json) · [只读接收器原理](../tools/physical_rig/bilateral/raw_observer/README.md)。

K75 复测 003 也完整通过：首个模型波形有一例没有反向脱离，未选择实机；改回较强反坡后八例均通过，再执行单次真机。释放窗相对 RMS **0.026 mrad**、峰峰值 **0.385 mrad**。[完整协议与审计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/mid-025-K75-trial/RESULT.json)。

对能及时发出 C 禁能、但仍在释放阶段触发保护的试次，分别比对了同一时刻的原始 CAN 帧和监视器已处理的样本：K75/750/300/200 的四次中止中，监视器最后匹配的禁能样本分别已过 21.03/20.12/20.42/20.29 ms，独立记录器相同时段的 C 原始包最大间隔分别约为 4.0/3.9/4.0/3.4 ms。这个差别定位到“监视器没有及时使用新包”，不能单凭这些记录归因于特定中间件、内核或硬件。新的只读 RX 进程把回调从 Python 状态处理分开，保留原始时间戳、顺序及 20 ms 门；FIFO 断开、序号不连续或溢出均终止证明。没有增加超时，也没有将记录器事后数据作为准入依据。

## 所测的静态系数、快速动作与端口刚度

若对控制器施加恒定角差阶跃，线性参考的瞬时斜率从高频系数开始，按 `K_eff(t)=K_DC−(K_DC−K_HF)exp(−t/τ)` 收敛。K500 在约 1.10 s 后达到名义静态系数的 90%；K1000 约需 3.38 s。这是滤波参考的响应，不是人手按上去的实测反力。若目标是快动作中的同步，应同时看动态误差与释放振动，而不只看静态 K。

这一族的弹簧部分也不能直接援用无源弹簧的任意负载稳定保证。连续近似的角速度端阻抗为 `Z(s)=K(s)/s`，当 K_DC>K_HF 时，其有限非零频率实部是 `−(K_DC−K_HF)τ/[1+(ωτ)²]`。实际系统还有本地阻尼、采样、驱动速度环、齿隙、摩擦与限位；这个负实部只是否定“仅凭滤波弹簧本身即可证明无条件无源”的论证，不等同于该工装实际失稳。[采样/时延与无源性文献和适用条件](high-stiffness-research-20261116.md)。

原始静态端口刚度验收还需要已知的持续外部反力和独立校准的位移。当前记录的电机力矩和编码器只能说明本工装中观察到的运动与对齐。当前 C26 的 0.05 rad 行程限值也无法容纳原规定的双向匀速平台：即使仅按 4.5 s 的评分内段，0.1、0.3、0.6 rad/s 分别要经过 0.45、1.35、2.70 rad。不能用这里 26 s 波形的时长替代这些平台，也不能把一圈附近的挡板当高速制动器。

## 从已有证据能否推出整个 K 区间都平稳？

不能。实际通过记录覆盖九个离散增益的一种局部运动；每种设定都保留独立记录，未证明不同初始角差、摩擦状态、未建模的负载或采样延迟下都成立。慢分量在目标对齐时不会消除所有动态误差；高增益带来的缩小角差和触觉振动是两个指标。

另以同一组位置、同一波形重新计算严格相邻 K 的 32 kHz 模型：本轮低 K 反例的谱内 RMS、4 Hz 窄带 RMS 与 25–38 Hz 均在门内，失败集中在 **GO+[21,26) 的 3 mrad 去趋势峰峰值**。例如 K20/J1/零摩擦/上端200 工况为 **3.337 mrad**；同一案例 C-off+[0,5) 的峰峰值仅 **0.763 mrad**。独立降低反坡峰到 +96 码未能让 K20 的所有工况通过。这个位置和波形依赖不能通过删除低摩擦工况或改评分窗消除；也不是声称实际手柄在 K20 一定振荡。

密扫完成：同一初始状态、同一个 26 s 波形，206 个 K 点 × 8 个机械工况，**1,648 例**；最大相邻步长 5，另外包括端点及分段转折点的近邻。高频系数在 K≤35 时等于 K、K=35–300 时为 35、K=300–500 时从 35 线性增加到 50、K≥500 时为 50。τ 在 K≤500 时为 0.5 s，随后线性增加至 K1000 的 1.5 s。**1,646 例完成运动协议，1,636 例同时满足几何见证及两个窗口的六项指标。** K20/21/22 分别有 4/4/2 例只在波形末段峰峰值上失败；另外 K595（J1、零摩擦、硬端）与 K930（J1、零摩擦、较软端）各有一个工况触发发送前原生力矩门。其余采样点八例全过。有限采样不证明两个点之间不存在别的失败。

K595 原 τ=0.69 s 和 K930 原 τ=1.36 s。单点反事实对照：前者改为 0.64 或 0.72 s、后者改为 1.34 或 1.39 s，分别均可达到 8/8；这说明它们是对调度敏感的失败，不能直接把两个孤立修补点当作连续鲁棒解。[密扫输入、工况与逐项结果](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/dense-fixed-origin/RESULT.json) · [K595 时间常数对照](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/K595-tau-ablation-v2/RESULT.json) · [K930 时间常数对照](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/K930-tau-ablation/RESULT.json)。

![九点实机同步与振动、密集仿真失效点](assets/ac-reconnected-20261117/nine-point-hardware-and-dense.png)

九个通过试次另做了目标值回放。从控制器实际接收顺序、原始反馈计数、共同时间插值、移动公共参考和弹簧滤波状态重建 A/B 两侧控制力矩；九次共 **140,032 对、280,064 个目标**，与发布记录的力矩最大绝对差为 0、前馈编码差异为 0。回放使用实发目标的原生 D 值作为当时的增益比例；这批完整 ACTIVE 目标的比例均为 1，未把这一比例当作独立估计。该结果验证了数字控制计算与实发命令的关系，不是静态端口刚度测量。[逐档回放结果及源代码索引](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/nine-target-replay.json)。

对连续参数另有一个**仅限约化模型**的解析检查：若两轴相同、本地 D=1，电机力矩环是时间常数 Tm 的一阶环节，忽略延迟、采样、挡板和间隙，则差分运动的四阶特征式系数（从最高阶到常数项）为 `J·Tm·τ, J·(Tm+τ), J+D·τ, D+2·K_HF·τ, 2·K`。在 J∈[0.0029, 0.013]、Tm∈[0.002, 0.0034] s 的区间里，用精确分数对 980 个单位增益区间做 Routh–Hurwitz 下界：旧调度 Δ₂/J≥0.16577、Δ₃/J≥4.3925；新候选分别 ≥0.16577、≥4.9226。它保证该理想差分模型在连续区间内局部稳定，**不能**外推为真实三轴系统的保证。[约化模型假设、系数、边界及脚本](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/reduced-mode-continuous-bound.json)。

为改进低 K，用相同力矩输入在模型中尝试 **K_DC=20、K_HF=35**，即低频保留柔顺、快速误差受更强约束（与高 K 降低高频刚度的方向相反）。该点八工况两窗口全部通过，最差 GO 峰峰值降到 2.544 mrad；[低 K 实验对照](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/low-passive-lead/SCORED.json)。扩展连续候选采用 K≤300 时 K_HF=35，并对 K595、930 周围的 τ 作局部连续调整。在 221 个 K、1,768 个工况中 **1,766 通过**；没有低 K 峰峰值失败，但 K925、K929 各一例触发原生力矩门。把两处调度改成局部单调的平段加斜坡，在 360 个邻域工况中通过 359 个，余下 K925 的低摩擦工况仍失败。低 K 改动未经真机复核；不能把它的模型通过写进九点真机参数表。[第二次完整密扫](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/dense-refined/RESULT.json) · [单调过渡邻域对照](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/dense-flat-neighborhoods/RESULT.json)。

连续候选的数字滤波器另以 500 Hz、0.0002 rad 恒定误差验证 K20–1000 每 0.5 一个点，1,961 个静态系数在 20 个时间常数后的最大绝对误差 **0.00000196 N·m/rad**。[C++ 编译与实际输出](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/dc-gain-run.json)。这是软件系数验证，仍不能代替物理反力标定。对九点真实释放窗另算 20–200 Hz，A−B RMS 范围约 **0.010–0.123 mrad**；保存 80–200 Hz 子带、峰频和一秒滑窗，未以低频状态话题代替 500 Hz 编码器。[宽带频谱及末 0.5 s 静止检查](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/nine-broadband.json)。

复查了原速度协议的**位移**，不是把速度数值误当转角：根据冻结的轨迹生成器，13.2 rad/s 的正式释放在撤力之前就需 **13.728 rad**，原 301.24 s 多速度长程的一条最长单向腿需 **19.476 rad**，而 B 两挡面之间的整个测量跨度约 **5.687 rad**。即使忽略减速、惯性和安全余量，二者也无法在此挡板范围内让 B 同步跟踪。改成提前反向、停在挡板上或绕回编码器角度，测的是另一份协议，不能作为其验收。0.3/1.5/6 rad/s 的原释放仅准备段也分别需 0.2175/1.0875/4.800 rad，本轮 0.05 rad 有界试验不覆盖。[直接由两份轨迹生成器算出的可行性记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/protocol-geometric-feasibility.json)。

再测试了一个不同的模型候选：K_HF 在 K≤300 时固定为 35，之后线性过渡到 50；τ 从 K500 的 0.5 s 线性增加到 K1000 的 1.5 s，不对个别 K 补丁。A/B 两侧的公共弹簧力矩在同一个位置经过奇对称函数 `F_limited=0.64·tanh(F_nominal/0.64)` 后反号发送，本地原生阻尼不变，完整 P+D+FF 的 0.8 N·m 硬门仍独立生效。在同一已选几何与输入下，**209 个增益 × 8 工况，1,672/1,672 全部通过**运动门、接触/脱离、两窗六指标。这个候选在零误差附近保留相同静态斜率，但大位差的力矩/误差比会下降，不能把它叫作任意载荷下的理想 K1000。将该函数单独作用在原真机记录的同一批请求上，K500 和 K1000 的弹簧请求峰值将分别减少 0.012 和 0.019 N·m；这不是改用限力后真实闭环轨迹的预测。新非线性候选的密扫并非之前九点线性候选的真机实测；后文单列新非线性候选的实机结果，不能拼成“同一个控制器已全范围通过”的结论。[完整密扫](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/dense-torque-margin/RESULT.json) · [相同运动下的请求力矩折减](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/margin-counterfactual.json)。

首个平滑限力 K1000 硬件尝试在 C GO 之前正确停止：在原 50 ms 准备窗内，C ARM 后有效 A80 相对所测起点偏移约 −0.529 至 −0.567 mrad，超过原 0.3815 mrad 容差；C 计划没有启动。已保留父程序与监视器独立终止、三轴新鲜禁能记录，没有把它计为运动试验通过。[首次准备记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-shelfK1000-contact26-003/result.json)。这说明即使模型全过，启动预载也必须在真实现场再核实。

作为负对照，005 之前还试了将 C 启动位置参考就近对准当时的 C80，不作原先的负向预载。该设置通过八例模型后上机，但在 [004 准备记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-shelfK1000-contact26-004/result.json)中，A80 在 ARM 后首个有效包已正向偏移 0.606 mrad，之后达到 0.983 mrad，C80 则在约 −0.15 mrad 内；A 的变化方向与前一轮相反。双方仍没有放宽进入位置容差或虚构 C START。它支持“启动预载影响位置”的解释，不足以单独识别 A/C 间隙相位或操作人员的作用。

选择中间预载后，K1000 **005** 真实完成 26 s 波形，原始中性保持 102.10 ms，C 禁能后 A/B 闭环观察 5.00064 s，双尾与独立原始帧审计通过。释放窗相对 RMS **0.0636 mrad**、峰峰值 **0.388 mrad**。加载保持 7–8 s 角差中位数为 0.763 mrad。C 报告力矩峰值 0.750 N·m、完整 P+D+FF 估计峰值 0.728 N·m，仍低于 0.8 门但余量小；不能直接提升输入力矩。不同初始接触位置/预载使这次与线性 K1000 的峰峰值不能作单变量因果比较。[新 K1000 完整试次、原始审计与分窗评分](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/mid-033-K1000-actual/RESULT.json)。

在同一新控制律下，K500 **006** 也完成并通过原始审计：中性 CAN 帧保持 100.99 ms，释放窗相对 RMS **0.0787 mrad**、峰峰值 **0.702 mrad**，加载保持段角差中位数 0.763 mrad。当前候选真实达到的是各自这条低速有限轨迹的稳定性，未证明消除了人手硬接触释放时的振感，也不能仅凭 005/006 数值选择控制律。[新 K500 完整记录与评分](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/mid-034-K500-trial/RESULT.json)。

新非线性方案的低端 **K20（高频 35）002** 也已真实完成并通过原始审计：加载末段相对 RMS/峰峰值 **0.113/0.972 mrad**，释放后五秒 **0.115/0.770 mrad**。这与前表高频等于 20 的直接 K20 试次是不同实现，不能替换前表的结果。[候选低端真机及分窗证据](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/mid-035-K20-trial/RESULT.json) · [可复现的独立非线性研究配置补丁](../tools/physical_rig/bilateral/shelf_profiles/continuous-margin-profiles.patch)。

为核实新 profile 在实机真正在用，单独记录了控制节点 ELF、每个 ROS 读回参数和原生预发布门。起始 K50 003 的 A 启动请求超时（记录器有成功回复，无使能）；后继只为新 profile 将 A/B 回复接收改为 BE256，请求、原生阈值、源/请求匹配和丢失回复时的拒绝策略不变。K50 004 是禁能发现超时，仍不算通过；005 在只做发现的生产者可先建立读者、完整 READY 后才准许发送 PROBE 的时序下完成，释放窗相对 RMS/峰峰值 **0.103/0.775 mrad**。[完整 K50 复测](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/dispatch-50-005/RESULT.json)。新 ELF 使用原物理域的加载器在隔离域跑完 31 项控制/保护用例和 3 项端点检查；更早一次使用不受支持的私域号被测试夹具直接拒绝，没有碰设备。

在 K100 的第一次非线性完整加载中，监视器在结束后约 0.620 ms 先看到不可直接判定的最后一帧，届时请求与 ACK 两条回调均尚未到达，原规则拒绝本轮。依据[原始记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-shelfK100-contact26-002/monitor-result.json)，最后的 C 位置在终点前 0.903 ms 已由 CAN 采集，上层消息却在终点后生成。修订把这一种“末周期单帧 + 已有有效序列 + 返回序列0 + 回调已经跨过终点”的情况标为待证；最多 4 ms，必须收齐正确来源、准确请求号、实际结束后的 NEUTRAL 和成功 ACK 才可结案。待证期间速度、力矩、原始 CAN、新鲜度和其他 STOP 仍然有效，不开放早退力或 FD；证据不全则 STOP。这不改变原 K100 已通过的线性试次。

K75 的同一限力控制律也已完整通过：[004 真机复测](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/mid-037-K75-trial/RESULT.json)释放后相对 RMS **0.023 mrad**、峰峰值 **0.381 mrad**。另一次非线性 K100 试验在 C GO 后约 1.42 ms 报告“ACTIVE 时无目标”并停机；未完成波形，不能计为该候选的 K100 释放通过。复核还发现判断式此前仅检查 `receive_time < GO+26`，未显式检查区间的左端。后继严格限定 `GO ≤ receive_time < GO+26`，回调在 GO 后才到达也不能把 GO 之前的位置信息当成波形内采样；真正落在波形内的丢目标仍按原条件停止。

作为通信边界对照，非线性 K200 004 在 C GO 后约 7.43 s 因 **parent** 的 C80 年龄 20.17 ms 停止；非线性 K300 006 完成约 25.99 s 后因 **monitor** 的 C80 年龄 21.36 ms 停止。两次仓储数据中有更新的原生观察，但不能补写实时许可。父程序和监视器分别自适应地增加接近期限时的真实接收轮询，不增加 20 ms 时限。旧 K200 003/K300 005 的线性完整结果仍保留，不能代替新 profile 的验收。

非线性 K750 003 经带真实采样期限的 A/C 原生观测队列调度后，加载、完整五秒释放、两份两秒禁能尾和独立审计均通过；相对 RMS/峰峰值 **0.036/0.387 mrad**。[完整试次与原始证据](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/mid-042-K750-trial/RESULT.json)。

在 K100 的另一当前起点，原反坡 +105 码使两个原摩擦分支未脱离；+134 码又使四个零摩擦分支越过行程门。选取两者之间的 **+116 码** 后，先对 K100/200/300 三个静态增益分别跑八个模型工况，24 例全部通过。非线性 K100 004 真机相对 RMS/峰峰值：波形末段 **0.072/0.795 mrad**，释放五秒 **0.106/0.737 mrad**，独立审计通过。[实测与审计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/dispatch-100-004/RESULT.json) · [波形对照](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/mid-r116-043/SCORED.json)。

非线性 K200 005 使用该输入家族并在自己的实测起点重新通过八工况模型筛查。实际完成、父/监视器独立停机和原始审计均通过；五秒释放相对 RMS/峰峰值为 **0.024/0.695 mrad**。[完整 K200 试次](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/mid-044-K200-trial/RESULT.json)。

## 证据入口

- [研究控制代码的可复现补丁、适用基线及逐文件散列](../tools/physical_rig/bilateral/shelf_profiles/README.md)（已在一份新的临时基线副本上应用，结果与测试源码 SHA256 一致）。

- [K20 完整实际记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-ordinaryK20-contact26-016/result.json) · [独立 RAW 审计](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/full-audit-016/result/AUDIT.json) · [释放窗口数值](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/016-coff-metrics.json)
- [K500，005 完整真机记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-shelfK500-contact26-005/result.json) · [完整原始帧审计与末帧边界](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/full-audit-K500-005/result-transition/AUDIT.json) · [释放评分](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/K500-005-off.json)
- [K1000，002 完整真机记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-shelfK1000-contact26-002/result.json) · [完整原始帧审计与末帧边界](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/full-audit-K1000-002/result-transition-source-clock/AUDIT.json) · [释放评分](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/K1000-002-off.json)
- [K500，001 监视器与终止原因](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-shelfK500-contact26-001/monitor-result.json) · [加载末段实测](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/high500a-go.json)。第二次试验在约 21.55 s 时，监视器所用的 C 原生位置样本年龄达到 20.096 ms；独立记录器已收到较新的同通道样本。原 20 ms 门保持。
- [K1000，001 监视器](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/hardware/AB-shelfK1000-contact26-001/monitor-result.json) · [独立审计（未过）](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/full-audit-K1000-001/result/AUDIT.json) · [完整释放窗](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/K1000-001-off.json)
- [直接 K 筛查](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/gain-sweep/RESULT.json) · [K500 六项评分](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/shaped-sweep/SCORED.json) · [K1000 过渡时间对照](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/rate-screen-v2/SCORED.json) · [九点范围评分](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/range-policy-1/SCORED.json)
- [研究节点源码及原有配置回归](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/shelf-research-node-build001/RESULT.json) · [两个高 K 的隔离阶跃与超力矩保护](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/shelf2.json)

K200 003、K300 005 后续完整通过，指标见上表；各自先前的未通过记录不回溯改判。

这批试验没有识别两种挡板材料的力学参数，没有覆盖所有速度/方向或 301.24 s 长试，也不是生产控制器的默认配置。初次 K1000 的实际释放测量不替代停机尾的连续性要求。
