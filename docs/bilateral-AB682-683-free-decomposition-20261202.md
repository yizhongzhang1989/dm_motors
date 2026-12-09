# AB682/683：空载指令分解与单一跟随增益候选

**失败空载窗口实际使用的是增益40的从臂跟随器，K1000接触弹簧在这些窗口已取消。** 本轮独立重现两次记录中全部19,649对完整自由区指令，B前馈最大误差小于1.5×10⁻¹⁶，速度请求及编码努力也与原重放一致。当前1318三轴失能，本轮没有硬件调用或构建。

在原23–25.5秒评分窗口的2,499对控制请求中，接触权重全部为0，静止卸载倍率全部为1。A始终只有0.1残余阻尼、零速度及零前馈请求。B使用饱和幅值0.64N·m、增益40的位置弹簧，叠加原8ms主臂速度参考、原生阻尼2.2、30ms自身速度阻尼、超前制动及编解码补偿，最后经过原努力限幅。因此改变K1000记忆项或关闭静止卸载没有直接依据。

| 原记录 | AB682 | AB683 |
|---|---:|---:|
| 原跟随结果，保持不变 | 23/25，92% | 20/25，80% |
| B相对原始A/B起点的平均滞后 | 2.947mrad | 2.418mrad |
| 自由位置弹簧平均贡献 | −0.1164N·m | −0.0957N·m |
| 原努力限幅介入 | 4/1250对 | 0/1249对 |
| C与A的100ms位移相关系数 | 0.9916 | 0.9912 |

C计划每100ms前进约3.052–3.433mrad，实际C却约为0.742–6.846mrad，并与A的停走高度相关。相关性不能唯一证明摩擦或机械故障，但说明输入的间歇运动确实存在。主臂停顿仍是有效的使用情形，B需要跟随它；不能要求操作员始终匀速来消除失败。A电机的低请求努力也不等于已校准的整套机械轻松性。

![空载输入、位置滞后与控制项](figures/AB682-683-free-decomposition.png)

## 下一项具体修改

选定唯一候选：**自由区B位置增益40→80**，其余控制项、C加载增益164、几何和验收门槛保持。公式仍为`(1−接触权重) × 静止卸载倍率 × 0.64 × tanh(Kfree × 位置误差 / 0.64)`。若所需静态作用力不变，相同饱和弹簧力对应的误差减半；这只是公式性质，实际动态响应必须验证。

候选在计算前登记，没有扫描其他增益。保存反馈上的全部19,649对自由区指令均能通过原0.64N·m预算及一格编码余量。AB682/683评分窗分别改变1247/1250、1249/1249对B编码，平均前馈变化约−0.1074/−0.0897N·m；限幅分别介入9、0对。这证明候选实际影响目标机制，不能证明新的运动会通过。

候选也改变撤力初段：26.12–31秒的各2440对记录中，81/78对B编码改变，最大前馈差约0.1002N·m。静止卸载保留，但仍须重新取得完整两起点5秒撤力证据。先完成候选源码和参数校验，证明A各阶段及完全接触分支逐字节不变，并验证两面过渡区、原生努力和全部实际请求；通过后才允许一次有限AB684验证。原32ms参考和1287自身阻尼候选的失败保留，不在此重新晋级。

整套使用资格仍未完成，旧92%/80%结果不重评分。[最新实机结果](bilateral-AB683-release-proof-and-following-20261202.md) · [完整目标边界](bilateral-goal-and-workflow-review-20261202.md) · [唯一当前状态](bilateral-current-status.json)

[独立指令分解](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session1319-following-decomposition001/DECOMPOSITION001.json) · [输入与跟随分离观察](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session1319-following-decomposition001/INPUT-SEPARATION001.json) · [唯一增益对照](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session1319-following-decomposition001/GAIN80-SENSITIVITY001.json) · [具体实现及不变量](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session1319-following-decomposition001/SELECTED-IMPLEMENTATION001.json)
