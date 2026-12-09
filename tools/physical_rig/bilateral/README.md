# 三轴双边力控工具

当前有限操作入口见[操作说明](../../../docs/bilateral-current-operating-scope-v7-20261208.md)和[验收核查](../../../docs/bilateral-observer-and-final-scope-audit-20261208.md)。`current_direct_operation.py` 提供 prepare/check/start/status/stop；`inspect_current_runtime.py` 只读检查本机实际身份及禁能状态。本机运行状态和冻结产物不包含在通用源码交付中，不能在新检出中凭历史报告启动硬件。

下面记录可复用的早期自动加载工具及其独立验证范围。它们会主动使用C轴，当前直接主臂入口则保持C禁能。历史试验的计数和下一步不构成当前动作准入。

`run_trial.py` 用 C/id3 驱动与其反向直连的 A/id1，B/id2 通过所选双向耦合或A→B单向模式跟随。每次运行一轮有限往返、C 中性释放或连续变速试验，保存观测，并在预定结束或主动 STOP 时停止三轴；异常时撤销本试验输出，保留使能状态。默认只输出计划；只有显式 `--execute` 才连接 ROS、设置本轮耦合模式与补偿开关并使能。

这是从 2026-11-05 现场 V4 试验程序整理的可复用入口。**原双向`bilateral`版本已完成独立构建、离线及fake检查，并在所选B100/C40台架配置下通过短轮、释放、统一冷启动后的试跑和正式302.04 s连续变速实测；软件与交付的证据作用域见[阶段报告](../../../docs/experiment-history.md#three-motor-bilateral-baseline-2026-11-05)。** 新增单向模式的验证范围见下文，不能沿用V16验收。工具不自动发现接法、不启动设备、不设零、不保存 Flash，也不执行物理移位。C/A 接法、方向和起点需事先核对；本目录不包含现场使用的独立停车/移位程序。

## 文件与分工

| 文件 | 作用 |
| --- | --- |
| `run_trial.py` | 前置核验、操作会话、守卫心跳、有限试验、三停与耦合/补偿参数恢复 |
| `native_stream/stream.cpp` | 独立 C++ 进程，500 Hz 向 C 发送 MIT 轨迹，P/D默认20/0.6；不使能 |
| `stop_guard.py` | 独立撤销/停止守卫；不使能、不发送运动目标、不改参数 |
| `record_only.py` | 独立只读记录器；不创建硬件发布者或服务客户端 |
| `score_release.py` | 仅离线审核完整释放记录，以实际 C 中性 CAN 帧为观察起点 |
| `compare_coupling.py` | 离线比较单向/双向完整短轮；按独立轮次统计C驱动力矩 |
| `test_offline.py` | 不加载 ROS 的 CLI、输出保护及守卫边界检查 |

固定 namespace 为 `/motor_1`、`/motor_2`、`/motor_3`、`/bilateral_control`、`/can/main`。仅支持目前已确认的同型号、A/C 同轴反向 1:1 接法，不能通过只修改 CLI 来支持别的机构。`bilateral_friction`/`bilateral_no_friction`分别开启/关闭两轴补偿，均保持双向耦合；`unilateral_friction`保持两轴补偿、改为A→B单向跟随；`passive`仅使能C、A/B失能。

共同速度研究滤波开启时，必须同时显式传入
`--common-velocity-high-frequency-ratio 0.6153846153846154`
和 `--common-velocity-transition-time 0.08`。工具通过控制器 `GetParameters`
独立读回固定参数，在 A/B START 与 C ENABLE 前核对，并保存请求值、原始/有效配置及
`common_velocity_response` 结果字段；不会写入这两个参数。省略两项只允许未开启滤波的控制器，
也兼容没有这两个参数的历史版本；缺一项、部分读回或启用值不匹配均拒绝开始。
该候选保持原生 D 和弹簧参数，但改变共同运动的瞬态阻抗，不能只凭静态 K 或安静的释放尾段
认定低速平滑；应保留同速基线、波动谱和完整释放记录。

## 环境与独立构建

首次部署先按[教程第8.1节](../../../docs/bilateral-control-tutorial.md#simulation)从当前源码完整构建工作区，再选择该次构建的实际安装前缀。已有设备进程时，该前缀必须与正在运行的驱动和控制器对应；不能仅因仓库存在`install/`就将其当作已验收产物。所有辅助进程继承当前环境，必须使用与设备一致的 `ROS_DOMAIN_ID`、RMW 和接口版本。工具不读取某个固定 PID 的环境，也不覆盖你的 ROS 域。

下面的安装前缀是占位符，替换为上述工作区构建的真实输出路径。在仓库根目录构建发送器，发送器构建目录和试验输出放在仓库外：

```bash
dm_install_prefix="/absolute/path/to/this-build/install"
source /opt/ros/humble/setup.bash
source "$dm_install_prefix/setup.bash"
rig_build="$HOME/.ros/dm_motor_bilateral_control/rig-stream-build"
cmake -S tools/physical_rig/bilateral/native_stream -B "$rig_build" \
  -DCMAKE_BUILD_TYPE=Release
cmake --build "$rig_build" --parallel 2
"$rig_build/rig_stream" --build-info
```

CMake 需要当前环境中的 `ament_cmake`、`rclcpp` 和已生成的 `dm_motor_interfaces`。`--build-info` 在 ROS 初始化之前返回源文件/CMake 哈希、编译器和构建类型。主程序要求显式 `--stream-binary`，执行前核对这些嵌入哈希与本目录源文件一致；旧实验二进制没有该接口，不能直接代用。还会记录可执行文件 SHA256，并在真正启动发送器前重新检查文件未变。

这些记录证明所选文件及构建输入身份，不代替对编译器、ROS 依赖和已运行电机驱动的版本核验。不要在试验过程中重新构建或替换正在使用的文件。

## 准备与计划

真实 CAN、三台驱动和差模双边控制器必须已经准备、全部停止。可使用[显式三轴物理配置](../../../config/bilateral_physical_rig.md)按其完整冷启动流程准备；已有实例时不要叠加启动。

本入口要求差模模式、控制器 500 Hz、每次 START 核验 A/B V_BW、真实新鲜反馈、相同原生映射，且 C 的主机保护和 watchdog 覆盖本轮边界。`--bilateral-bandwidth` 默认100；研究配置可显式要求其他带宽，但实际控制器要求值和两轴寄存器读回必须一致。该参数不写寄存器。

高刚度研究另提供两个有限协议，均不计入原有正式速度/释放验收：

- `stiffness_probe`：1秒的小幅往返，速度不超过0.3 rad/s，最大C参考位移为速度乘0.2秒。微小输入可能落在机械间隙内，平稳不能说明有效运动时稳定。
- `torque_probe`：仅用于双边控制、C原生P/D均为0；`--driver-torque-amplitude` 为(0,1.2] Nm。C在0.5–0.9秒和2.0–2.4秒输出正、负平滑力矩脉冲，之后完整观察5.05秒，再执行预定STOP。未使用的位置/速度字段为0，实际编码器坐标、软件零点和机械起点保持原样。它不规定实际运动速度，不能当作规定速度的释放验收。

显式 `--startup-position-window` 只用于研究启动：用100ms内的新鲜位置样本判断静止，再等待瞬时原始速度满足原START条件。位置窗口要求至少40个严格递增采集时间样本、跨度至少90ms、位置范围不超过两个编码步长、OLS速度绝对值小于0.01 rad/s。原控制器的静止检查、总启动时限和不明结果不重试规则保持有效；该选项不改变运行性能评分。

控制器可通过只读启动参数选择弹簧频率响应：`spring_high_frequency_ratio`默认1（关闭），`spring_transition_time`默认0.04秒。启用时使用 `H(s)=r+(1-r)/(1+τs)`，保持稳态刚度K，高频刚度趋于rK，不能将其描述为全频段均为K。它只支持同步位置反馈的双向差模路径，状态消息会明确显示比例和时间常数。采集时必须用同名连字符参数显式要求该设置，例如 `--spring-high-frequency-ratio .375 --spring-transition-time .04`；入口只读核对，值不一致拒绝开始，不会代替用户改控制器。默认采集要求关闭此功能，旧控制器没有这两项参数时只接受关闭状态。该功能不改变速度、释放、数据质量或饱和评分标准。

`--pair-pulse-torque` 可在`sweep`或`stiffness_probe`中加入已声明的B轴正负力矩脉冲。监督器仅接受对应轴、幅值、唯一扰动ID和时段；这些记录同样排除在正式速度验收之外。高刚度研究及全部失败样本见[可行性报告](../../../docs/high-stiffness-feasibility-20261110.md)。

后续[K200整形验证](../../../docs/shaped-stiffness-200-20261110.md)已完成340例仿真、301.24秒真机长测及七轮释放。当前台架profile使用静态K200、高频极限75；采集须显式传 `--spring-high-frequency-ratio 0.375 --spring-transition-time 0.04`，不能使用默认未整形请求冒充相同配置。

`--driver-bandwidth` 默认100 Hz，必须为可编码的正有限 float32 数且小于500。使能前会在三轴停止时只读C寄存器32（V_BW）：先取得唯一 operation ID，再通过 `OPERATION_RESULT` 轮询，只有 `CONFIRMED`、地址32且解码值与要求一致才通过。排队回复和PENDING不算读回确认。当前驱动不在结果中回填operation_id，结果关联依赖TopicEndpoint对本次client/request的匹配；请求的operation ID及原始回复一并记录。该步骤不写寄存器，值不符时拒绝ENABLE。

当前[显式物理profile](../../../config/bilateral_physical_rig.md)将C启动RAM速度带宽设为40 Hz，A/B为100 Hz，并已通过统一冷启动读回核验；驱动通用默认仍是0（不修改RAM）。本工具的`--driver-bandwidth 40`只要求读回40，不负责把设备从100改成40。使用该profile时须显式传40；使用其他配置时仍需核对实际带宽。改变C带宽后要重新评价运动记录。

非`passive`轮次在START前、控制器停止且两轴新鲜失能时，如需改变配置，通过一次原子参数请求设置`coupling_mode`与`friction_compensation_enabled`，读回保存为`effective_configuration`。结束后三轴STOP确认，再原子恢复改变过的参数并核对完整配置读回；恢复失败时本轮不能成功。`configuration`保留轮前原值，不能用它代替本轮effective值。实际控制器 `config_file`、`system_parameters_file` 及其内容、哈希由运行参数读取，不能把仓库默认文件的哈希冒充当前加载文件。

快照同时记录 `extra_viscous_a/b` 和 `extra_viscous_velocity_limit`。默认保留这些值；
显式 `--extra-viscous-a` 可覆盖本轮A轴黏性助力，`--friction-fraction` 可在启用助力的条件下
覆盖标定摩擦助力系数（0–1），B轴额外黏性助力仍独立保留。两者都在停止后恢复原值。
恢复前会等待父程序与守卫停止请求完成，并取得新的三轴失能反馈；新鲜STOPPING状态由
控制器完成自身确认，两个监护程序不会反复重启其STOP周期。守卫取得停止证明后不再补发STOP。
评分器还核对 ACTIVE 记录中唯一的 `controller_source`，自动配对只接受同一个控制器进程。
即使刚度、阻尼相同，重启部署后的新算法也不会与旧实例混为同条件实验；跨重启比较需单独审阅实现版本。

下面只是 0.6 rad/s 的计划示例，不保证任意起点下都能执行。输出的父目录要存在，最终输出目录必须不存在：

```bash
rig_output_parent="$HOME/.ros/dm_motor_bilateral_control/physical-rig"
mkdir -p "$rig_output_parent"
python3 tools/physical_rig/bilateral/run_trial.py \
  --stream-binary "$rig_build/rig_stream" \
  --condition bilateral_no_friction --driver-bandwidth 100 \
  --driver-kp 20 --driver-kd 0.6 \
  --speed 0.6 \
  --output "$rig_output_parent/trial-06-off-001"
```

计划模式不导入 ROS、不运行发送器、不创建输出目录。它验证数值和几何边界；在线起点、设备身份、反馈、保护和实际带宽由执行阶段进一步检查。正式执行时，在同一条已核对的命令后增加 `--execute`。切换为 `bilateral_friction` 可完成相同轨迹的有补偿对照；每轮使用新的输出目录，并先检查上一轮三轴停止确认和参数恢复结果。

`--driver-kp`默认20，范围为`0 ≤ kp ≤500`；`--driver-kd`默认0.6，范围为`0 ≤ kd ≤5`。Python入口和C++发送器都检查有限数及原生协议范围。这两项仅改变台架驱动轴C的原生MIT增益，A/B双边刚度、阻尼、补偿及轨迹时程保持不变；例如C40 Hz、P10/D0.6是台架条件对照，不构成A/B减阻优化的结论。命令JSONL、发送器结果和主结果保存所选值，实际CAN量化结果仍由原始记录核对。

轨迹速度必须为正有限数，并满足实际MIT速度范围和完整位置参考的编码范围。
旧 `--speed-guard`、`--torque-guard`、`--travel-guard` 只保存为已忽略的有限数元数据，
不再触发运动限制或失能。反馈新鲜度、来源与控制阶段检查失效时撤销输出；
主动或预定STOP以及驱动可配置的过温保护负责失能。A/C机械偏差继续记录为诊断量。

<a id="coupling-comparison"></a>
## 单向/双向低阻力对比

控制器`coupling_mode`默认`bilateral`；`unilateral_friction`选择`a_leads_b`，只支持差模且`max_torque=0`，仅fresh disabled状态可切换。
A取消弹簧和来自B的速度反作用，但原生D、自身采集时间速度滤波及两轴补偿保留；B算法不变。
公式、切换方法及限制见[控制器说明](../../../src/dm_motor_bilateral_control/README.md#unilateral-coupling)。这项对照保持C与A机械连接，不等于只有A使能。

固定比较计划为0.6、3、9、13.2 rad/s四档，每档按 **U → D → D → U** 运行4个独立`sweep`轮次，共16轮；U=`unilateral_friction`，D=`bilateral_friction`。
每轮分别完成START、轨迹、三轴STOP和参数恢复，并使用新目录。同一档的轨迹、保护、C带宽/P/D、A/B补偿参数及控制器实例保持一致。
以下是低速U轮的计划示例；D轮仅替换condition和输出目录。各档边界须先按现场条件核对，失败不自动重试或用残缺记录凑足轮数。

```bash
python3 tools/physical_rig/bilateral/run_trial.py \
  --stream-binary "$rig_build/rig_stream" --protocol sweep \
  --condition unilateral_friction --driver-bandwidth 40 \
  --driver-kp 10 --driver-kd 0.6 \
  --speed 0.6 \
  --output "$rig_output_parent/cmp-060-01-u"
```

记录齐备后使用离线比较器；例如目录统一命名为`cmp-060-01-u`、`cmp-060-02-d`等：

```bash
python3 tools/physical_rig/bilateral/compare_coupling.py \
  --root "$rig_output_parent" --glob 'cmp-*' \
  --output "$rig_output_parent/coupling-comparison.json" \
  --markdown-output "$rig_output_parent/coupling-comparison.md"
```

比较器不运行电机，复用原短轮固定窗口和成功门，核对effective模式、ACTIVE消息、来源及输入身份；失败轮和不同控制器实例保持分组或排除。
先对每轮正反向等权，再对独立轮次等权；反馈帧、两方向和交叉配对不是额外独立实验。输出保留U/D轮数及是否各2轮，不能因生成报告就声称16轮全部完成。
C报告力矩是整个台架的驱动负担代理，报告同时给出实际速度、起点、温度、跟随误差和纹波，不直接等同人手阻力。

新增单向模式的健康13.2 rad/s与最坏批次轻触仿真通过；拆C最坏释放速度增长10.173%，未通过10%门，不能宣称释放全覆盖。
原V16验收及B100四场结果属于双向模式。2026-11-06的16轮真机U/D矩阵已全部完成，结果见[三轴对比报告](../../../docs/experiment-history.md#2026-11-06-bilateral-unilateral-comparison)；[仿真证据与范围](../../../src/dm_motor_bilateral_control/README.md#unilateral-coupling)单独保留，不能将位置伺服拖动的成功外推为自由释放通过。

## 轨迹、时序与停机

默认 `--protocol sweep`：0.3 s 静止基线 → 正向余弦加速/恒速/减速 → 0.25 s 停顿 → 反向返回 → 0.5 s 停顿。加减速时长 `r=max(0.25,speed/15)`，单向恒速0.6 s，单向行程 `speed*(r+0.6)`，总运动时长 `2*(2*r+0.6)+1.05`。预先固定的评分窗口由计划结果给出，不能把提前停止后的静止数据计作成功恒速段。

`--protocol release`（协议版本2）：0.3 s 基线 → 同样的余弦加速 `r=max(0.25,speed/15)` → 0.6 s 恒速 → C 持续发送 `q=v=kp=kd=torque=0`，A/B 保持双边控制 → 停止三轴。计划中性阶段5.05 s，其中50 ms是传递余量；评分仍要求从**第一帧实际 C 零 PD CAN 指令**起完整观察5 s。驱动段行程为 `speed*(r/2+0.6)`。例如3 rad/s在1.15 s释放、驱动2.175 rad，总长6.20 s；13.2 rad/s在1.78 s释放、驱动13.728 rad，总长6.83 s。释放协议拒绝 `passive` 条件。版本1的0.2 s平台记录仍按原窗口和门限审核；评分不把两个版本自动混配。延长平台是为加速瞬态留出稳定时间，并不保证每次都能达速，仍须实测通过。

释放时 C 继续使能、保持同一来源和守卫链，并与 A 机械连接；C 的摩擦、惯量及内部损耗仍参与运动。MIT 零扭矩量化约为 −0.002442 Nm，也不是理想零力矩。因此这项测试只评价当前台架的释放行为，不能替代拆除 C 后的自由释放验证，也不能独立辨识 A 的摩擦。中性位置始终编码为0，物理反馈可使用连续多圈位置越过原生 ±12.5 rad；有 P 的驱动段仍受下面的位置参考边界限制。

可选 `--release-plateau SECONDS` 将恒速准备设为 0.6–5 s。默认 0.6 s 保持版本2；更长时长记为版本3，并以实际时长区分评分组。例如 0.3 rad/s、`--release-plateau 2` 在 2.55 s 释放，驱动行程0.6375 rad，总长7.6 s。版本3保存并核验采集时的评分源码、原生发送器声明和逐条准备轨迹；原来的预释放120 ms达速门、±5%容差、实际零PD帧起5 s观察和停稳标准全部保留。较长准备不补救或重新标记旧的失败记录，也不保证达速；它用于单独验证起步瞬态衰减后的释放行为。

C 的整个原生位置参考必须落在 ±12.4 rad 内，为 PMAX=12.5 留余量。连续位置反馈不扩展 MIT 位置命令范围。工具会拒绝越界轨迹，不会自动停车或写设备零点；应先用已验证的单独流程完成必要移位。实测速度是否达到目标由位置/反馈记录判定，不能仅凭目标速度或进程成功作结论。

通信发现包含请求端匹配与结果主题图发现检查（等待上限8 s）和2 s稳定等待，实际能力回包才确认通信。只有只读能力请求可在超时后最多尝试5次；ENABLE、超时或结果不明的START均不重试。START准备另有总计2 s预算，要求A/B状态与反馈四路速度连续100 ms低于原0.05 rad/s门。只有控制器明确回复`Hold both disabled motors stationary before starting`时，才能在确认拒绝之后的新鲜失能、无命令来源、控制器IDLE数据后再次请求，最多3次；全部请求及拒绝进入events记录。这不重跑已开始的运动，也不放宽原启动阈值，实现见[start_preparation.py](start_preparation.py)。

C++ 发送间隔超过10 ms会失败。守卫要求父进程心跳；200 ms无心跳、管道EOF、意外时限或故障会撤销输出。
速度、力矩、行程旧门限仅记录为忽略，不触发失能。预定结束及主动 STOP 仍请求失能；温度保护由驱动执行。控制、监护和全量 JSON 记录各在独立进程中，减少记录工作对轨迹时序的影响。

发送器使用持久 `SingleThreadedExecutor`；命令日志在 READY 前分配缓冲区，结束时检查写出结果。原生 CLI 保持七个位置参数兼容，可追加 `--protocol sweep|release|long_variable_pilot|long_variable`、`--log-buffer-bytes BYTES`，两者顺序不限；日志缓冲区默认4 MiB，允许2–64 MiB。短协议日志可装入最小缓冲区。下述长协议强制显式使用64 MiB缓冲；V16已完成一次独立的302.04 s连续真机验收，证据见本节末尾，不能把短轮相加当作连续运行。

主程序正常完成预定轨迹时请求双边STOP和三轴DISABLE，再结束发送器，随后等待新的失能反馈；独立守卫还检查最后0.2 s位置范围小于0.003 rad。只有停止确认后才恢复本轮改变的耦合模式与补偿开关，并检查读回一致。显式 `Ctrl+C` 请求停止；采集异常则请求中性输出，并保留未确认状态。失败记录和输出目录保留，不自动清错、删除、复用或重试运动。

`success:true` 表示本轮执行、停止、记录与参数恢复成功；它不自动证明拖动阻力最小、标定准确、没有任何丢帧或已经达到4π rad/s。C的报告力矩同时包含C自身摩擦/惯量及联轴器效应，只能作为同条件驱动用力的比较量，不能直接当作A的独立摩擦真值。

## 输出与验证

短协议和长协议均记录三轴 `feedback/state`、各轴 `/target` 与 `/setpoint`、双边状态、CAN RX/TX、总线状态、发送器目标、监护事件、能力快照、守卫停止证据、运行参数恢复结果，以及每个辅助进程的 PID/启动身份。`/target` 使用 reliable 订阅，A/B 的 `/setpoint` 使用 best-effort 以匹配生产发布端。原始接收时间戳和反馈计数保留；最终分析仍须检查缺号、间隔、观察队列丢弃和完整固定窗口。

发送器 READY 必须看见电机控制器和名为 `rig_read_only_recorder` 的 reliable 记录端，并确认发现的订阅者均已匹配；其他监控程序的订阅数量不能代替记录器就绪。此阶段不发布目标。独立域回归 `test_native_recorder_start.py` 使用真实记录器、假控制器及提前接入的其他订阅者，检查记录器迟到时等待，以及正式命令从序号 1 到末尾完整采集。

`sources/` 保存本轮工具输入，`provenance.json` 保存源码及二进制哈希和嵌入构建信息；`config_file.yaml`、`system_parameters_file.yaml` 是实际控制器路径读取的输入快照。既有输出目录一律拒绝，记录文件和结果使用新建模式。

只运行离线检查：

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -s tools/physical_rig/bilateral -p test_offline.py -v
```

这些检查覆盖默认计划、释放几何与条件限制、不覆盖既有输出、非法运动/带宽/增益边界、带宽PENDING/错误地址/拒绝结果不能当确认、错误构建身份、守卫身份/持续时间/保护边界（包括 `python -O`）、记录器拒绝已有数据。子进程使用 `-S`，不加载安装的 ROS 包；测试不运行ROS状态机或真机。发送器的假节点测试与真实运动验收需分别记录。

释放评分使用保存的文件，无需 ROS：

```bash
python3 tools/physical_rig/bilateral/score_release.py \
  --root "$rig_output_parent" --output "$rig_output_parent/release-scores.json" \
  release-3-on-001 release-132-on-001
```

正式评分要求执行、三轴停止、守卫、记录和参数恢复全部成功；来源、配置/源码/二进制哈希一致；C 真实指令在释放后持续零 PD/扭矩；A/B 持续 ACTIVE/NORMAL；反馈计数、原始 RX 时间和完整观察窗口有效。失败轮不借助 STOP 后帧补齐。不同协议、C 带宽/增益、控制器实例、注册表或有效设置分别保留，不自动混配。

预释放120 ms位置 OLS 速度须在目标±5%内；目标至少4π rad/s时，三轴实测也必须各达到4π。释放后以100 ms位置 OLS包络检查增长（容差为预释放速度的10%与0.2 rad/s两者较大值）；最后0.5 s须同时满足位置 OLS≤0.02 rad/s、位置范围≤0.01 rad、上报速度绝对值p95≤0.05且最大值≤0.1 rad/s。还报告持续停稳的确认时刻、滑行距离、位置范围、速度和扭矩峰值；这些预先固定标准不会按单轮结果改动。


## 连续变速试跑与正式长测

`long_variable_pilot`固定一组六档，运动17.72 s、总长18.52 s；`long_variable`固定17组，运动301.24 s、总长302.04 s。没有任意groups参数。两个协议均只执行一次START/ENABLE和GO，中途无静止等待、停止重启、设零或Flash；每档的余弦正反腿直接相接，只在反转瞬间经过零速。只有外部0.3 s启动段和0.5 s结束段，这0.8 s不计入运动时间。试跑通过不构成正式长测验收。

速度顺序固定为0.6、1.5、3、6、9、13.2 rad/s，每档正反各一次。每个0.6 s恒速段在第0.05 s把速度目标减小`min(0.6,0.5×本档速度)`，第0.15 s恢复；低档阶跃0.3 rad/s，其他档0.6 rad/s。位置由速度解析积分连续产生，正反位移抵消；没有位置目标跳变，也不要求真实电机速度物理上瞬跳。正式长测有408个目标速度阶跃，最大行程19.476 rad，C起点须严格落在`(-12.4,-7.076)`内，另保留数值舍入余量。工具不会自动停车到该起点。

以下仅生成单组试跑计划；实际C带宽/增益、三轴位置和所选控制器必须与现场部署相符，输出目录不能已存在：

```bash
python3 tools/physical_rig/bilateral/run_trial.py   --protocol long_variable_pilot --stream-binary "$rig_build/rig_stream"   --condition bilateral_friction --driver-bandwidth 40   --driver-kp 10 --driver-kd 0.6   --speed 13.2   --output "$rig_output_parent/variable-pilot-001"
```

先完成所选安装产物的短时/释放验证，再用新输出目录执行单组试跑；完整记录合格后才切换为`--protocol long_variable`执行正式长测。正式运动需要显式`--execute`，本工具不自动从试跑升级到长测。`--speed 13.2`表示固定协议的最高档，不能用较低数值缩短正式验收。两种协议均拒绝passive条件，不修改A/B刚度、阻尼或助力参数。

长协议保留500 Hz发送、10 ms间隔审计及完整记录要求。17组协议把独立守护整轮期限设为316.04 s、记录器有限期限设为342.04 s；单组仍使用短期限。心跳或反馈失效会使本轮不完整并撤销输出；失能来自显式/预定STOP或可配置的过热处理。速度、力矩和行程用于记录与评分，不新增运动失能阈值；原`--*-guard`参数仅保留为被忽略的历史元数据。失败轮不能自动重启后补时长。READY前预分配64 MiB命令日志缓冲，最多160000行；结束关闭并验证文件后才发送DONE。执行前要求至少4 GiB可用磁盘空间，整轮原始记录预计约1.4 GiB。

这两种协议额外记录A/B的`/setpoint`（匹配原best-effort发布），C的`/target`和CAN观察帧使用原publisher兼容的reliable订阅。CAN同时保存原始`header.stamp`和`received_steady`；前者用于总线计数边界，后者用于运动反馈对齐。BilateralState和Bus附带ROS时钟到steady时钟的观测区间与转换不确定度。MotorState评分时刻来自`feedback_receive_time + feedback_age`；记录回调延迟单独报告，不把回调时间当作源状态时刻。

只读评分命令：

```bash
python3 tools/physical_rig/bilateral/score_long.py   "$rig_output_parent/variable-pilot-001"   --output "$rig_output_parent/variable-pilot-001-score.json"
```

当前评分器按记录中的控制策略版本检查。版本2从实际配置推导 A/B 原生 Kd，
读取各轴已确认的过热阈值，不再要求被移除的速度/力矩/行程门槛。
原生位置寄存器80的只读查询和回复须按传输时刻逐一配对，100 ms内回复且数值有限；
它们计入总线帧总数，但不冒充 MIT 运动反馈。写寄存器、设零、失能或未配对回复仍会失败。
历史版本1记录保留原审计规则。评分代码必须与采集时复制的版本一致；修复后的分析
不能把修复前的试跑直接改成正式验收，需要在冻结的评分版本下重新采集。

评分以流式扫描核对全程ACTIVE/NORMAL、三轴使能和同一来源、连续反馈计数、实际CAN帧与源命令、408次阶跃（试跑24次）、总线RX/TX计数和零observer丢弃。源时间边界相同的歧义、时钟回退、缺失/截断文件、源码/参数或执行评分器与采前快照不一致均拒绝通过。C原生Kd按协议物理范围0..5编码核验，应用层Kd≤1不改变CAN量程。

每次巡航的预定0.25..0.55 s窗口都用三轴实测连续位置斜率评分；每个13.2档窗口均须实际达到4π rad/s，并满足预设跟随误差，不能用命令速度或跨轮平均代替。step响应只统计窗口内原始速度/力矩，固定边界需被源数据双侧包围、相邻receive间隔≤20 ms；批次接收不会因回调延迟被误判成控制变化，不外推或合成速度样本。停止后的记录只证明fresh STOP，不能补齐运动窗口。

结果中的`pilot_passed`与`final_acceptance`互斥：单组永远不能令`final_acceptance`为true；正式17组只有全部运动、记录完整性、三轴停止与恢复检查通过才取得正式验收。

2026-11-05的V16正式长测已取得`passed=true`、`final_acceptance=true`：B100（A附加项0、B附加粘性系数0.02584737521699079、原摩擦比例0.6）、C40 Hz/P10/D0.6，统一冷启动与标定历史恢复后先通过单组试跑，再连续完成302.04 s，其中运动301.24 s、17组、408次速度目标阶跃。全部高速固定窗口三轴实测均达到4π rad/s，三轴fresh STOP及记录完整性通过；发送器最大间隔5.795 ms，原10 ms保护未改。

独立原始评分为现场证据目录的`analysis/V16_COLD_B100_FULL_01.json`，说明见[三电机阶段报告](../../../docs/experiment-history.md#three-motor-bilateral-baseline-2026-11-05)。离线数学、跨语言轨迹、合成反例、fake、短轮/释放与正式长测分别保留身份和结果。该台架通过不代表任意负载或所有软件回归通过；软件与交付的证据作用域见[阶段报告](../../../docs/experiment-history.md#three-motor-bilateral-baseline-2026-11-05)。

所选B100的离线补充为3个新短场景加保留的释放，合计覆盖固定4场，并单次完成302.04 s序列。该离线序列的原门不含逐窗实际达速，102项高速轴窗口的位置斜率另作只读诊断；这里的真机长测评分仍执行前述逐窗达速门。B80逐字节一致性证明与B100释放0.1238个百分点窄余量保持各自范围，见[仿真补充证据](../../../docs/experiment-history.md#three-motor-bilateral-baseline-2026-11-05)。

## 短脉冲模态辨识（研究协议）

`modal_probe` 固定总长 7.45 s。C 保持使能，所有发送目标的 `q/v/kp/kd/torque` 全程严格为零；B 通过现有受保护的 `BilateralDisturbance` 服务，在原生发送器 START 后 0.5 s 和 2.0 s 请求正、负各一个 10 ms 矩形力矩脉冲。幅值由 `--pair-pulse-torque` 指定，必须在 `(0,0.3] Nm`，没有任意脉宽参数。最后名义下降沿是 2.01 s，之后保留 5.44 s。正常结束仍执行原有 STOP、fresh disabled 证据、完整记录和配置恢复；超时、拒绝或错过请求时刻不自动补发/重试。

该协议要求 `bilateral_no_friction` 或 `bilateral_friction` 条件、显式 `--driver-kp 0 --driver-kd 0`、C 力矩幅值为零。`--speed` 仍是公共 CLI 的必填正数元数据，不产生 C 速度运动；非零 C 原点和 MIT 位置包络不参与此零增益目标。使用新构建且源码哈希相符的 `rig_stream`。以下只生成计划，不连接 ROS：

```bash
python3 tools/physical_rig/bilateral/run_trial.py \
  --protocol modal_probe --stream-binary "$rig_build/rig_stream" \
  --condition bilateral_no_friction --driver-kp 0 --driver-kd 0 \
  --pair-pulse-torque 0.15 --speed 0.3 \
  --output "$rig_output_parent/modal-015-001"
```

研究人员在已有授权和现场准备范围内显式添加 `--execute` 才会采集。原 `sweep/stiffness_probe` 的脉冲时间、默认关闭设置和全部旧协议参数不变。此协议有独立身份，不能作为正式 `release` 验收，也不能将自由轴短脉冲直接解释成静态端口刚度测量。

`result.json` 和 `events.jsonl` 分别保留计划、请求实际 steady 时刻、期望扰动 ID、服务响应 ID 和接收时刻。`success:true` 只表示执行/停止/记录/恢复成功；`modal_application_verification` 提醒还需离线核对实际应用。10 ms 在 500 Hz 下约五个控制周期，50 Hz `BilateralState` 可能完全错过脉冲。辨识前必须把控制器 TimingTrace 的 `target_sequence_a/b` 与记录目标、真实 CAN 字节和发送时间配对，核实正负脉冲各自的实际起止、零 C 帧、无饱和和最后实际下降沿后至少 5 s 的有效数据。A/B 序号不能假定相等；若没有可验证配对和完整 CAN 证据，本轮不能作为已确认输入的辨识数据。MIT 零目标的对称字段解码存在半量化步长，核对时使用协议零字节，不能把这个数值偏置当成非零 FF 请求。

10 ms 单脉冲的第一个频谱零点约 100 Hz，较原 100/150 ms 脉冲更适于观察 31–34 Hz 模态；两次相反脉冲的组合仍有梳状零点，应逐次分析脉冲及其衰减，避免对整轮 FFT 的零激励频点相除。命令脉冲面积不是经独立传感器校准的电机力矩冲量，辨识结果必须保留这项限制。

对应纯离线检查（不会初始化 ROS）：

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q \
  tools/physical_rig/bilateral/test_modal_probe.py \
  tools/physical_rig/bilateral/test_release_reference.py \
  tools/physical_rig/bilateral/test_startup_guard.py \
  tools/physical_rig/bilateral/test_offline.py
```

## 恒速中的短脉冲辨识

`sliding_modal_probe` 为独立研究协议，避免静止时的摩擦和编码器分辨率掩盖运动中的模态。C 在前 0.3 s 保持起点，0.3–0.55 s 用半余弦加速，随后恒速至 8.05 s；在 8.05 s 同时将 C 的 `q/v/kp/kd/torque` 置零，继续记录 5.05 s，总长 13.10 s。速度幅值必须在 `(0,0.6] rad/s`，C 的 P/D 必须显式给出；输入脉冲仍为 B 上的 10 ms 矩形请求，时间改为 1.0/2.5 s，幅值为 `[0,0.3] Nm`。幅值零产生完整同条件基线，不发送扰动服务请求。第二个名义脉冲后还有 5.54 s 的连续恒速段。

此协议允许显式 `--direction 1` 或 `--direction -1`，默认正方向。C 的位置/速度目标按该方向生成，行程为 `7.625×speed` rad；预检检查起点和终点两端的 MIT 编码包络。两个方向的释放目标都严格为零。`geometry` 保存方向、带符号行程及相对位置范围，结果另存 `driver_direction`。Python CLI 的其他协议拒绝显式方向选项，原有默认行为不变。

以下只生成负方向、无 B 脉冲的匹配基线计划；添加正幅值后是受迫辨识轮：

```bash
python3 tools/physical_rig/bilateral/run_trial.py \
  --protocol sliding_modal_probe --stream-binary "$rig_build/rig_stream" \
  --condition bilateral_no_friction --driver-kp 5 --driver-kd 1 \
  --direction -1 --pair-pulse-torque 0 --speed 0.3 \
  --output "$rig_output_parent/sliding-baseline-neg-001"
```

C 的已知位置/速度伺服在恒速段参与动力学；这项试验并未消除 A/C 传动与 C 伺服的影响。记录其实际目标、CAN、增益、方向以及三轴位置，逐脉冲拟合，保留其与无脉冲基线的差异。实际 B 脉冲和最后下降沿后的连续恒速覆盖必须经 TimingTrace/目标/CAN 核验；释放后的完整 5 s 也按实际 C 零增益帧核验。服务延迟或缺失帧不能用名义时间代替。

`research_pulse_baseline` 标识幅值零的匹配基线；`smoothness_qualification_allowed` 对有脉冲的轮次为 false。无脉冲轮可按冻结的 0.8–5.3 s 窗口独立评价平稳性，但该标志本身不是通过结论。有脉冲轮的受迫振动不能计入或冒充无扰动平稳性验收。该协议与 `modal_probe`、正式 `release` 各保留独立身份，原历史失败不会被新协议覆盖。

纯离线数学、双方向边界和错过脉冲时刻不补发的检查位于 `test_sliding_modal_probe.py`，与上述既有离线测试一起运行；它们不初始化 ROS。
