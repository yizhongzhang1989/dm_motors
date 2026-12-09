# dm_motor_lead_follow

ROS 2 Humble / C++17 单向主从控制。主轴自由拖动，从轴跟随主轴的相对位置；从轴反作用不反馈给主轴。
控制器复用独立电机节点、`MotorSession` 和双边包导出的 `bilateral_core`，不直接访问 CAN 或写电机 Flash。

## 控制方法

每次显式开始，在两轴静止且确认失能时记录各自原点：

```text
q_B_desired = q_B_origin + direction × (q_A − q_A_origin)
tau_B_spring = kp × (q_B_desired − q_B)
v_B_desired = direction × v_A
```

位置使用驱动展开后的连续多圈角度，不做取模。主机计算位置误差力矩，发送 MIT `Kp=0`；
电机本地以 `Kd=kd` 对参考速度执行快速阻尼。未使用的位置字段保持可编码，
因此转过协议单圈位置范围不会因为无效的原生 P 目标中断。大误差产生的力矩平滑饱和到协议物理范围，
不设额外误差、速度或相对行程停机阈值。共享差动力矩实现同时处理速度量化补偿和物理力矩余量。

主轴速度目标取自身当前速度，弹簧力矩为零，仅保留可选摩擦前馈；不会反馈从轴的弹簧力。
这不等于轴没有机械摩擦或惯量。跟随效果还受通信时延、采样、物理力矩和负载限制。

每次开始读取 `system_parameters_file`，按电机命名空间、真机/仿真、ID、模式、方向、偏置及协议量程匹配模型。
缺少模型时零前馈；存在但无效或身份不匹配时拒绝开始。角色交换后只给新的主轴使用其自身摩擦模型。
前馈只补偿摩擦，比例 0.8、死区 0.02 rad/s、平滑尺度 0.03 rad/s、速度滤波 0.01 s、
力矩变化率 5 Nm/s，上限为 0.5 Nm 与物理协议范围中的较小值。模型查询不会外推未测速度。
详细数据格式见[共享系统参数](../../README.md#共享系统参数与标定结果)。

## 构建与启动

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to dm_motor_bringup --symlink-install
source install/setup.bash

# 完整真机系统，启动后仍失能
ros2 launch dm_motor_bringup lead_follow.launch.py

# 离线虚拟 CAN / 电机系统
ROS_DOMAIN_ID=172 ros2 launch dm_motor_bringup lead_follow.launch.py simulation:=true

# 已有电机系统时只添加控制器及面板
ros2 launch dm_motor_lead_follow lead_follow.launch.py
```

默认值来自 [config/dm_motors.yaml](../../config/dm_motors.yaml)，可传 `config_file:=/绝对路径/site.yaml`。
`leader` / `follower` 接受部署命名空间下的相对路径或绝对路径。不要重复启动同一真实总线或电机节点。
面板默认端口见配置，`dashboard_port:="''"` 可关闭专用面板；完整入口另支持
`can_dashboard_ports:='{}' motor_dashboard_ports:='{}'`。

```bash
ros2 service call /lead_follow/start std_srvs/srv/Trigger '{}'
ros2 service call /lead_follow/stop std_srvs/srv/Trigger '{}'
ros2 topic echo /lead_follow/state
```

有部署命名空间时加对应前缀。服务接受请求不表示设备操作已完成。
开始前要求新鲜、静止、MIT 模式、连续位置有效、确认失能且无设备故障；不自动切模式或复位。

## 使能、撤力与停止

- `FOLLOWING`：持续跟随。反馈短时陈旧时撤销本应用目标，保持使能；新鲜反馈恢复后继续。
- `FAULT`：身份、数值、模式、设备故障或请求失败导致实验中断；撤销本应用目标，不使另一台自动失能。
- `STOPPING`：明确 STOP 已请求两轴失能，持续检查真实反馈。
- `stop_confirmed=true`：两轴均有新鲜的真实失能反馈。明确 STOP 还要求采集时间晚于该次请求，不能用旧反馈计数冒充。

只有明确 STOP 和电机驱动所配置的过温策略会由主机请求失能；电机固件自己的故障行为保持原样。
MOS 与转子温度阈值在电机面板/驱动设置，主从应用不再叠加另一套温度门槛。
停止未确认时继续重试并报告原因，不把中性使能状态叫作停止成功。

网页关闭、隐藏、浏览器会话超时或面板进程退出，不停止正在运行的控制器。
控制器正常退出撤销自身目标；进程崩溃后目标有效期和驱动命令超时也撤销旧输出，保留使能。
要失能请明确调用 STOP。任何来源使一台失能后，控制器会撤销另一台的自身输出并报告异常。
其他有效命令源可以继续输入；本应用 NEUTRAL 不撤销后来接管的新源。

## 配置

| 参数 | 默认 | 含义 |
| --- | --- | --- |
| `leader`, `follower` | `motor_1`, `motor_2` | 两个不同电机命名空间 |
| `swap_roles`, `direction` | `false`, `1` | 交换主从；同向 `1` 或反向 `-1` |
| `kp`, `kd` | `8`, `0.5` | 主机弹簧刚度；原生速度阻尼，`0 ≤ kd ≤ 5` |
| `rate` | `100` Hz | 发布频率，20–500 Hz |
| `feedback_timeout` | `0.1` s | 状态与反馈总年龄上限，超时撤力 |
| `target_validity` | `0.1` s | 目标有效期，不超过驱动 command_timeout |

角色、方向和增益在两轴新鲜失能时可修改；运行中拒绝。拓扑、频率和超时修改后重启控制器。
主机 `kp` 不受原生 MIT Kp 编码上限约束，但必须有限且非负；是否稳定须结合实测采样与负载验证。
已移除 `motion_limits_enabled`、`target_speed`、`max_error/travel/speed/torque/temperature`、`operator_timeout` 应用参数。

## 验证

`colcon test --packages-select dm_motor_lead_follow` 覆盖相对映射、多圈位置、物理力矩饱和、摩擦与角色交换、
数据失效撤力、明确 STOP 的采集时间证据、浏览器会话及真实驱动/协议模拟器集成。
测试使用隔离 ROS 域和虚拟 CAN，不连接串口；测试结果不是实际机械性能报告。
