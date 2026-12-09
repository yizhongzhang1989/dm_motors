当前已达到下列限定工况的工程使用水平：已安装刚性面和硅胶面、虚拟关节刚度20–1000 N·m/rad、本地阻尼0.8–1.5 N·m·s/rad；每次运行最长300秒。接触耦合阻尼固定0.35，空载允许0.15–0.35。C轴保持被动禁能。刚度保留频率整形，K1000高频增益为50。

接触、空载负担和释放性能沿用经核查的物理证据；实际操作入口已完成参数读回、运行、公开停止、300秒到期结束、两路完整禁能证明、进程退出和普通恢复。自动五分钟接触测试为K200/D0.8/Dc0.35，直接入口五分钟期限测试为空载K20/D1.5/Dc0.15。直接入口的静止试验不新增人工操纵性能成绩，也不证明所有K/D组合连续工作或主观手感。详见[完整核查](bilateral-observer-and-final-scope-audit-20261208.md)。

在仓库根目录先做只读检查：

```bash
/usr/bin/python3 -B tools/physical_rig/bilateral/inspect_current_runtime.py
```

以下给出一次K200接触操作的完整入口。输出目录每次使用一个新目录；同一请求只能启动一次。`prepare`只准备参数，`check`只检查，`start`才部署并运行研究控制器。启动和恢复需要等待，命令会在本次流程结束后返回。

```bash
mkdir -p /home/robot/.ros/dm_motor_optimization/operator-runs
/usr/bin/python3 -B tools/physical_rig/bilateral/current_direct_operation.py prepare --output /home/robot/.ros/dm_motor_optimization/operator-runs/example001 --mode contact-negative --stiffness 200 --local-damping 0.8 --coupling-damping 0.35 --duration 300
/usr/bin/python3 -B tools/physical_rig/bilateral/current_direct_operation.py check --request /home/robot/.ros/dm_motor_optimization/operator-runs/example001/DIRECT-REQUEST.json
/usr/bin/python3 -B tools/physical_rig/bilateral/current_direct_operation.py start --request /home/robot/.ros/dm_motor_optimization/operator-runs/example001/DIRECT-REQUEST.json
```

运行时在另一个终端查看或停止同一请求：

```bash
/usr/bin/python3 -B tools/physical_rig/bilateral/current_direct_operation.py status --request /home/robot/.ros/dm_motor_optimization/operator-runs/example001/DIRECT-REQUEST.json
/usr/bin/python3 -B tools/physical_rig/bilateral/current_direct_operation.py stop --request /home/robot/.ros/dm_motor_optimization/operator-runs/example001/DIRECT-REQUEST.json
```

`active`且`owner_active=true`、控制器phase=3表示实际开始。`stop`的返回只表示请求已记录；结束后以`completed`以及结果中的`session_accepted=true`、`ordinary_restoration_complete=true`为成功。`failed_restored`表示当次失败且已恢复，不能计为成功。故障会结束当次操作，不自动重试。到期会自动停止并恢复。

| 模式 | 用途 | 耦合阻尼 |
|---|---|---|
| contact-negative | 当前负向表面接触 | 0.35 |
| contact-positive | 当前正向表面接触 | 0.35 |
| loaded-positive | 已有受压正向工况 | 0.35 |
| unloaded | 限定空载操纵 | 0.15–0.35 |

更改刚度或阻尼时结束当前操作，待恢复完成后准备新请求。保留现有多圈坐标，不用旧manual_test回到B=0，不用旧Dashboard启动研究控制器。行程限制以本次入口位置为中心±0.4rad，速度上限0.5rad/s、力矩上限0.8N·m；接近B接触面0.03rad内速度限制0.2rad/s，A/B温度50°C、C温度48°C。不要将这些限制作正常操纵目标。

本范围不包含不限时服务、任意材料、所有参数组合热稳态或故障率保证。普通环境中的旧空闲控制器不是研究控制器常驻服务；每次有限入口自动部署当前选定研究版本并在结束后恢复。
