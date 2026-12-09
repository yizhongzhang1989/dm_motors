# 单次已准入试验的统一执行入口

`qualified_cycle.py` 负责一个不可变准入包的执行、状态、停机请求和恢复结果。它调用包内原有的 `run_trial.py`、父程序、监护、STOP、恢复与最终核查程序，保留其保护条件。当前已通过12项无ROS/CAN子进程测试及AB652/AB649历史结果核查；尚未完成该入口的新实机集成验证，不能作为整机可用性合格证明。

## 操作

以下文件均由当前阶段的准备与准入过程生成，不能复用已消费试验的配置、总线epoch或位置锚点。

```bash
python3 qualified_cycle.py bind spec.json --output bundle.json
python3 qualified_cycle.py plan bundle.json
python3 qualified_cycle.py execute bundle.json
python3 qualified_cycle.py status bundle.json
python3 qualified_cycle.py stop bundle.json
python3 qualified_cycle.py observe bundle.json
```

`bind` 和 `plan` 不产生硬件动作。历史检查使用 `bind ... --archival`，其结果禁止执行。实际执行还需要原始准入、未消费标记、当前启动标识与epoch、原时限、全部文件校验、新鲜三轴禁能状态和已准备控制器的精确进程身份。入口不负责替代原准备、准入或控制器启动程序。

| 退出码 | 含义 | 后续处理 |
| --- | --- | --- |
| 0 | 原正常协议、STOP和预定恢复全部通过 | 单独审查物理性能记录；不等于性能合格 |
| 1 | 已开始的流程未通过 | 保留故障及恢复结果，按原证据核查 |
| 2 | 拒绝操作、配置无效或状态无法确认 | 检查错误与原STOP证据；不删除消费标记重试 |
| 3 | 精确身份对应的同一进程仍存活，观察窗口结束 | 对同一包使用 `observe`；不能再次 `execute` |

`stop`、执行观察者的Ctrl-C或SIGTERM会请求原父程序处理STOP。入口不向外层STOP、恢复或最终核查程序发终止信号。观察者退出后，独立工作进程继续保存子程序的真实退出码；`observe`只能接续已认领运行，不能启动新的物理试验。原父程序、监护和底层时限仍承担实际保护。

缺少协议结果会被记录为失败；若原STOP、测试进程退出及控制器退役证据完整，仍执行原有恢复。缺少这些安全前提则拒绝恢复，不推断硬件已失能。恢复成功不能覆盖父程序失败，回滚也不能算预定恢复成功。

## 准入包

`spec.json`包含：

- `trial`：新试验编号。
- `run_directory`：尚不存在的绝对路径；首次执行永久认领，不得清除后重试。
- `pins`：下表中各项的绝对文件路径。`bind`生成SHA-256引用，并自动添加当前入口和Python解释器引用。
- `artifacts`：下表中各原程序产物的绝对路径；必须与原程序实际读写路径一致。
- `observation_seconds`：可选，默认`{"root":110,"transition":110,"finalizer":30}`；每项必须为正有限数且不能超过对应默认值。它是观察窗口，不替代原硬件时限。

| `pins`键 | 文件 |
| --- | --- |
| `admission` | 原ROOT-ADMISSION，明确最多一次且无自动重试 |
| `parent_config` / `parent_program` | 原父配置及源码 |
| `core_binding` / `wrapper` | 当前完成绑定及只读状态包装程序 |
| `environment` / `controller_spawn` / `budget` | 实际运行环境、已准备控制器身份、原阶段时限 |
| `root_program` | 原完整试验及外层STOP程序 |
| `transition_program` / `finalizer_program` | 原恢复切换及独立最终核查程序 |
| `recovery_plan` / `recovery_checks` / `recovery_bindings` / `recovery_environment` | 与当前任务绑定的恢复计划、资格、依赖和环境 |

| `artifacts`键 | 原程序产物 |
| --- | --- |
| `root_launch` / `trial_intent` / `parent_spawn` | 根进程身份、物理意图、父进程身份 |
| `root_result` / `outer_stop` / `controller_retired` | 根结果、原STOP证明、控制器退役证明 |
| `protocol_result` | 实际物理协议结果 |
| `restore_spawn` / `restore_receipt` / `restore_result` | 恢复进程、真实退出回执、切换结果 |
| `finalizer_run` / `restored_binding` | 最终核查运行结果、新完成绑定 |

原准入必须包含根、父、恢复及最终核查程序的实际源码引用。未来准入还应纳入该入口及软件资格记录。已绑定包包括`schema=dm-qualified-cycle-v1`、文件SHA-256、`expected_epoch`、`boot_id`及明确的`execution_authorized`；不要手工覆盖这些值来绕过拒绝。

运行目录保存各阶段的`STARTED`、`WORKER`、`LAUNCH`和`EXIT`记录，以及最终`RESULT.json`。原硬件目录中的结果继续保留。性能评价仍从完整原始记录进行，必须保留全部窗口、两种释力起点、失败及分母；入口不产生物理性能通过结论。

## 软件验证

在仓库根目录执行：

```bash
python3 -m unittest discover -s tools/physical_rig/bilateral/surface_trials -p test_qualified_cycle.py -v
```

测试使用临时假组件和临时控制器子进程，不导入ROS或访问CAN。覆盖正常、故障后恢复、缺失结果、缺失安全证明、恢复失败及回滚、存活超时、观察者退出、显式停机及中断、重复启动拒绝、旧包和已消费包拒绝。真实时序及正常/故障实机生命周期仍需新准入包验证。
