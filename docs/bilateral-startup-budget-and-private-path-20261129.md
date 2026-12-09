# 启动预算、私有接收路径与空闲控制器检查

本轮已关闭，完整使用资格仍未取得。计划启动从ARM时间栅栏后90毫秒提前至80毫秒的候选，在原100毫秒确认期限内取得两次隔离启动成功；尚未获得完整当前路径验收，因此没有部署到实机。硬件保持760原645/647程序、三轴禁能，累计163次调用，下一AB573/B531。

## 启动预算的直接证据

唯一拟用于实机的行为变化是 `START_OFFSET=.090→.080`，版本为 `fixed_endpoint_startup100_early80_v2`。原100毫秒确认期限、20毫秒最小源提前量、2毫秒GO传递余量、50毫秒使能/准备期限及完整26秒输入、5秒释放和停止预算保留。提前计划启动会同时提前最迟GO时间，不允许挤占源的最小提前量。10项定向检查通过，旧90毫秒策略或更宽确认期限配置仍被新版校验拒绝。

| 隔离用例 | 启动确认余量 | 实际结果 |
| --- | --- | --- |
| 首次源中断 | 10.969890 ms | GO约1.000603秒后实施SIGINT，故障发生在注入之后；预定源中断停止通过 |
| 首次正常流程 | 12.653527 ms | GO约10.567694秒后因输出81观测过期退出，未完成26+5正常协议 |
| 对齐当前接收路径后的源中断用例 | 未进入启动 | 在ENABLE前触发旧控制器空闲身份/新鲜度组合检查；无使能帧，预定注入未发生 |

前两次仍使用旧私有输出接收路径，因此其启动时间和源中断证据只支持对应范围，不合成为当前全部流程资格。本轮代理使用原同步645配置，上一轮异步代理候选没有重开或部署。

## 正常流程失败的实际含义

父程序报错为 `Active native80 feedback stale`，但失败快照中A/C两条消息均明确写着 `register_address=81`、`sensor=output_encoder`。这是历史错误文本，不能当作紧凑C反馈6毫秒保护的证据。

检查时刻为4010216.334422319。父程序保留的A/C输出观测接收时间分别是4010216.315252431、4010216.313736201，C年龄约20.686毫秒超过原20毫秒门限。记录器在该检查前已经收到A的后续1399/1400号与C的1393/1394号观测；C最新一条于4010216.333674451被记录器收到。因此不能把此失败解释为全系统没有产生更新的输出观测。它也不能证明旧父程序中间件何时实际收到了这些消息。

核对实现发现，私有副本仍使用旧的rclpy执行器/FeedbackReader，而当前实机759使用660版C++只读输出81接收程序和有界IPC。这是测试适用性缺陷：仅核对645/647核心二进制还不足以证明整个执行路径与实机一致。

私有副本已对齐到实机原有的 `parent_output_ingress.py`、`output_observation_pipe.py` 和同一660接收程序，两个Python辅助文件逐字节一致。`native_observe`、`native_priority_drain`、`native_failure`、`pump`与当前实机实现按AST核对相同。原20毫秒检查、消息原始接收时刻、IPC溢出/子进程退出处理保持；未用较晚的回调时刻冒充设备/总线采样时刻。这一对齐没有修改实机程序，也不构成新的控制算法候选。

## 对齐后未通过的条件

最后一次私有调用在运动启动前失败，消息为 `Original b38 idle identity/freshness changed`。它组合检查消息存在、回调年龄在0–0.2秒内、登记空闲字段匹配，以及特定阶段的停止确认。该次没有保存失败时完整的旧控制器状态，不能断言是身份真的改变，也不能断言只是消息过期。

已准备一个只在原谓词返回false后运行的诊断补丁，记录检查时刻、最后回调时刻、原始字段、登记见证、比较结果/异常和消息头时间。原谓词及失败动作保持；用真实历史空闲快照演示了“状态匹配但回调过期”“消息缺失”“回调新鲜但身份不匹配”三类输出。补丁尚未用于新父程序调用或实机，不把这些预览当作运行资格。

后续先查清该检查的实际失败分支，并审查历史空闲控制器依赖在最终单一当前控制器系统中的作用。不能简单扩大0.2秒、删除检查或根据错误文案臆断根因；实际控制权和命令来源、观察回调及时性须分别审查。

## 有限执行与资格

因确认原私有接收路径已落后于实机，本轮显式将自行设定的私有父程序次数上限从2修订为4，只允许对齐后的一次源中断和一次正常用例；20分钟原截止时间没有重置。对齐后首个用例失败即停止，后一个没有执行。实际总计3次私有父程序调用，约12.8分钟关闭，无实机调用、无运动重试。该修订及先前失败均留有记录，没有声称仍满足原两次上限。

三次父程序与独立监护均完成原两秒停止证明，权限退出及全部自有进程退出通过。最后一次分别为2.000933、2.000858秒。正确停止不能替代正常释放，当前使用合格重复仍为0，私有父调用累计83；历史完整私有套件数不增加。

K20–1000实际接触响应与不确定度、本地/耦合阻尼匹配对照、空载轻松与名义速度覆盖、当前配置双面接触、保持/运动释放、三次完整合格重复、有限5分钟耐久、统一配置和说明，均继续作为完整目标。AB571约0.596秒停稳失败、AB572原C反馈6毫秒超限失败继续保留。

证据：[启动检查](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session762-startup-budget001/POLICY-TEST001.json)、[运行和停止](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session762-startup-budget001/RUNTIME-REVIEW001.json)、[测试适用性](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session762-startup-budget001/FIXTURE-APPLICABILITY-REVIEW001.json)、[当前路径核对](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session762-startup-budget001/CURRENT-PATH-REVIEW001.json)、[显式预算修订](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session762-startup-budget001/BUDGET-REVISION001.json)、[诊断草稿](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session762-startup-budget001/legacy-diagnostic-draft/REVIEW001.json)、[关闭记录](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session762-startup-budget001/CLOSURE001.json)。

唯一当前入口：[session762-NEXT001.json](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session762-NEXT001.json)；[下一步任务](/home/robot/.ros/dm_motor_optimization/20261117-ac-reconnected-two-face-stop/resume-20261118-contact/session762-NEXT-TASK001.json)。

后续当前结论见[第763–765轮复核](bilateral-startup-qualification-and-feedback-abort-20261129.md)；本页是此前未完成路径资格的历史记录。
