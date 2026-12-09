# 项目文档

当前台架使用[有限操作说明](bilateral-current-operating-scope-v7-20261208.md)，验收依据见[目标与流程核查](bilateral-observer-and-final-scope-audit-20261208.md)。已有两种表面、刚度/阻尼、空载与释放证据分别保留；运行时长和累计尝试数不作为验收成绩。

| 内容 | 入口 |
| --- | --- |
| 系统构建、接口与普通启动 | [项目说明](../README.md) |
| 双边控制实现与迁移 | [实现教程](bilateral-control-tutorial.md) |
| 当前台架的参数、启动、停止和恢复 | [有限操作说明](bilateral-current-operating-scope-v7-20261208.md) |
| 当前工程使用范围与最后修正 | [验收核查](bilateral-observer-and-final-scope-audit-20261208.md) |
| 五分钟自动接触与释放证据 | [AB997完整流程](bilateral-AB997-goal-audit-and-continuous-pass-20261208.md) |
| 台架接法及一般配置 | [三轴配置](../config/bilateral_physical_rig.md) |
| 实测电机与仿真模型 | [模型说明](measured-simulation-model.md) |
| 历史证据与清理边界 | [实验历史](experiment-history.md) |

`bilateral-current-status.json` 是现场机器的可变状态清单，含实际进程、路径和冻结文件摘要，不属于可移植配置。只读复核使用：

```bash
/usr/bin/python3 -B tools/physical_rig/bilateral/inspect_current_runtime.py
```

每轮生成的日期报告、图表和状态JSON默认留在本机并被Git忽略。提交中只纳入选定报告及其引用资源；历史失败记录和原始数据仍保留在报告注明的本机目录。2026-12-09清理前的完整工作区改动、文件摘要及旧索引另存于 `/home/robot/.ros/dm_motor_cleanup/20261209-repo-precommit001/`，不会覆盖既有硬件证据。
