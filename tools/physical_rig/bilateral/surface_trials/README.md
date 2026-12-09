# Surface research tools

本目录保留表面接触、受压释放、空载负担、定位及生命周期的研究实现和回归检查。脚本名称中的轮次或版本用于追踪对应实现，不代表当前部署版本；当前有限入口及边界见[操作说明](../../../../docs/bilateral-current-operating-scope-v7-20261208.md)和[验收核查](../../../../docs/bilateral-observer-and-final-scope-audit-20261208.md)。

| 范围 | 代表入口 |
| --- | --- |
| 失能部署、恢复和证据绑定 | `prepare_unloaded_lifecycle.py`、`preflight_unloaded_lifecycle.py`、`run_unloaded_lifecycle.py` |
| 入口位置、方向和坐标一致性 | `coherent_entry_snapshot.py`、`paired_entry_boundaries.py`、`static_entry_profile.py` |
| 自动加载和完整释放 | `contact_approach_hold.py`、`contact_k200_load26.py` |
| 空载双向及启动/反向负担 | `free_speed_sweep.py`、`free_burden_start_reverse26.py` |
| 受压表面的功能与严格位置评分 | `held_surface_reach.py`及相应测试 |

保留完整失败、原始采样时间和作用域；组件检查不能替代硬件准入，恢复完成不能把失败的会话改判成功。直接操纵入口使用冻结、逐文件校验的依赖；不要仅凭某个研究脚本的旧注释执行实机动作。

本机 `docs/bilateral-current-status.json` 和 `~/.ros/dm_motor_optimization/` 中的冻结配置决定当前部署。它们不随通用源码提交。旧目录说明中的逐轮进展已保存到2026-12-09清理备份，历史报告仍留在本机；此处只维护工具导航，不叠加多份“最新状态”。
