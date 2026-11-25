# Pipette 平台适配

任务入口在 `pipette_tasks/`。本目录管理 Isaac Lab 子进程、文件 RPC 和 Pipette 原生场景与评估器。任务用平台时限，回合证据由 `evidence.py` 整理后交给 Base 评分和报告。

| 位置 | 用途 |
|---|---|
| `bridge.py`、`launcher.py` | 启动原 Pipette 环境、选择控制后端、管理回合进程 |
| `cap/`、`ablation/` | 机器人 RPC、观测和深度归档、共享桥接基类 |
| `cross_robot/` | 抓试管的 TCP 运动、原配方、标定及资格检查 |
| `modular/`、`recovery/`、`generalization/` | 其余四项任务的原技能、有限恢复和任务组合 |
| `config/` | 工具、机械臂和历史布局配置 |
| `review.py`、`evidence.py` | 记录实际视觉审核，整理原生评估、动作反馈和证据哈希 |
