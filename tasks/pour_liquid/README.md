# LabUtopia Level 2 Pour Liquid

任务在 Isaac Sim 的 Lab_001 场景中使用 Franka Panda。原生配置的时限是 1,000 步，60 Hz 下约 16.67 仿真秒。原生评估器依次核验源杯抬升、在接收杯附近倾转及持杯回正。场景无液体粒子，液体转移量未测。

每次开发使用新的实验目录。当前实验的结果以该目录内的 `REPORT.md`、`summary.json` 及逐回合证据为准。

## 正式测试结果（作者本地历史记录）

| 项目 | 结果 |
|---|---:|
| 根随机种子 / 回合数 | 42 / 30 |
| 原生评估通过 | **10/30（33.3%）** |
| 原生评估未通过 | 20/30：结束阶段为 `picking` 的 17 回合、`pouring` 的 3 回合 |
| 已启动 / 已计分 / 未完成 | 30 / 30 / 0 |
| 基础设施失败 | 0 |
| Wilson 95% 区间 | 19.2%–51.2% |
| 仿真物理时间 | 合计 246.18 秒，平均每回合 8.21 秒 |
| 测试端到端墙钟 | 17 分 11.35 秒 |
| 案例学习参数 | 倾转角 80°：2 回合，82°：4 回合，84°：24 回合 |

以上通过率按 LabUtopia 原生 `PickPourTaskController._check_phase_success` 统计。每回合也归档了 Base 汇总字段和 `self_reviewed` 视觉审核。历史正式批次在本机的 `results/level2_pour_liquid/experiment_v13/`。

## 复跑入口（复现者自己的实验）

任务使用 [公共 TCP 恢复流程](../../docs/WORKFLOW.md#观察执行和反馈)。轨迹偏差超过 40 毫米、终点超差、收敛窗口耗尽或保持漂移时，停止当前动作并暂停后续步骤。策略获取新的 RGB-D 图像与测量号，重新定位目标或核对持杯状态，单独恢复该动作后继续未执行的步骤。

倾转和回正恢复时，使用实测 TCP 朝向定位杯身，按接收杯的新位置修正目标。保持动作中断后，先审图确认持杯，再从新测量的位姿重新发出保持动作。恢复、后续动作和最终核验共用原回合时限。平台限位继续生效。

控制参数随标定资格和源码一同冻结。使用本版时，在新的实验目录重新标定，取得开发首胜并冻结后再开始正式批次。

本任务只依赖仓库内已提交的代码与运行时预登记：

- [任务实现](.)：`tasks/pour_liquid/experiment.py`（预登记：根种子 42、`test_00`–`test_29`、SHA-256 派生规则）、`tasks/pour_liquid/test_batch.py`（正式批次入口）、`tasks/pour_liquid/policy.py`。
- [Pour Liquid 适配器](../../platform_adapter/pour_liquid.py) 接入原生场景和评估器。
- [正式批次入口](test_batch.py)：`--experiment` 必填，案例默认取本实验自己的开发回合；`--development-reference` 仅在显式复用外部开发档案时使用。
- [兼容启动器](launch_v13_batch.py)：只做参数转发，同样要求 `--experiment`。

复跑步骤（开发回合数不限，失败保留；冻结发生在首次完整成功时）：

```bash
bash tasks/pour_liquid/run.sh calibrate --output results/<your_exp>/calibration
bash tasks/pour_liquid/run.sh development \
  --experiment results/<your_exp>/experiment \
  --calibration results/<your_exp>/calibration \
  --output results/<your_exp>/dev_00
python -m tasks.pour_liquid.test_batch --experiment results/<your_exp>/experiment
```

`test_batch` 要求该实验目录已有 `freeze.json` 和首次完整成功，否则拒绝开跑；它把 `test_manifest.json`、`native_summary.json`、每回合 `episode.json` 和案例引用写进你自己的实验目录。正式批次使用 `ISAAC_SIM_PYTHON` 指定解释器（默认 `/root/isaacsim/python.sh`）。
