# LabUtopia Level-3 Open Door

入口使用 LabUtopia 的 `config/level3_open.yaml`、Lab_001 场景和 Franka Panda。原任务时限为 1,000 个物理步，60 Hz 下为 16.67 仿真秒。原生 `OpenTaskController._check_success()` 要求把手位移超过 12 厘米且夹爪离把手超过 4 厘米，连续通过 60 步。

策略从当轮 RGB-D 图像定位把手，从门板深度拟合门的旋转角度。机械臂短拉后复查门板位移，确认夹持后沿铰链弧线开门，再松爪、退开并保持。门固定在铰链上，短拉用于核验夹持。终态审核比较本轮起始和终态图像并核对退开距离，来源为 `self_reviewed`。原生评估器单独读取仿真状态。关节速度利用率取相邻物理步实测关节位置的差分，回合同时在 `joint_speed_trace.csv` 保存差分速度和 PhysX 速度。

[预登记计划](experiment.plan.json)给出开发场景、6 个留出布局、时限、重试上限和参考范围。六个测试布局覆盖三种门，每种两个位置。每个有效测试布局计分一次。回合目录中的 `door_decisions.jsonl` 关联 RGB-D 测量号和目标，`events.jsonl` 记录动作和停止原因，`episode.json` 记录原生评估和终态视觉审核。

## 运行

在 Coding Agent 根目录运行。默认 Isaac Sim Python 为 `/root/isaacsim/python.sh`，默认 LabUtopia 路径为 `/root/LabUtopia`。可用 `ISAAC_SIM_PYTHON` 和 `LABUTOPIA_REPO` 覆盖。

```bash
run=results/my_open_door
mkdir -p "$run"
bash tasks/open_door/run.sh calibrate --output "$run/calibration"
bash tasks/open_door/run.sh development \
  --experiment "$run/experiment" --calibration "$run/calibration" \
  --layout dev_00 --output "$run/development_01"
bash tasks/open_door/run.sh test \
  --experiment "$run/experiment" --calibration "$run/calibration" \
  --output "$run/formal_batch"
```

开发失败时使用新的 `--output`，保留同一个实验目录。首胜通过后，Base 生成 `freeze.json` 并冻结代码和标定。测试入口复核首胜记录后运行全部已声明布局，持续更新 `summary.json` 和 `REPORT.md`。
