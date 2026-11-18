# Transfer centrifuge tube 开发记录

2026-11-17，首个开发回合 `dev_0/attempt_000` 在原规定 **15 秒**内完整成功，实测 **10.22 秒**，余量 **4.78 秒**。原版 `Insert.check` 通过、10 条公共动作全部成功，双视角最终图像确认试管直立落座、夹爪释放、工具退出及等待后稳定。视觉结论来自模型自评（`self_reviewed`）。该结果仅证明这个开发回合；正式测试未测。

## 入口与证据

- 运行环境：`/root/autobio-env/bin/python`，MuJoCo EGL，仅仿真。
- [开发运行器](../tasks/transfer_console.py)：只提供 `calibrate`、`development`，使用 Base `Experiment` 和 `RobotSession`。
- [场景适配器](../platform_adapter/autobio_transfer.py)：复用现有公共控制及夹爪实现，加载原始 `insert` 任务。世界系米、弧度、wxyz，控制周期 0.01 秒；TCP 是原机器人 pinch site。
- [提示词](../tasks/transfer_prompt.md)、[原始资产哈希](../tasks/transfer_assets.json)。原始任务、场景、物理参数、专家程序和评估器未修改。
- [开发评分](../results/transfer_tube/run/episodes/development/dev_0/attempt_000/episode.json)、[动作和定位记录](../results/transfer_tube/run/episodes/development/dev_0/attempt_000/decisions/)、[冻结清单](../results/transfer_tube/run/freeze.json)、[时间报告](../results/transfer_tube/development_report.json)。

原判据是试管本体 XY 到指令孔位距离小于 0.015 米，本体 Z 严格在 0.829–0.831 米内；开发同时受 15 秒硬截止保护。通过判据之外，还要求无动作失败和最终视觉确认。

## 本回合方法

原始 reset seed 0 指令为另一管架 `row 0, col 4`，行列均从 0 开始。策略只使用公开任务指令、机器人观测和实际查看的 RGB-D；不读取实时物体位置、目标 site 或评估器真值。

1. 从正面和侧面图像选择橙色管盖，RGB-D 定位盖顶约 `(0.32024, -0.12826, 0.95026)` 米。TCP 使用向下姿态 `(0,0,1,0)`，盖顶下方 5 毫米夹持。
2. 显式开爪、从上方 6 厘米接近、下降、闭爪并抬升 13 厘米。5.13 秒时审图确认整管随夹爪抬起，底端高于管架。
3. 当前正面图像识别目标为另一管架近排最左侧大孔。用可见管架顶面像素 `(385,353)` 的深度建立水平面，将孔中心像素 `(392,370)` 的光线与该面相交，目标 XY 约 `(0.31746,0.12794)` 米。公开管架 CAD 的 2×5 大孔布局及 36 毫米间距用于对应指令行列。
4. 保持高度移到孔上方，垂直降到 TCP Z=0.9453 米。8.42 秒时审图确认插入，再显式开爪。9.02 秒时确认手指离开管盖。
5. 向上退出 10 厘米，保持 0.5 秒。10.22 秒时两视角确认稳定并结束，原评估器随后读取且不推进时钟。

参数依据这个回合的图像与测量。新回合仍需重新看图和定位，不能把这些绝对坐标直接作为泛化策略。

## 时间与范围

开发回合数 1；开发回合端到端墙钟 158.59 秒；从已记录开发时钟至首次成功 170.57 秒（含标定启动区间）。该时钟建立前的阅读、实现耗时未测，因此 170.57 秒不能作为完整开发总墙钟。独立标定墙钟 4.82 秒，标定包含空载平移、返回、旋转、恢复及开闭爪探针，全部通过。任务物理时间 10.22 秒。正式测试回合 0、正式测试墙钟未测。

首次成功后 `Experiment` 已冻结源码、配置、提示词、控制模块规则、标定证据和策略入口，并保存源码快照；源码及外部资产哈希核对均通过。预留测试 seeds 200–202 仅为实验声明，尚未执行。

如需开发新版本，创建新的实验目录；已有成功实验已冻结。历史开发失败及其原因应保留。命令入口为：

```bash
/root/autobio-env/bin/python -u -m tasks.transfer_console calibrate
/root/autobio-env/bin/python -u -m tasks.transfer_console development dev_0
```

以上首次初始化命令会拒绝覆盖已有标定目录；再次开发需要显式创建新版本结果目录。
