# 剩余任务测试与全流程计时

本轮范围来自 Pipette 当前 14 项注册任务，最初排除 `open_the_centrifuge_lid` 和 `place_the_conical_flask_on_the_orbital_shaker`。用户随后要求跳过显微镜和烧杯：`microscope_observation` 已停止并标记跳过，注册表中没有独立的烧杯任务，不新增该项；已完成的取锥形瓶结果保留，不能自行将锥形瓶改称烧杯。当前其余 11 项纳入验证；历史关盖已退役的限制只适用于旧四任务入口，本轮独立入口按新要求重新测试。

最终结论与分类用时见 [分类报告](../results/generalization_20261110/CONCLUSIONS.md)。本轮11项均已测试结束，33个正式回合通过18次；失败项保留，测试结束不等于全部泛化成功。阶段用时见 [总表](../results/generalization_20261110/REPORT.md)、[数值明细](../results/generalization_20261110/summary.json) 和 [计时账本](../results/generalization_20261110/timing.json)，全轮证据见 [总审计](../results/generalization_20261110/completion_audit.json)。

按最新要求，通信/重启中断及上一版已列的无动作记录空档均扣除后的用时见 [最新用时表](../results/generalization_20261110/NET_TIMING.md) 和 [数值依据](../results/generalization_20261110/net_timing.json)。移液器放支架约1小时2分01秒，其余任务沿用上次调整值。上一版仅扣通信中断的 [用时表](../results/generalization_20261110/ADJUSTED_TIMING.md) 和 [证据](../results/generalization_20261110/adjusted_timing.json) 保留对照；原始账本与完结时钟不改写。

- 每项从任务分析、代码生成开始计时，持续到测试和记录结束。看图、思考、生成代码、工具通信、调试、启动与关闭仿真均计入墙钟。
- 初版代码后的修改也可能计入执行/调试阶段；不能将该阶段全部解释为机械臂运行时间。
- 单列初版分析/编码、启动、执行/调试、验证/记录，以及动作仿真时间；首次成功与完成全部验证分别报告。
- 首个任务包含首次搭建本轮运行入口的开销，后续任务复用入口。共享环境排查另列，不重复摊入每项。
- 2026-11-09 GPU 不可用期间没有新的完整任务回合或逐任务计时，不能事后补造；跨夜等待不记作代码生成。恢复后的最初共享准备依据已记录的 UTC 工具时钟补入，精度为 1 秒，此修正保存在账本中。
- 默认每项有开发位置和 3 个独立验证位置。开发可用显式 30 秒预算；验证采用各任务原时限。保留失败，不在验证位置调参或重置评估器。
- 模型在每次实际查看 RGB 后给出语义判断与选点；几何定位使用相机 RGB-D，不将场景真值或布局偏移作为动作目标。
- `tested` 代表该项测试结束，不能解释成全部成功。未完成项的完结耗时留空。

运行例子：

```bash
cd '/root/Coding Agent'
export PYTHONDONTWRITEBYTECODE=1
/isaac-sim/python.sh -m generalization.timing phase \
  --task take_the_centrifuge_tube_from_the_balance --phase analysis_and_coding
# 在有 GPU 权限的环境启动；启动后需要实际看图的模型继续交互：
/isaac-sim/python.sh -m generalization.run \
  --task take_the_centrifuge_tube_from_the_balance --layout dev_00 --attempt UNIQUE_NAME
/isaac-sim/python.sh -m recovery.control --run RUN_DIRECTORY
```

本轮运行复用原 v2 运动/感知执行文件，旧冻结版本不改动；新任务配方在 `generalization/programs.py`，每回合保存源文件哈希、快照、决定和原评估器结果。验证阶段机器人控制和任务配方必须保持相同；计时工具可以修正，但所有版本均留在回合快照中。

全部结束后的只读验算及报告重建使用 `/isaac-sim/python.sh -m generalization.finalize`，不重新启动仿真或改写已完结任务的时间。`generalization.audit --task ...` 用于单项首次完结，不用于重复给已完结任务计时。早期源码归档覆盖范围见 [归档说明](../results/generalization_20261110/SOURCE_COVERAGE_NOTE.md)。本轮新观测作为审计证据保留，深度已无损压缩；不与此前已清理原始图像的历史轮次混淆。

2026-11-10 重启后，本会话默认沙箱仍不可见 GPU，但沙箱外执行已确认 CUDA 可用、设备数为 1，实际 Isaac 回合均在可访问 GPU 的执行环境运行。默认沙箱的 CUDA=False 不能单独作为服务器再次失去 GPU 的证据；以实际回合的 `environment.json` 和进程状态为准。CPU 视觉定位和文件通信无需 GPU。

显微镜项按用户要求跳过，不再探测或运行，已花时间和未评分的探测记录保留。其原始 Noop 评估器不能作为任务成功证据。从摇床取锥形瓶使用原 Nero 机器人、场景和评估器，适配见 `nero_bridge.py` 与 `config/nero_tool.json`；适配增加自身重力补偿和姿态收敛检查，不能描述为与 Franka 控制完全相同。三个新位置验证为 1/3，通过范围受关节可达性限制。

放置任务保留原评估器分数，并另行检查松爪后是否在目标处稳定。原始区域/高度判据本身不检查是否已经松爪，不能将夹持着悬停当作已放置。新结果同时保存 `original_evaluator_success` 和 `visual_placement_verdict`；本轮放置成功要求原判据通过、实际张爪且最终图像确认放稳，汇总中并列报告原判据分数。视觉结论仍由当前实际看图的模型给出。
