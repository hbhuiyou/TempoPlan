# 剩余任务测试与全流程计时

该流程用于在已有 Pipette 场景和任务评估器下开展任务验证，并分别记录开发、验证与审计的用时。

- 每项从任务分析、代码生成开始计时，持续到测试和记录结束。看图、思考、生成代码、工具通信、调试、启动与关闭仿真均计入墙钟。
- 初版代码后的修改也可能计入执行/调试阶段；不能将该阶段全部解释为机械臂运行时间。
- 单列初版分析/编码、启动、执行/调试、验证/记录，以及动作仿真时间；首次成功与完成全部验证分别报告。
- 首个任务包含首次搭建本轮运行入口的开销，后续任务复用入口。共享环境排查另列，不重复摊入每项。
- 默认每项有开发位置和 3 个独立验证位置。开发和验证均采用各任务的平台原时限。保留失败，不在验证位置调参或重置评估器。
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

全部结束后的只读验算及报告重建使用 `/isaac-sim/python.sh -m generalization.finalize`。`generalization.audit --task ...` 用于单项首次完结时的审计。

从摇床取锥形瓶使用原 Nero 机器人、场景和评估器。适配见 `nero_bridge.py` 与 `config/nero_tool.json`，包含重力补偿和姿态收敛检查。

放置任务保留原评估器分数，并另行检查松爪后是否在目标处稳定。原始区域/高度判据本身不检查是否已经松爪，不能将夹持着悬停当作已放置。新结果同时保存 `original_evaluator_success` 和 `visual_placement_verdict`；本轮放置成功要求原判据通过、实际张爪且最终图像确认放稳，汇总中并列报告原判据分数。视觉结论仍由当前实际看图的模型给出。
