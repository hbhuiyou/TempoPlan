你的目标是在 [Pipette](<E:/Pipette/Scripts/README_zh-CN.md>) 上验证一种 **Code-as-Policy（代码即策略）** 的抓取方式：让 Coding Agent 根据相机和机械臂反馈写出并执行控制程序。试验失败后，它根据现场证据改程序，再到新的物体位置复测。**首测要验证的是，固定底座模型以后，靠视觉测量和代码迭代能否提高抓取成功率。**

## 这段对话的结论

- **研究对象是运行时控制。** 你关心的 Agent 接收「抓起试管」这样的任务，自己编写并执行机械臂程序。最初按近两年、CCF A 类主会或一区期刊筛出的五篇真机论文是 CaP-X、NESYRO、NeSyCR、ELLMER 和 AdaRPG。后续重点讨论的 **WetRobo** 是单独对照的 arXiv 预印本。[CaP-X 正式论文](https://proceedings.mlr.press/v306/fu26u.html) · [WetRobo 预印本](https://arxiv.org/abs/2609.18435)
- **CaP-X 给出了接口与评测的设计，WetRobo 展示了现场适配。** CaP-X 的作者先接好仿真器或真机，并提供感知、运动和夹爪接口，Agent 再编写任务程序。WetRobo 从已有机械臂驱动和相机开始，让 Codex 针对现场补写定位、对准、抓取验证等代码。换机械臂时，需要接好对应驱动、坐标系和夹爪。上层抓取逻辑可以通过统一接口复用。[CaP-X 接入文档](https://github.com/capgym/cap-x/blob/main/docs/adding-environments.md) · [WetRobo 实验](https://arxiv.org/html/2609.18435v1#S3)
- **你选的是冻结模型、改进代码的路线。** 冻结的是 Codex 所调用的底座模型，或承担同一职责的 GPT、DeepSeek、Qwen-Coder 等模型。允许变化的是任务程序、校准参数和可复用技能。CaP-RL 则用仿真奖励更新了 **Qwen2.5-Coder-7B-Instruct** 的权重。π₀ 这类 VLA 直接输出数值动作，你的首测里由程序计算并发送动作。[CaP-RL 第 5 节](https://arxiv.org/html/2603.22435v1#S5) · [π₀ 论文](https://arxiv.org/abs/2410.24164)
- **隐藏的是仿真器提供的物体真值。** Agent 仍可读相机、深度、标定和机械臂自身状态，并从这些数据估计目标位置。VLM 可以负责识别图中的试管，程序负责把图像和深度换算成移动距离与角度。物体真实位姿留给独立评估器。采集的图像、动作和结果可直接用于诊断和改代码。[WetRobo 瓶盖实验](https://arxiv.org/html/2609.18435v1#S3.SS2)

## 在 Pipette 上怎么做第一轮

我建议从 **Franka Panda + `pick_up_the_tube`** 开始。我已确认本地有 `lab_0.usd`，任务注册也能读取。现有项目已经提供仿真会话、`main` / `top` / `wrist` 三路相机、差分逆运动学、夹爪控制和试管评估器。该预设的成功条件是**试管抬高超过 2 cm 并保持至少 0.5 秒**，倾斜超过 35° 会被判为失败。当前共享相机模块只配置了 **RGB**，所以如果采用深度来计算位移，首测需要先接通一路深度和相机标定数据。[任务预设](<E:/Pipette/Scripts/Data/task_registry.py:374>) · [相机配置](<E:/Pipette/Scripts/Server/isaaclab_env_module.py:528>) · [运动控制](<E:/Pipette/Scripts/Data/Collection/Keyboard_collection.py:259>) · [试管评估器](<E:/Pipette/Scripts/Data/Evaluation/task_success_evaluator.py:599>)

| 阶段 | 做法 | 通过条件 |
|---|---|---|
| **1. 跑通观测和动作** | 复用现有仿真会话和 IK。给 Agent 暴露 `observe()`、`move_relative()`、`rotate_tool()`、`open_gripper()`、`close_gripper()`，动作参数明确使用的坐标系和单位。 | 能抓取一张有效观测，机械臂能完成一次小幅位移和夹爪开合，能读到执行后的反馈。 |
| **2. 让 Agent 完成一次抓取** | 固定场景和模型，给出「抓起试管并保持」。让 Agent 生成定位、接近、合爪、抬起和验证代码。将任务控制与评估分开，只把传感器观测和必要的成功或失败反馈交给 Agent。 | 至少完成一次由现有评估器判定成功的抓取。日志能追溯移动参数来自哪次测量。 |
| **3. 验证改代码有没有用** | 在少量开发位置上允许 Agent 根据失败改代码。随后锁定初版和改进版，在同一批 **10 个未参与调试的位置**上各跑一次。Pipette 已有试管和支架的随机平移配置，可以用它生成这批位置。 | 记录两版成功次数、失败原因、重试次数和耗时。10 次适合做首轮筛查，后续可扩大样本。 |



