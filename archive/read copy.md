**建议把下一轮做成“同一个任务程序，换机械臂后继续运行”。** 先用 Franka Panda 和 Nero 跑同一套取试管程序，再接入 xArm7。三台机械臂都能运行后，再加入离心管放天平，验证同一套技能能否同时跨任务和跨机械臂复用。

## 当前代码已经做到哪一步

上一轮任务泛化中，11 个任务的 33 个正式新位置回合通过了 18 次。Nero 从摇床取锥形瓶通过了 1/3，其余任务使用 Franka。Nero 已经复用了 v2 的一部分运动执行逻辑，并加入了自己的工具点标定、重力补偿和姿态收敛检查。下一步需要补的是**同一任务、同一套程序、不同机械臂**的对照，因为现有结果中，换机械臂的同时也换了任务。 [上一轮实验记录](<E:/Coding Agent/generalization/README.md:5>) · [Nero 执行适配](<E:/Coding Agent/generalization/nero_bridge.py:119>)

Pipette 已经有换臂所需的底座。我离线调用了 `with_robot()`，确认同一个取试管任务可以生成 Franka、Nero 和 xArm7 三种预设。三种预设保留场景和物体随机化配置，并替换机器人资产、初始位姿和相机绑定。现有实验入口仍根据任务预设选择机械臂，只接受 Franka 和 Nero。**入口接通只是第一步，真正影响迁移的是上层技能如何解释工具位姿和夹爪状态。** [Pipette 机器人注册表](E:/Pipette/Scripts/Robot/robot_registry.py:347) · [换臂函数](E:/Pipette/Scripts/Data/task_registry.py:233) · [现有实验入口](<E:/Coding Agent/generalization/run.py:44>)

## 跨机械臂模块怎么实现

| 改动 | 现有代码里的问题 | 建议实现 |
|---|---|---|
| **统一工具中心点（TCP）** | `MotionSkills` 已能读取工具点偏移，但当前只补偿平移。Franka 与 Nero 使用不同的末端参考点，现有旋转命令绕末端参考点执行，夹持中心会随偏移扫动。 | 为每个工具标定从法兰到 TCP 的完整位姿，统一接近轴和夹爪闭合轴。任务程序指定 TCP 的目标位置和姿态，由适配层换算成各机械臂的末端命令。对准时可以绕 TCP 旋转，保持夹持中心的位置。 [工具点补偿](<E:/Coding Agent/modular/skills.py:90>) · [现有旋转命令](<E:/Coding Agent/ablation/bridge.py:239>) |
| **统一夹爪状态** | 共享技能用单指位移 `0.035 m` 判断是否已张开，并把关节读数求和当作开口。Nero 的双指读数一正一负，现有代码取绝对值后适配了这个约定。xArm7 使用单个旋转驱动关节，读数的含义又不同。 | 适配层提供统一的张爪、闭爪和实测张开状态。只有做过几何标定的夹爪才输出以米计的开口。抓稳继续用短抬升后的物体随动确认，夹爪开口和力矩作为辅助证据。 [夹爪判断](<E:/Coding Agent/modular/skills.py:115>) · [xArm7 夹爪定义](E:/Pipette/Scripts/Robot/robot_registry.py:267) |
| **共享控制流程，保留机型差异** | Franka 和 Nero 分别初始化仿真，但已经共用大部分 IK、轨迹和跟踪检查。Nero 需要额外的重力补偿和姿态收敛等待，锥形瓶任务也遇到了关节可达性限制。 | 新入口复用 Pipette 的会话创建、关节查找和评估器。机型配置记录工具标定、运动限位和支持的动作，控制器只在确有差异的地方分流。先用完整 TCP 位姿检查接近、夹持和抬升路径，分别记录不可达、跟踪失败和夹持失败。 [仿真会话](E:/Pipette/Scripts/Server/isaaclab_env_module.py:228) · [共享 IK](<E:/Coding Agent/modular/bridge.py:264>) |

上层可以直接复用现有的 **RGB-D 选点、任务步骤组合和有限重抓**。我建议新增独立的跨臂运行入口，通过 `--task` 和 `--robot` 分别选择任务和机型，把每回合的机型配置、任务程序和布局一起留档。现有 `recovery.run.verify_base()` 会逐文件校验 v2，因此新实验可以沿用冻结版本的审计方式，单独记录跨臂实现的版本。 [RGB-D 定位](<E:/Coding Agent/modular/perception.py:7>) · [重抓调度](<E:/Coding Agent/recovery/control.py:74>) · [冻结版本校验](<E:/Coding Agent/recovery/run.py:27>)

## 怎样验证真的实现了泛化

1. **先做 Franka → Nero 的取试管。** 用 Franka 建立基线，在 Nero 上先用空载动作校验 TCP、夹爪和可达范围。随后运行同一套取试管程序和恢复规则，使用相同的物体布局、固定视角和原始评估器。两台臂都从当前图像重新定位，换臂时只替换机器人配置。
2. **再用 xArm7 验证接口。** xArm7 的夹爪驱动方式与前两台不同，适合检验共享技能是否还依赖双指直线位移。接通后加入**离心管放天平**，覆盖抓取、搬运和释放，并保留现有的松爪后稳定验证。 [放置结果判定](<E:/Coding Agent/generalization/run.py:88>)
3. **把直接迁移和现场适配分别计分。** 直接迁移组冻结任务程序和恢复规则，新臂只做与任务无关的标定。现场适配组允许模型根据失败证据改程序，记录改动和耗时，再到独立位置复测。首轮可先用每任务 10 个配对位置，三台臂、两个任务共 60 个正式回合。逐机型、逐任务报告成功数，并保留不可达和失败回合。若另测三台臂的共同可达区域，应在正式测试前固定布局并单独报告。

CaP-X 的 §2 和 §4.3 支持把任务空间原语与机器人执行接口分层，论文也明确说明了从单臂到双臂需要调整控制原语。WetRobo 的 §III-B 则提供了现场适配的对照思路。两间实验室使用同型 Piper 臂，但夹爪、相机和环境不同，Agent 在两地分别调整程序后，瓶盖任务各通过 10/10。这两篇论文对应了你可以分别回答的两个问题：**同一程序能否直接换臂，以及直接迁移失败后，Agent 能否用现场证据修好。** :codex-file-citation{path="C:/Users/jhb/Desktop/论文new/模型/Cap-X.pdf" purpose="source"} :codex-file-citation{path="C:/Users/jhb/Desktop/论文new/模型/WetRobo.pdf" purpose="source"} [CaP-X 论文页](https://proceedings.mlr.press/v306/fu26u.html) · [WetRobo 论文页](https://arxiv.org/abs/2609.18435)

本次完成了源码审阅、三种机器人预设的离线核查和 11 项相关单元检查。当前 Windows 环境缺少完整测试依赖和项目使用的 Isaac Sim 运行入口，跨臂仿真仍待验证。这一轮只做分析，未修改代码。