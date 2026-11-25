# 从目标到任务开发：Agent 使用指南

整理日期：2026-11-15。根目录：`/root/Coding Agent`。全部实验仅限 Isaac Sim。

## 1. 本项目让 Agent 做什么

目标是比较不同 Agent 使用同一模块库完成任务的能力。Agent 的工作重点是：理解任务、根据图像选点、理解几何参数、组合已有技能、分析失败、修正任务参数，然后验证泛化。

复现已提供的冻结代码时，可直接使用第 6 节的准备与测试入口。代码发布包含模块、任务配方和配置；复现者自行生成本次运行的观测、分析和结果。

例如“抓试管”应组合：

```text
读取模块 → 当前图像辨认管口 → RGB-D 计算位置
→ 选择抓取偏移与姿态 → 接近 → 下降 → 闭爪 → 抬升 → 保持
→ 审图确认 → 原评估器核验
                 ↓ 空抓且允许恢复
             退离、张爪 → 新图定位 → 修正参数 → 第二次抓取
```

已有模块负责反投影、TCP 换算、运动学、轨迹执行、夹爪控制和日志。不要将“组合一个新任务”理解为“重写这些底层模块”。

本次交付的是文档协议与记录模板。现有代码不是一个能接受任意自然语言、连接任意模型并批量测试全部任务的统一服务。下面明确列出了可直接复用的入口和仍需任务适配的部分；Agent 必须实际执行后才能报告完成。

## 2. 快速查阅

| 要解决的问题 | 阅读入口 |
|---|---|
| 有哪些模块、具体参数是什么意思 | [MODULES.md](MODULES.md) |
| 如何比较 DeepSeek 与其他 Agent 的开发回合、用时和成功率 | [EVALUATION.md](EVALUATION.md) |
| 如何让 Agent 以后只接收目标 | [PROMPT.md](PROMPT.md) |
| 每个实验如何记录 | [experiment.template.json](experiment.template.json) |
| 当前跨臂后端与新机械臂接入 | [跨臂资料](../../archive/cross_robot/README.md)、[当前运动资格入口](#可选的-tcp-运动资格) |
| 旧多任务技能及重抓 | [任务入口](../../pipette_tasks/README.md)、[历史恢复说明](../../archive/recovery/README.md) |

## 3. 先选择兼容的执行路线

| 路线 | 适合情况 | 现有入口及边界 |
|---|---|---|
| A：统一 TCP 后端 | 抓试管、不同机械臂之间的能力比较 | 当前抓取试管任务通过 `platform_adapter.cross_robot.control` 调用 TCP 后端。 |
| B：历史多任务技能后端 | 复用已开发的关盖、培养皿、移液枪等组合 | `generalization` + `recovery` + `modular`；历史入口绑定原实验账本和结果位置，不要直接用于新 Agent 正式比较。复用库，在独立实验目录建立薄入口。 |
| C：近期任务开发辅助层 | 培养皿放入、移液枪放架、水浴锅诊断 | 历史 `redevelopment` 源码见[归档](../../archive/README.md)，当前任务列表见[任务入口](../../pipette_tasks/README.md)。 |

新 TCP 桥接器明确拒绝旧 `move_relative`、`move_continuous`、`rotate_tool`、`push_relative`、`force_push` 指令。不能把 `MotionSkills.grasp()` 直接接到它上面。选 A 就复用 `pickup_commands`、`move_tcp_pose`、新状态结构；选 B 就使用旧技能接口。不同后端的结果应分组报告。

## 4. 收到目标后的完整流程

### 第一步：开始任务计时并建立独立实验

在首次阅读任务相关模块、分析目标之前，记录 `development_started_at`。环境的公共安装可以提前完成并另列开销；分配任务后的阅读、找模块、看图和调试均计入开发时间。

建立项目内独立目录，例如：

```text
experiments/<experiment_id>/
  experiment.json           # 从模板填写，先声明模型、条件、预算与测试数量
  module_reuse.md           # 需求 → 已有模块 → 参数 → 选择理由
  task_config.json          # 任务几何参数，不存某次布局的绝对目标位置
  task_adapter.py           # 调用现有模块的任务组合，可按需创建
  events.jsonl              # UTC 时间、阶段、暂停/恢复、失败及修改原因
  freeze.json               # 首次成功后冻结的策略与配置哈希
  report.md                 # 最终结果
results/agent_benchmark/<experiment_id>/
  calibration/...           # 标定，不计任务回合
  dev/...                   # 全部开发回合，失败不覆盖
  test/...                  # 冻结后正式测试
```

目录与模板是协议约定，不代表已有程序会自动创建或汇总它们。实验 Agent 或公共实验调度器负责填写和核对。

### 第二步：把目标映射成已有模块

先写 `module_reuse.md`，至少包含：

| 子目标 | 应优先选择的模块 | 本任务需要确定的值 |
|---|---|---|
| 获得目标位置 | `modular.perception` | 当前像素/区域、相机、深度是否有效 |
| 抓取试管 | `cross_robot.recipes.pickup_commands` 或兼容后端的 `MotionSkills.grasp` | 管口下偏距离、接近间隙、方向、速度 |
| 夹持证明 | 已有抬升、保持、视觉评估 | 抬升高度、保持时长、真实 `held` 结论 |
| 放置物体 | `MotionSkills.place` 或 TCP 动作组合 | 目标支撑面、物体与工具偏移、退出方向 |
| 空抓修正 | `cross_robot.control` 或 `recovery.control` | 新选点、修正方向、剩余次数和时间 |
| 狭窄搁板 | `redevelopment.clearance.shelf_clearance` | 当前搁板上下界、物体尺寸、进入部件 |

若已有成功任务配方，默认先读并复用配方。若研究目标是“只给基础模块，让 Agent 独立规划”，应在实验开始前统一隐藏成功配方和相关历史结论；该条件必须与“提供配方”分开比较。

### 第三步：检查能力与机械臂适配

读取 `capabilities`、机器人自身状态与工具配置；使用资格记录时核验其来源和匹配情况。

- 位置以米、角度以弧度、四元数按 `w,x,y,z`。
- 新接口操作 TCP；旧接口多数移动的是手掌参考点。不要混淆。
- 更换机械臂时提供自身关节、单位、限位、基座、驱动及完整 EE→TCP 变换，不复制另一台臂的增益。
- 冻结代码测试支持直接运行连续 TCP 任务。`--qualification` 可选；显式提供时会检查硬件、源码和证据，抓取任务要求夹爪检查通过。
- 自身运动学模型与 IK 可复用，但通过 IK 不代表无碰撞或能抓住。

需要检查新环境适配时，可在本地生成运动资格并记录来源。标定与任务开发分别计数，排查耗时按实验计时规则记录。

### 第四步：根据当前图像计算目标

模型负责在真实图像中选像素，代码负责计算三维坐标：

```text
p_camera = depth × inverse(K) × [u, v, 1]
p_world  = R_world_from_camera × p_camera + camera_position
p_grasp  = p_world + 本任务声明的几何偏移
```

相机深度的定义是光学轴 Z，不是相机到点的欧氏距离。空心管口中心可能看到背景，应使用紧致区域或真实表面点；不能把背景深度当成管口深度。不同观测的图像、深度和外参须一致。

新位置必须重新选点和计算。可复用“管口下方 25 毫米”这种几何参数，不能复用某次测得的世界坐标。参数有来源和适用范围，不保证任意试管都适用。

### 第五步：开发任务组合与有限修正

开发仅使用 dev 布局。使用当前观测生成动作，并保存选点、参数、理由、执行结果和源码哈希。

每个回合最多两次真实抓取。第一次闭爪后先抬升审图：

- `held`：确认物体随工具移动，继续搬运或保持。
- `empty/lost`：若无运动执行异常且预算允许，复用恢复流程，退离张爪，再从新图定位并说明修正。
- `uncertain`：补充观察；仍不确定则保守结束，不能改写为成功。
- 跟踪保护、关节限位等执行异常：保存失败并结束回合；修改任务方案后开启新回合，不清除错误标志。

次数限制由所选调度层实施。`redevelopment.actions.assess_grasp` 只记录结论，不自动执行退离或限制次数；使用该辅助层时，任务适配器须显式执行既定恢复规则。

第一版就成功时，记录 1 个开发回合和实际花费时间，不人为增加开发修改。开发达到预先声明的资源上限还未成功时，报告未成功及已用资源，首次成功用时保持空值。

### 第六步：首次成功立即冻结

首次成功要求：原任务几何/稳定判据通过、无执行错误、任务所需最终视觉证据通过。放置需确认物体已释放、工具退出且稳定；物体仍在夹爪里不能算完成。

保存首次成功回合、时间戳、开发次数、开发总用时，然后冻结任务配置、任务适配器、共享源码、工具/驱动配置、提示词、模型/推理设置、感知方案和评测规则。不要只冻结一个脚本。

开发与测试均须在平台原始时限内完整成功。超时回合保留为失败。首次成功计时止于完成核验，不包含随后正式测试。测试中发现问题可以另开开发阶段和新冻结版本，原版本全部测试结果保留。

### 第七步：正式测试与报告

按 [EVALUATION.md](EVALUATION.md) 在预先生成的独立新布局上执行声明数量的回合。每个布局一次完整任务。同回合重抓规则和配置保持冻结，模型根据当轮观测选择模块、动作顺序和调用参数。

输出：开发回合、至首次成功用时、正式成功数/总数、原时限内成功率、仿真执行时间、端到端用时、模块复用清单及失败分类。没有执行的项目写“未测”。

## 5. 抓试管的真实现有入口示例

以下演示当前已有抓试管管线，不是新的 Agent 对比实验，也不是新盲测布局。正式比较使用独立实验目录和统一的新布局；不能直接把历史布局叫作未知样本。

在项目根目录启动，替换唯一实验 ID 和回合名；需要可访问 GPU 的执行环境：

```bash
cd '/root/Coding Agent'
export PYTHONDONTWRITEBYTECODE=1
/isaac-sim/python.sh -m pipette_tasks prepare \
  --study results/UNIQUE_EXPERIMENT --model MODEL_AND_DEPLOYMENT
/isaac-sim/python.sh -m pipette_tasks.pick_up_the_tube development \
  --study results/UNIQUE_EXPERIMENT
```

可在 `prepare` 时通过 `--qualification` 指定复现者自己的运动资格。启动器输出 `ready` 中的回合路径后，实际查看图像并调用控制接口。

交互分步进行，`RUN` 替换为启动输出的回合目录。CPU 侧使用具有 NumPy、SciPy、Pillow 的 Python；依赖不齐时可用已验证的 Isaac Python。

```python
from platform_adapter.cross_robot.control import observe, execute

packet = observe(RUN)
print(packet['panel'])
# 此时必须使用 Agent 的图像工具实际打开 panel；不能直接跳到下一行。
```

看图后另一次调用：

```python
# view/u/v/x0/y0/x1/y1 均由本回合实际图像获得，不能填历史选点。
packet = execute(
    RUN, stage='pickup', reason=实际看图后的定位与动作理由,
    target={'view': view, 'pixel': [u, v], 'box': [x0, y0, x1, y1]},
)
# 检查 execution_error，并实际查看返回 panel。
```

再根据新图调用 `execute(RUN, 'assess', reason=..., verdict='held')` 或真实的其他结论。如果是空抓，调度层退离张爪后返回新图，再使用 `stage='retry'` 和新选点；最后重新观察和审图，用 `platform_adapter.review.finish(RUN, 'task_complete', reason=...)` 提交实际结论。启动器随后保存最终结果并退出。

`observe()` 返回 `panel/robot/phase`，不直接返回测量 ID；测量 ID 保存在 `controller_state.json`。标准 `execute` 自己处理它，不要从返回值臆造字段。示例中的省略号和中文变量是交互占位，不是可无人值守运行的策略。

## 6. 独立记忆与复现入口

每个 Agent 使用自身本次实验的会话记忆或独立文件记录形成经验。共享源码和任务配方属于共同基线，作者及其他 Agent 的历史结果默认不可见。实验开始时声明记忆保存方式与测试时的更新规则。90/10 表达成功经验优先、失败经验辅助的分析顺序；动作参数由当前观测和冻结规则确定。

`pipette_tasks` 为[五个已完成历史批次的 Pipette 任务](../../pipette_tasks/README.md)准备独立目录。`prepare` 从原生注册表读取时限，生成每任务一个 `dev_0` 和 100 个测试布局，保存本批模型条件和源码快照。开发证据来自各任务自己的 `development`。比较独立开发能力时，先完成第 4 节的自身开发与冻结流程。

为每个 Agent 和批次指定独立输出目录，在具备 Isaac Python 与 Pipette 环境的项目根目录执行下面的准备、开发命令。准备阶段冻结提供的代码并生成本次布局，全部开发与测试记录写入本次目录。

```bash
/isaac-sim/python.sh -m pipette_tasks prepare \
  --study results/UNIQUE_EXPERIMENT --model MODEL_AND_DEPLOYMENT
/isaac-sim/python.sh -m pipette_tasks.pick_up_the_tube development \
  --study results/UNIQUE_EXPERIMENT
/isaac-sim/python.sh -m pipette_tasks status \
  --study results/UNIQUE_EXPERIMENT
```

`development` 在任务自己的 `dev_0` 上运行开发回合，保留全部失败。首次完整成功后才允许在该任务入口执行 `test --index INDEX --study ...`。正式放行会核验该任务的 `freeze.json`、原生评估、动作及终态图像证据。每个任务生成独立的 `REPORT.md`。TCP 任务可在准备时指定复现者本地生成的 `--qualification` 文件。

每轮完成动作后，重新观察终态并实际查看图像，再用 `platform_adapter.review.finish` 提交结论。放天平使用 `released_and_stable`，其余四个发布任务使用 `task_complete`。未完成或不能确认时分别提交 `not_complete` 或 `uncertain`。

已有原始评估器可能返回笼统的 `timeout`：即使 0 次动作、0 秒仿真，主动结束未完成回合也可能得到此标签。分类必须结合动作轨迹、实际时间和异常，不能只看标签推断“因时限中断”。

## 可选的 TCP 运动资格

在独立目录启动抓试管的空载标定回合。启动后读取能力和场景图像，确认探针周围有安全余量。再从另一个终端运行资格检查，完成后关闭该回合。

```bash
/isaac-sim/python.sh -m pipette_tasks.pick_up_the_tube calibrate \
  --output results/MY_CALIBRATION
/isaac-sim/python.sh -m platform_adapter.cross_robot.qualification --run results/MY_CALIBRATION
/isaac-sim/python.sh -m platform_adapter.cap.call --exchange results/MY_CALIBRATION finish
```

资格文件为 `results/MY_CALIBRATION/qualification.json`。标定与开发、测试分别计数。
