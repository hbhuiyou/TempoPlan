# 双臂固定与装配任务模板

模板提炼自 `Base-AutoBio` 的双臂旋紧示例。采用一臂固定工件、另一臂操作配合件的流程，适用于平台分支的对轴接合和装配任务。机器人型号、资产、相机、螺距、时限和原评估器由平台分支提供。

## 接入和标定

- 两臂各有一个 `ContinuousController`。例如用 `fixture` 表示固定臂、用 `assembly` 表示装配臂，场景、RGB-D 观测、时钟和评估器由两臂共用。一臂执行时，平台保持另一臂的位姿和夹持并检查臂间干涉。
- 在检查过的空载布置里分别运行 `calibrate()`，使用各臂的工具变换、驱动身份和探针设置。把两份 `qualification.json` 及配套探针记录保存到各自的目录。
- 用 `Experiment.create(..., qualification=qualifications)` 创建实验。资格路径、`Experiment.run(..., arm=controllers, identity=identities)` 中的控制器和身份使用相同臂名。需要夹持的任务声明 `require_gripper=True`。两个阶段和两只机械臂共用平台原任务时限 `original_deadline_s`。

## 在每轮观测中决定动作

| 阶段 | 由策略填写并核验的内容 |
|---|---|
| 固定工件 | 在同步 RGB-D 中定位工件和夹持点。选择固定臂的接近、抓取和抬升动作。看新图确认持物、工件开口或接合轴方向。 |
| 抓取配合件 | 从当前观测定位配合件。由装配臂抓取、抬升并核对夹持和接合面的方向。平台保持固定臂。 |
| 对轴 | 使用当前图像和双臂实测 TCP 估计偏心、轴向距离、接近方向和两臂间隙。由策略明确指令到达预接合位姿。 |
| 接合 | 每次提交一段经观察决定的动作。在需要旋紧时，将转动和轴向推进合为一个 TCP 目标。每段执行后观察偏轴、滑移、接触情况和剩余时间，再决定下一段。 |
| 释放和退出 | 根据任务约束选择释放顺序，明确为每臂发出退离指令。最终检查两臂都已退出，物件仍在目标位置并保持稳定。 |

`session.capabilities()` 返回每个臂可用的动作和速度上限。`observe(views)` 返回双臂的 TCP、实测开度和共用的 `measurement_id`。一个测量号用于一臂的一条指令或显式计划。换臂、继续下一段或重抓前取得新观测。每臂的闭爪次数分别计入上限，两臂动作、退出和稳定核验共用同一回合时限。收到 [TCP 恢复状态](WORKFLOW.md#观察执行和反馈) 时，用新观测在原手臂上执行一条 TCP 动作。恢复成功后再换臂或继续计划。

## 使用 Python 模板

复制或导入 [双臂装配示例](../examples/dual_arm_assembly.py)。策略模板把当前能力、观测和前一计划的反馈交给 `decide`。平台分支实现 `decide`，实际查看当轮图像，记录测量号、图像、动作理由和当前阶段，再返回 `ArmPlan(arm, actions)`。阶段及动作参数由调用方按任务和当轮观测选择。完成退出与稳定检查后返回 `None`，由实验运行器调用原评估器和审核器。

~~~python
from examples.dual_arm_assembly import ArmPlan, DualArmAssemblyPolicy, axial_step
from robot_base.experiment import Experiment

# 在 decide() 内，确认持物并审核当前同轴接触后，构造一段旋紧动作。
def make_engagement_plan(observation, axis, turn_rad, advance_m, linear_speed, angular_speed):
    action = axial_step(
        observation, arm="assembly", axis_world=axis, turn_rad=turn_rad,
        advance_m=advance_m, speed_m_s=linear_speed, angular_speed_rad_s=angular_speed,
    )
    return ArmPlan("assembly", [action])

policy = DualArmAssemblyPolicy(decide, views=selected_camera_names)
experiment = Experiment.create(
    directory, project_root, spec,
    source_files=frozen_source_files, qualification=qualifications,
)
options = dict(arm=controllers, platform=platform, identity=identities, policy=policy, review=review)
episode = experiment.run("development", declared_development_layout, **options)
if episode.get("score", {}).get("success_within_original_deadline"):
    experiment.run("test", declared_test_layout, **options)
~~~

`axis` 是当前观测确定的世界系轴。旋紧时，如已确认螺纹规格，可用每圈轴向推进量乘以转过的圈数估计本段位移，再根据当前深度与配合状态校验。转角和轴向位移的符号依据实际轴方向和螺纹旋向。若旋转中心和当前 TCP 不重合，任务层先根据当前位姿计算完整目标，再直接发出 `move_tcp_pose`。

在 `frozen_source_files` 中列出所用的 `robot_base/` 源码、适配器、模板、决策代码、模型提示词和布局配置。实验冻结会同时保存两臂的资格与探针。最终稳定性需要两个仿真时刻的图像时，由策略在剩余预算内显式发出保持动作并保存前后图像。最终审核只读取观测与证据，提供实际判定及证据路径。正式测试从预先声明的新布局中选择，沿用冻结的 90/10 决策规则和平台原时限。

用仓库单元测试验证共用时钟、换臂测量号、运动保护、双臂证据冻结和轴向装配指令。具体平台还需要在仿真中验证碰撞保护、夹持稳定性和原评估器。
