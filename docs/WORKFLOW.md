# 统一运行示例

平台分支实现 [平台接入接口](PLATFORM_ADAPTER.md)，并提供 `adapter`、工具变换 `tool`、配置身份 `identity` 和任务评估器。把以下代码放在平台分支自己的入口文件，使用该平台的布局编号和判据。

## 最小任务骨架

从项目根目录执行 `python -m examples.minimal_task demo --directory results/my_first_run`。使用新目录或空目录，示例会自行生成标定、开发证据、冻结记录和测试报告。也可按阶段使用 `inspect`、`calibrate`、`development`、`test test_near`、`test test_far` 和 `status`，各命令使用同一个 `--directory`。`demo` 会将汇总写到 `run/summary.json`，并生成单任务台账 `run/REPORT.md`；`status` 会从现有回合生成最新汇总。二次开发时用本平台实现替换示例的 `MockPlatform`，并实现本任务的策略、评估和审图。

## 空载标定

在检查过安全空间的空场景中，模型或开发者指定探针方向和幅度。身份记录包含平台、机器人、适配器版本，以及实际资产、驱动和物理配置标识或哈希。

~~~python
from robot_base.controller import ContinuousController
from robot_base.qualification import calibrate, verify_qualification

arm = ContinuousController(adapter, tool, gripper=adapter)
qualification = calibrate(
    "results/calibration/arm_v1", arm, adapter, identity,
    translation_world_m=[0.0, 0.0, 0.01],
    rotation_vector_world_rad=[0.0, 0.0, 0.05],
    speed_m_s=0.05, angular_speed_rad_s=0.3,
    position_tolerance_m=0.005, orientation_tolerance_rad=0.03,
    gripper=True,
)
verify_qualification(qualification, arm, identity, require_gripper=True)
~~~

`probes.json` 保存实测动作、误差和夹爪开度。`qualification.json` 绑定配置、工具、控制周期、相关 Base 源码及探针哈希。标定覆盖探针姿态附近的空载响应。持物行为由新的任务回合评估。运动专用平台省略 `gripper=adapter` 并使用 `gripper=False`。

## 观察、执行和反馈

`session` 由运行器传入，也可在经验证的调试环境中直接用 `RobotSession(arm, adapter)` 创建。

~~~python
from robot_base.session import Action

def policy(session):
    capabilities = session.capabilities()
    observation = session.observe([capabilities["camera_views"][0]])
    # 在这里实际查看图像后选择动作。下面演示调用方明确指定的 1 cm 相对上移。
    result = session.execute(
        Action("move_relative", {"delta_world_m": [0.0, 0.0, 0.01],
                                 "speed_m_s": 0.05, "motion_context": "empty"}),
        measurement_id=observation["measurement_id"],
    )
    if not result["success"]:
        return
    # 再次观测后，由模型决定是否执行下一条指令。
~~~

从图像选目标时，用 `point_from_pixel()` 或 `point_from_region()` 得到世界坐标和来源 `measurement_id`。同一观测令牌用于一次显式动作或一个完整计划。仿真步已推进、令牌已使用或获取了新观测时，旧令牌会失效。

有回合预算时，单臂和双臂观测都返回 `remaining_sim_s`。模型据此为退离和稳定核验保留时间。

`execute_plan()` 按给定列表执行。每个计划最多闭爪一次，无法恢复的动作失败会结束该计划和回合的动作权限。可使用 [组合动作](../robot_base/actions.py) 的 `grasp_actions()` 或 `release_actions()`，由模型填写接近、抓取、放置与退离坐标、姿态和速度。闭爪动作完成后明确发出抬升动作并看图确认。若未夹住，只要剩余时限足够，就用新观测重新定位并提交重抓计划。释放后核对退离和稳定。动作反馈包含请求参数、观测号、起止实测 TCP、物理用时、执行状态和停止原因。

对含 TCP 运动的计划，可用 `execute_plan(actions, measurement_id=..., retry_endpoint=True)` 开启终点修正，双臂同时传原来的 `arm`。收到超差反馈后只提交一条校正动作，校正完成后可以按新观测继续未执行的步骤。若轨迹走完、实测末端和夹爪已稳定但终点超差，动作反馈保留实测误差并返回 `endpoint_retry_required`。先获取新观测，再在原任务剩余时间内用新测量执行修正，双臂仍使用原手臂。修正成功后可继续其他动作。轨迹或平台保护、超时和不稳定终点仍结束回合。

### 让外部 Agent 交互

完成本地 `inspect` 与 `calibrate` 后，可用 `python -m examples.minimal_task development --interactive --directory results/my_agent_run` 创建交互式实验。实验记录会保存交互模式，随后使用相同目录执行 `development` 或 `test` 即可继续。为新平台接入时，可复用 `AgentPolicy` 和 `exchange_files`，在每个回合自己的目录中交换消息。

- 打开 `agent/decision_000.request.json`，查看 `observation.cameras` 引用的实际 RGB，结合深度、位姿、剩余时间和 `previous_feedback` 决策。模拟示例以 PPM 文件表示合成的目标标记，平台接入时使用其可查看的 RGB 文件格式。
- 用原子写入提交同名 `.response.json`。填写当前 `measurement_id`、`viewed_images` 路径列表和 `reason`。下达动作时再提供 `actions`，每项为 `{"name": "公共动作名", "parameters": {...}}`。双臂另填 `arm`。结束策略时填 `"finish": true`。
- 需要启用定位修正时，在决策顶层填 `"retry_endpoint": true`，且 `actions` 只提供一条 `move_tcp_pose`。收到 `endpoint_retry_required` 后，从下一条请求读取新图和测量号，再提交同样启用修正的单条 TCP 动作。
- 根据 `review.request.json` 重新审图，提交 `review.response.json`，填写本次测量号、图像路径、理由和 `verdict`。示例任务的判定值为 `target_verified` 或 `target_unverified`。示例交互审核记为 `self_reviewed`。
- 等待回复的墙钟超时独立记录。平台在等待过程中保持仿真时钟，任务仍按平台原始仿真时限计分。

## 开发、冻结和独立测试

已有可核验首胜后，按[独立正式批次](TEST_BATCHES.md)声明新布局并在对应批次归档。下方示例演示从开发到原计划测试的基本接口。

先创建实验并记录条件。整批正式测试使用冻结的 `policy` 入口、模块实现、适配器和评估器。每轮根据当前观测自由选择现有模块、动作顺序和调用参数。参考案例的使用方式见 [任务开发与独立测试](DEVELOPMENT_AND_TESTING.md#参考回合的-9010-决策优先级)。

将[实验模板](experiment.template.json)复制为 `results/experiment.plan.json` 并填写实际条件。单臂的 `qualification` 填资格文件路径，双臂填臂名到资格文件路径的映射。使用新目录保存本次运行。

~~~python
import json
from pathlib import Path

from robot_base.experiment import Experiment, ExperimentSpec, VisualReview
from robot_base.io import write_json
from robot_base.report import write_task_report

plan = json.loads(Path("results/experiment.plan.json").read_text(encoding="utf-8"))
spec = ExperimentSpec(**plan["spec"])
experiment = Experiment.create(
    "results/run_001", ".", spec,
    source_files=plan["source_files"],
    qualification=plan["qualification"],
)

def review(observe):
    observation = observe(["inspection"])
    # 交给独立审核人或已声明的审核器，等待实际结论和回合目录中的图像文件。
    verdict, paths = independent_reviewer(observation)
    return VisualReview(verdict, tuple(paths), "independent")

parameters = dict(arm=arm, platform=adapter, identity=identity, policy=policy, review=review)
development = experiment.run("development", spec.development_layouts[0], **parameters)
if development.get("score", {}).get("success_within_original_deadline"):
    for layout_id in spec.test_layouts:
        experiment.run("test", layout_id, **parameters)

episodes = experiment.episodes()
summary = experiment.summary(episodes=episodes)
write_json(experiment.directory / "summary.json", summary)
write_task_report(experiment, task_id="your_task", label="任务名称",
                  summary=summary, episodes=episodes)
~~~

`source_files` 使用实际文件路径，列全任务所用的 Base 公共代码、任务入口、模块实现、平台适配器和评估器。每个回合保存 `episode.json` 和动作、观测日志 `events.jsonl`。独立评估器返回原有任务判据是否通过，审核函数只接收观测入口，提供真实视觉结论和可追溯证据。策略只接收公共会话。独立的进程或文件权限可进一步隔离同账户下的私有评估数据。实验汇总分别显示开发墙钟、正式测试墙钟、计分、未完成、基础设施失败和 Wilson 95% 区间。

分阶段执行时用 `Experiment("results/run_001", ".")` 打开已有实验。确认中断进程已停止后，用 `record_interruption(phase, layout_id, reason)` 登记中断，再重新提交该布局。首次成功已归档但自动冻结未完成时，用 `freeze()` 补做冻结。完成后运行上面示例的报告生成部分。

两只机械臂在同一场景交替操作时，可沿用每臂标定、原时限和冻结流程，使用[双臂固定与装配模板](DUAL_ARM_WORKFLOW.md)。
