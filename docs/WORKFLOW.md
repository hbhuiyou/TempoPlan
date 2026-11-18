# 统一运行示例

平台分支实现 [平台接入接口](PLATFORM_ADAPTER.md)，并提供 `adapter`、工具变换 `tool`、配置身份 `identity` 和任务评估器。把以下代码放在平台分支自己的入口文件，使用该平台的布局编号和判据。

## 空载标定

AutoBio 的两种本地入口及命令见 [AutoBio 本地复现](AUTOBIO.md)。标定完成后可先开发取得自己的成功回合，也可直接使用 `experiment.freeze(policy=policy)` 冻结提供的代码再测试。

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

从图像选目标时，用 `point_from_pixel()` 或 `point_from_region()` 得到世界坐标和来源 `measurement_id`。同一观测令牌用于一次显式动作或一个完整计划。仿真步已推进、令牌已使用或获取了新观测时，旧令牌会失效。抓取失败后，调用方重新观测并决定是否在声明的上限内重试。

`execute_plan()` 按给定列表执行，首个失败之后结束该计划和当回合的动作权限。可使用 [组合动作](../robot_base/actions.py) 的 `grasp_actions()` 或 `release_actions()`，由模型填写接近、抓取、放置与退离坐标，填入姿态和速度。夹爪闭合之后仍要明确发出抬升动作并看图确认；释放后核对退离和稳定。动作反馈包含请求参数、观测号、起止实测 TCP、物理用时、执行状态和停止原因。

## 开发、冻结和独立测试

先创建实验并记录条件，随后允许开发。用同一个 `policy` 入口完成整批正式测试。在预先声明的参考范围内，先依照可比成功案例形成主要判断，再用失败案例核验风险或辅助微调。每轮根据当前观测计算目标和参数，并在冻结的模块范围内选择。参考方式见 [任务开发与独立测试](DEVELOPMENT_AND_TESTING.md#参考回合的-9010-决策优先级)。

~~~python
from robot_base.experiment import Experiment, ExperimentSpec, VisualReview

spec = ExperimentSpec(
    development_layouts=("dev_00",), test_layouts=("test_00", "test_01"),
    original_deadline_s=7.0, development_budget_s=30.0,
    required_verdict="goal_verified", require_gripper=True,
    condition={
        "model": "declared-model", "prompt_revision": "v1", "evaluator_revision": "v1",
        "case_reference": {
            "mode": "rolling_completed", "decision_priority": "90/10",
            "success_role": "primary_judgment", "failure_role": "risk_review_and_refinement",
        },
        "allowed_control_modules": ["move_relative"],
        "online_parameter_rules": {"delta_world_m": "用当前观测确定"},
    },
)
experiment = Experiment.create(
    "results/run_001", ".", spec,
    source_files=["platform_entry.py", "platform_config.json", "layouts.json", "prompt.md"],
    qualification=qualification,
)

def review(observe):
    observation = observe(["inspection"])
    # 交给独立审核人或已声明的审核器，等待实际结论和回合目录中的图像文件。
    verdict, paths = independent_reviewer(observation)
    return VisualReview(verdict, tuple(paths), "independent")

parameters = dict(arm=arm, platform=adapter, identity=identity, policy=policy, review=review)
development = experiment.run("development", "dev_00", **parameters)
if development.get("score", {}).get("success_within_development_budget"):
    for layout_id in spec.test_layouts:
        experiment.run("test", layout_id, **parameters)
print(experiment.summary())
~~~

每个回合保存 `episode.json` 和动作、观测日志 `events.jsonl`。独立评估器返回原有任务判据是否通过，审核函数只接收观测入口，提供真实视觉结论和可追溯证据。策略只接收公共会话。独立的进程或文件权限可进一步隔离同账户下的私有评估数据。实验汇总分别显示开发墙钟、正式测试墙钟、计分、未完成、基础设施失败和 Wilson 95% 区间。
