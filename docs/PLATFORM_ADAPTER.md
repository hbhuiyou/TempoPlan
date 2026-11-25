# 接入一个仿真平台

将平台的仿真 SDK 放到平台分支。Base 的公共控制器只依赖 [适配器接口](../robot_base/adapter.py)。平台要提供以下方法：

| 方法 | 平台职责 |
|---|---|
| `dt` | 控制周期，以秒计。若一次控制周期包含多个物理子步，所有子步的合计时长等于此值。 |
| `read_state()` | 返回测量的世界系末端位置、姿态、最大归一化关节速度，以及可用的归一化夹爪开度。执行读取时仿真保持在当前步。 |
| `step(command)` | 执行一周期。把世界系末端目标和前馈转换给平台自己的笛卡尔驱动或关节求解器。平台负责工作空间、关节限位、动作超时和碰撞保护。 |
| `stop_motion()` | 清除运动前馈并安全保持。在成功、跟踪保护、超限和适配器异常后都可能调用。 |
| `set_gripper(closed=..., remaining_sim_s=None)` | 有夹爪的平台另外实现。多步动作应使用 `remaining_sim_s` 逐步检查回合预算；平台负责动作完成判据、限值和耗时记录。 |

位置用米，速度用米/秒，角度用弧度，旋转四元数用 `w,x,y,z`。末端和工具姿态是各自坐标系到世界坐标系的旋转。关节速度利用率是各关节 `abs(实测速度)/速度上限` 的最大值。夹爪按标定开度归一化，1 表示张开，0 表示空爪闭合参考位。无夹爪适配器返回空序列。影响跟踪保护的安全限制由仿真平台落实。

## 谁决定机械臂怎么动

模型或任务代码根据本回合观测，明确发出目标位姿、位移、转角、速度、保持时间和夹爪动作。多个航点由调用方按顺序逐个发出。Base 用相同的 TCP 插值和误差反馈执行这些命令，跟踪误差变大时可以减速。平台把下发的目标转换成自己的驱动指令，落实关节、速度、工作空间和碰撞保护。遇到使命令无法执行的限制，平台应抛出 `MotionLimitError` 并说明原因，由调用方根据新观测决定下一步。平台适配器应保留请求的 TCP 目标和动作顺序。

| 公共动作 | 由模型或任务代码指定的内容 |
|---|---|
| `capabilities()`、`read_tcp_pose()` | 读取当前可调用动作、速度上限和实测 TCP 位姿 |
| `move_tcp_pose(...)` | 绝对 TCP 位置、姿态和最大速度 |
| `move_relative(delta_world_m, ...)` | 世界系平移量，保持实际起始朝向 |
| `rotate_relative(rotation_vector_world_rad, ...)` | 世界系轴角，绕当前 TCP 旋转且保持 TCP 位置，单次旋转幅度小于 π |
| `hold(seconds)` | 保持当前位姿的仿真时间，实际时长按控制周期向上取整 |
| `open_gripper()`、`close_gripper()` | 显式打开或闭合，返回实测开度。有夹爪的平台初始化时传入 `gripper=adapter` 或单独的夹爪适配器 |

## 控制 TCP

`tool` 是末端到工具中心点的刚体变换。下面使用已实现的仿真适配器 `adapter` 和该平台标定得到的 `tool`。在已审核有安全余量的空载场景中做小位移探针。

~~~python
from robot_base.controller import ContinuousController

arm = ContinuousController(adapter, tool)
position, orientation = arm.read_tcp_pose()
probe = position.copy()
probe[2] += 0.01
result = arm.move_tcp_pose(
    probe, orientation, speed_m_s=0.05, motion_context="empty"
)
if not result["settled"]:
    raise RuntimeError(result["settling_stop_reason"])
~~~

在固定周期里，控制器重复计算目标 TCP、转换为末端目标、推进物理步、读取实际位姿，再按误差调整轨迹速度。返回物理轨迹时间、收敛时间、结束原因和采样误差。调用方依据这些字段判断动作是否完成，并把测量结果和平台评估证据一起保存。

`MotionContract.path_position_limit_m` 默认在轨迹位置偏差超过 40 毫米时停止当前动作并报告实测偏差。轨迹偏差、终点超差、收敛窗口耗尽和保持漂移都允许策略用新观测在同一回合恢复。平台超限仍通过 `MotionLimitError` 报告，由回合终止逻辑处理。

`motion_context` 支持 `empty`、`contact_possible`、`visually_held` 和 `unknown`。声明空载前应审查场景并确认夹爪打开。闭爪后使用 `contact_possible`，取得当前抬升图像并确认持物后才使用 `visually_held`。夹爪开度和 TCP 稳定用于控制收敛，最终夹持判据由任务层验证。

## 接入后的检查顺序

1. 核对基座、关节与末端链接，确认轴、尺度、关节方向和限值。用小范围关节运动核对位置与 Jacobian。若 SDK 返回质心 Jacobian，可用 `jacobian_at_point` 平移到受控参考点。
2. 标定完整的末端到 TCP 平移和旋转，做空载平移、返回、原地旋转和恢复。夹爪模式另测打开、闭合和可恢复性。保存配置、控制版本、实测误差及日志。
3. 为每台已标定相机提供 `K`、`position_world_m`、`quat_world_from_optical_wxyz` 和 `depth_m`。观测的 `measurement_id` 由 `RobotSession` 生成。光学轴定义为右、下、前，深度取 Z。`depth_m` 接受二维 NumPy 数组或归档文件路径。相机名字由平台决定，提供深度及外参的视角可用于定位。
4. 当工具、驱动、周期、控制代码或资产改变时，重新检查相关标定。通过空载检查后，另做有图像证据的持物响应和任务验证。

[planning.py](../robot_base/planning.py) 提供固定基座、串联旋转关节的离线模型与有界 IK。模型输入来自自身关节和连杆原点 Jacobian；一次求解只证明该数值解在关节约束内，碰撞和任务成功由仿真检查。

## 观测与回合接口

- 提供 `camera_views`、`sim_time_s()` 和 `capture(views)`。捕获返回以视角名为键的字典，每个视角可提供 `rgb`、`depth_m` 和标定参数。图像和机器人状态取自同一仿真步，读取时保持仿真时钟稳定。
- 正式运行器调用 `reset(layout_id, episode_directory)` 加载布局。平台可以在该回合目录保存图像和深度证据，`capture()` 返回实际文件路径。不同观测使用不同路径，便于通过日志及最终审核追溯。
- `evaluate()` 返回至少包含 `passed` 和 `reason` 的字典，保持物理时钟稳定。平台在发生可解释的启动或通信故障时抛出 `InfrastructureError`。超出运动能力时使用 `MotionLimitError`，用于在动作反馈中标明限制。
- 实现 `task_deadline_s(layout_id)`，直接读取原生任务配置并返回秒数，读取过程保持场景不变。接入检查和 `Experiment.run()` 都要求此接口，并在重置前校验已声明的时限。
- 力控和接触感知通过显式的 `ForceAdapter`、`ContactAdapter` 提供。力控命令以世界系单位方向、牛顿、最大行程和最大仿真持续时间表达，平台负责逐步落实限制。接触读数只包含允许公开的传感器数据。
- 支持关节姿态约束的平台声明 `supports_joint_posture = True`，逐步检查笛卡尔命令携带的 `joint_bounds_rad`。每条约束为关节名和弧度上下限，目标受限时返回明确原因。

公共 TCP 和保持动作会在下一物理步超出回合预算前停止。力控请求时长会按剩余预算截断。夹爪适配器接受会话传入的 `remaining_sim_s`，空载标定等未设置回合时限的调用传入 `None`。夹爪和力控若在平台内部执行多个物理步，平台负责逐步落实回合预算。公共层会将超时的调用记为失败。接口用法见 [运行示例](WORKFLOW.md)。

## 引擎与执行模型

Base 不导入任何仿真引擎。适配器是唯一接缝。上面列出的方法在 MuJoCo、Isaac Sim 等引擎上含义相同，单位都是秒、米和弧度。以下信息由平台分支声明，写进实验模板的 `spec.condition.platform`：

| 维度 | 可选值 | 说明 |
|---|---|---|
| `engine` | `mujoco`、`isaacsim`、其他 | Base 不根据引擎切换行为，只用于报告和复现条件。 |
| `control_dt_s` | 秒 | 必须等于一次 `step()` 推进的仿真时间；若一次控制周期包含多个物理子步，合计时长等于此值。 |
| `determinism` | `bitwise`、`statistical`、`unknown` | 由平台声明。Base 不宣称位级确定性；GPU 物理通常只能声明统计可复现。 |
| `launch_model` | `in_process`、`subprocess`、`rpc` | 适配器可以直接在进程内调用引擎，也可以连接子进程或 RPC 桥；Base 只调用适配器方法。 |

跨引擎的共同约束：`sim_time_s()` 在同一回合内单调；`capture()` 和 `evaluate()` 不推进时钟；子进程或 RPC 适配器应把等待时间排除在仿真时间之外，并在回合记录中注明墙钟开销。引擎自带的启动参数、渲染选项和资产加载方式留在平台分支，不进入 Base。

## 双臂场景

为每臂提供独立的机械臂适配器、工具变换和标定记录。两臂连接同一个场景适配器，由它提供唯一的物理时钟、同步观测、场景重置和任务评估。一臂执行笛卡尔或夹爪动作时，场景适配器更新当前臂、保持另一臂的位姿和夹爪指令，每个控制周期只推进一次场景。平台应对两臂一并检查运动限制和臂间碰撞，并在内部多步动作中落实回合时限。

双臂策略通过 `DualRobotSession` 选择当前活动臂。两臂的状态和相机图像共享同一观测号，也共用平台的单回合预算。接入和计划示例见[双臂固定与装配模板](DUAL_ARM_WORKFLOW.md)。
