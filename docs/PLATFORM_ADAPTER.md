# Integrating a simulation platform

Keep the simulator SDK in its platform branch. The shared Base controller uses the [adapter protocol](../robot_base/adapter.py). Implement the following:

| Method | Platform responsibility |
|---|---|
| `dt` | Control period in seconds. If one period contains multiple physics substeps, their total duration equals this value. |
| `read_state()` | Return the measured world-frame end-effector position and orientation, maximum normalized joint speed, and any available normalized gripper openings. Keep simulation at the current step while reading. |
| `step(command)` | Advance one control period. Convert the world-frame end-effector target and feedforward terms for the platform's Cartesian drive or joint solver. Enforce workspace and joint limits, action timeouts, and collision protection. |
| `stop_motion()` | Clear motion feedforward and hold safely. This can be called after success, a tracking stop, a limit violation, or an adapter exception. |
| `set_gripper(closed=..., remaining_sim_s=None)` | Implement this for a platform with a gripper. For multistep actions, check `remaining_sim_s` before advancing each step. The platform defines gripper completion, enforces limits, and records elapsed time. |

Use meters for position, meters per second for linear speed, radians for angles, and `w,x,y,z` for rotation quaternions. End-effector and tool orientations rotate their respective frames into the world frame. Joint-speed utilization is the maximum across joints of the absolute measured speed divided by that joint's speed limit. Normalize gripper opening against the calibrated range, where 1 is open and 0 is the empty-gripper closed reference. Adapters without a gripper return an empty sequence. The simulator enforces safety limits that affect tracking.

## Who decides how the arm moves

The model or task code specifies target poses, displacements, rotation angles, speeds, hold times, and gripper actions from current observations. The caller sends waypoints individually in order. Base uses the same TCP interpolation and feedback for these commands and can slow down as tracking error grows. The platform converts each target into its drive commands and enforces joint, speed, workspace, and collision protection. If a limit prevents executing a command, raise `MotionLimitError` with the reason. The caller decides what to do with a fresh observation. The adapter should preserve the requested TCP target and action order.

| Public action | What the model or task code specifies or reads |
|---|---|
| `capabilities()` and `read_tcp_pose()` | Read the available actions, speed limits, and measured TCP pose. |
| `move_tcp_pose(...)` | Specify the absolute TCP position, orientation, and maximum speed. |
| `move_relative(delta_world_m, ...)` | Specify a world-frame translation. Preserve the measured starting orientation. |
| `rotate_relative(rotation_vector_world_rad, ...)` | Specify a world-frame axis-angle rotation about the current TCP. Keep its position fixed and use an angle smaller than π. |
| `hold(seconds)` | Give the simulation time to hold the current pose. Round the actual duration up to the next control period. |
| `open_gripper()` and `close_gripper()` | Explicitly open or close and return the measured opening. Initialize with `gripper=adapter` or a separate gripper adapter. |

## TCP control

`tool` is the rigid transform from the end effector to the tool center point. This example uses an implemented simulation `adapter` and its calibrated `tool`. Run the small translation probe in an inspected unloaded scene with adequate clearance.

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

On each fixed control period, the controller calculates the target TCP, converts it to the end-effector target, advances physics, reads the measured pose, and adjusts trajectory speed from the error. It returns the trajectory and settling times in simulation, the stop reason, and sampled errors. Use these fields to determine action completion and save them with the platform's evaluation evidence.

By default, `MotionContract.path_position_limit_m` stops the current action when the trajectory position error exceeds 40 mm and reports the measured error. For path error, endpoint error, an exhausted settling window, or hold drift, the policy can recover with a fresh observation in the same episode. The platform reports limit violations through `MotionLimitError` for the episode runner to handle.

`motion_context` accepts `empty`, `contact_possible`, `visually_held`, and `unknown`. Inspect the scene and verify the gripper is open before declaring `empty`. After closing use `contact_possible`. Switch to `visually_held` once a current lift image confirms the object is held. The control layer uses gripper opening and TCP stability to check settling. Verify the actual grasp at the task layer.

## Integration checks

1. Verify the base, joints, and end-effector link, including their axes, scale, joint directions, and limits. Check positions and the Jacobian with small joint movements. If the SDK returns a center-of-mass Jacobian, move it to the controlled point with `jacobian_at_point`.
2. Calibrate the full end-effector-to-TCP translation and rotation. Probe unloaded translation, return, in-place rotation, and recovery. For a gripper, also test opening, closing, and recovery. Save the configuration, controller version, measured errors, and logs.
3. Provide `K`, `position_world_m`, `quat_world_from_optical_wxyz`, and `depth_m` for each calibrated camera. `RobotSession` generates the observation's `measurement_id`. The optical axes point right, down, and forward. Depth is optical Z. `depth_m` accepts a two-dimensional NumPy array or a path to archived data. The platform names the views. Views with depth and extrinsics can be used for localization.
4. Recheck affected calibration when tools, drives, control period, control code, or assets change. After unloaded checks pass, verify behavior while holding an object and validate the task with images.

[planning.py](../robot_base/planning.py) provides an offline model and bounded IK for fixed-base serial arms with revolute joints. The inputs come from the robot's own joints and link-origin Jacobians. An IK solve verifies a numerical solution within joint bounds. Use simulation to check collisions and task success.

## Observation and episode interfaces

- Provide `camera_views`, `sim_time_s()`, and `capture(views)`. Capture returns a mapping keyed by view name. Each view can supply `rgb`, `depth_m`, and calibration parameters. Images and robot state must come from the same step, with the clock held while reading.
- The formal runner calls `reset(layout_id, episode_directory)` to load a layout. The platform can archive images and depth in that attempt directory and return their actual paths from `capture()`. Use different paths for different observations so logs and the final review can trace each measurement.
- `evaluate()` returns at least `passed` and `reason` without advancing the simulation clock. Raise `InfrastructureError` for a diagnosable startup or communication failure and `MotionLimitError` for a motion limit, which the runner includes in action feedback.
- Implement `task_deadline_s(layout_id)` by reading seconds directly from the native task configuration without changing the scene. Both integration checks and `Experiment.run()` require it to verify the declared deadline before reset.
- Expose force control and contact sensing through explicit `ForceAdapter` and `ContactAdapter` implementations. Define force commands by a world-frame unit direction, force in newtons, maximum travel, and maximum simulation duration. Enforce these limits at each step. Contact readings contain only permitted sensor data.
- Platforms with joint posture constraints declare `supports_joint_posture = True` and check the Cartesian command's `joint_bounds_rad` at each step. Each constraint uses a joint name and bounds in radians. Report the reason when a constraint blocks a target.

Public TCP and hold actions stop before the next physics step would exceed the episode budget. Force request duration is capped by the remaining budget. The session passes `remaining_sim_s` to the gripper adapter and uses `None` for calls without an episode deadline, such as unloaded calibration. Platforms that execute gripper or force actions across multiple physics steps enforce the budget at each step. The shared layer counts timeouts as failures. See the [workflow examples](WORKFLOW.md) for usage.

## Engine and execution model

Base interacts with simulator engines through the adapter. These interfaces have the same meaning in MuJoCo, Isaac Sim, and other engines, using seconds, meters, and radians. The platform branch declares the following under `spec.condition.platform` in the experiment template:

| Field | Values | Meaning |
|---|---|---|
| `engine` | `mujoco`, `isaacsim`, or another engine | Records the engine for reporting and reproduction. Base uses the same behavior across engines. |
| `control_dt_s` | Seconds | The simulation time advanced by one `step()`, including all its physics substeps. |
| `determinism` | `bitwise`, `statistical`, `unknown` | Declared by the platform. GPU physics is typically reproducible only statistically. |
| `launch_model` | `in_process`, `subprocess`, `rpc` | Base invokes the same adapter methods whether the engine runs in process, as a subprocess, or behind an RPC bridge. |

`sim_time_s()` must be monotonic within an episode, and `capture()` and `evaluate()` leave it unchanged. Subprocess and RPC adapters exclude waiting from simulation time and record the wall time overhead. Simulator startup flags, rendering settings, and asset loading belong in the platform branch.

## Dual-arm scenes

Provide a separate arm adapter, tool transform, and calibration record for each arm. Both arms use the same scene adapter for physics time, synchronized observations, scene reset, and task evaluation. During a Cartesian or gripper action, the scene adapter updates the active arm and maintains the other arm's pose and gripper command. It advances the scene once per control period. The platform checks limits on both arms and inter-arm collision protection, and enforces the episode budget during internal multistep actions.

The policy selects the active arm through `DualRobotSession`. Both arms and the camera images share an observation ID and the platform's per-episode budget. See the [dual-arm fixture and assembly template](DUAL_ARM_WORKFLOW.md) for integration and planning examples.
