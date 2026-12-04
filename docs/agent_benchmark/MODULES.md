# Existing modules and parameters

Choose a compatible backend before calling a module. The modules below are under `platform_adapter/`, for example `platform_adapter.cap.client`. The listed capabilities come from source code. Individual task and robot combinations still require verification.

## 1. Shared components and execution protocols

| Module | Main entry point | Inputs, outputs, and limits |
|---|---|---|
| `cap/client.py` | File RPC via `RobotAPI(run).call(op, **args)` | Connects to a running simulator. The default 180-second reply timeout applies to communication. Handle errors before submitting more commands. |
| `cap/geometry.py` | Geometry validation and back-projection | World coordinates, meters, radians, and wxyz quaternions. Performs numerical geometry only. |
| `modular/perception.py` | `point_from_pixel`, `point_from_region` | Current raw pixel or region plus observation yields a world point and measurement evidence. Only `top/main` provide calibrated RGB-D. |
| `ablation/io.py` | `write_json/sha256/load_depth/archive_depths` | Record, hash, load, and archive losslessly. Use the loader for compressed historical depths. |
| `modular/skills.py` | `MotionSkills` grasp, transfer, placement, and press | Legacy Franka-oriented protocol using a palm reference and meter-based fingers. |
| `cross_robot/geometry.py` | `tcp_from_ee/ee_from_tcp/gripper_state` | Full tool translation and rotation, and gripper normalization in its own units. `aperture_m=None` leaves physical opening unknown. |
| `cross_robot/bridge.py` | TCP backend, `move_tcp_pose` | Converts TCP to EE each physics step, corrects the link/COM Jacobian reference, and uses robot-specific configuration. Rejects legacy moves and push commands. |

The TCP tool's approach axis is `+z` and its closing axis is `+x`. They rotate with the tool. Goals use world coordinates and the orientation is the rotation from the TCP frame to the world frame.

## 2. RGB-D localization

### `point_from_pixel(observation, view, pixel, ...)`

The default `radius=2` samples a 5×5 depth neighborhood. `quantile=.5` selects the median valid depth. `max_spread_m=.03` rejects excessive spread. The result includes `point_world_m`, `measurement_id`, pixel, depth, and sample count.

`depth_pixel` may select a neighboring sample on the actual surface while back-projecting the ray through `pixel`. Record the source and use this only when the geometric assumption is justified. The method estimates the unobserved location.

### `point_from_region(observation, view, pixel, box, band_m=.008)`

Set `box=[x0,y0,x1,y1]` tightly around one target, with `pixel=[u,v]` inside. The helper samples the front surface depth band, which can avoid using background depth through a hollow tube. The caller selects the object and handles overlapping objects.

### Selecting and recording points

- Inspect current RGB before selecting a pixel. Use the measured depth to compute world coordinates.
- Raw image coordinates start at the upper left, with u right and v down.
- The current dual-view panel of two 640×640 images is 1280×668 with a 28-pixel heading. Use `(panel_x, panel_y-28)` for the top view and `(panel_x-640, panel_y-28)` for the main view.
- Open the image with the Agent's vision tool before making visual judgments.
- The wrist cameras currently supply RGB only and can help verify a grasp or resolve occlusions.
- After moving a camera, use extrinsics synchronized with the new image.

## 3. Legacy composable skills

Instantiate `MotionSkills(run, measurement_id)` through `modular.control`, which validates measurements and records targets and skill calls.

| Method | Parameters | Behavior |
|---|---|---|
| `grasp(point_world_m, clearance_m=.05, descent_speed=.12, continuous=False, approach_direction_world=(0,0,1))` | The target is the tool's grasp point. Clearance is distance from the approach point to that target. Direction points from grasp to approach. | Opens, approaches, descends, and closes. Follow with a proof lift and visual verification. |
| `approach(point_world_m, clearance_m=.05, speed=.25, continuous=False, direction_world=(0,0,1))` | Clearance .01–.25 m. Direction is normalized. | Computes the palm goal from the tool offset and moves outside the target. For world +Z, first moves to adequate height. |
| `descend(point_world_m, speed=.12, continuous=False)` | Tool grasp point and speed in m/s | Converts the tool point to a palm goal and moves. |
| `lift(height_m=.05, speed=.25, continuous=False)` | World +Z travel of .005–.25 m | Lifts. Follow with image review. |
| `place(point_world_m, clearance_m=.05, descent_speed=.12, retreat_m=None, continuous=False)` | The target is the final tool point. Account for the offset to the object's support surface. | Approaches, descends, opens, and withdraws in world +Z. Confined spaces need a custom sequence. |
| `move(delta_m, speed=.20)` | World-frame palm displacement up to .8 m | Splits travel into segments of about .095 m or less. |
| `move_continuous(delta_m, speed=.25)` | The same displacement on a continuous trajectory | Uses the legacy palm reference. |
| `move_to(position_world_m, speed=.20, tolerance=.008, continuous=False)` | Palm target and tolerance of .001–.015 m | Settles using bounded iterations. |
| `rotate(rotation_vector_rad)` | World-frame axis-angle in radians, applied by left multiplication | Automatically splits the rotation into segments. |
| `gripper(closed)` | Python boolean | Opens or closes. Use the measured opening as supporting evidence and inspect the grasp visually. |
| `hold(seconds=.5)` | 0–4 simulation seconds | Advances physics while holding. Counts in the task budget. |
| `push(delta_m, speed=.05, tracking_lead_m=.015)` | Bounded advance. `tracking_lead_m` is the tracking lead distance. | Reports completion or blockage. |
| `force_push(direction=(0,0,-1), force_n=10, travel_m=.10, seconds=1)` | Commanded force, travel, and duration | Available only on a compatible legacy backend. The force is a command. |
| `press(point_world_m, direction=(0,0,-1), travel_m=.015, dwell_s=2.1)` | Target, press direction, travel, and dwell | Advances, presses, and holds. Travel is .001–.05 m. |

For tube pickup, use `grasp(rim_world + [0,0,-.025])` followed by `lift(.05)` and `hold(.5)` as applicable. The 25 mm value is the grasp offset and the 50 mm values describe approach clearance or lift height. Reuse these steps when composing the task.

## 4. TCP backend for multiple robots

| Module or interface | Purpose | Limits |
|---|---|---|
| `cross_robot.recipes.pickup_commands(rim, current_tcp, retry=False)` | Build the tube grasp sequence from the current rim point | `PARAMETERS` contains defaults. The function accepts no per-call parameters object. It currently leaves `current_tcp` unused. |
| `cross_robot.control.observe(run)` | Read top and main views, archive state and a review panel | Returns `panel/robot/phase`. Open the image to inspect it. |
| `cross_robot.control.execute(run, stage, reason, target=None, verdict=None)` | Dispatch `pickup/retry/assess/finish` with rationale, provenance, and bounded recovery | Tube pickup, up to two attempts by default, fresh measurement and state-machine checks. |
| `RobotAPI.call('move_tcp_pose', ...)` | Move the complete TCP pose | `measurement_id`, `position_world_m`, `quaternion_wxyz`, and `speed_m_s`. Optionally `angular_speed_rad_s` and `motion_context`. Omitting orientation preserves the current orientation. |
| `cross_robot.motion` | `MotionContract/SmoothGovernor/SettlingMonitor` | Feedback speed control and bounded settling. Task scoring and grasp determination are separate. |
| `cross_robot.planning.SerialModel` | FK and joint-bounded IK for serial revolute chains | Input is the robot's own measured model. Check path reachability and collision separately. |
| `cross_robot.kinematics` | Joint-limit-aware kinematics | Works with the robot's actual joint configuration. |
| `cross_robot.qualification` | Qualify robot model, unloaded movement, and gripper | Matches configuration and sources. Changed hardware, tool, drive, or sources invalidate the record. `motion_only` covers motion only. |
| `cross_robot.calibrate/probe/robots` | Estimate the tool, probe unloaded motion, adapt robot descriptions | Tool estimates are initial geometry. Verify task grasping separately. |
| `cross_robot.response_probe/diagnose` | Measure unloaded or holding response and diagnose logs | Separate diagnostic episodes, outside main task timing and scores. |
| `cross_robot.verification.verify_grasp` | Combine the native result and final visual `held` | Preserve actual visual grasp evidence. |

Default tube recipe:

| Parameter | Default | Meaning |
|---|---:|---|
| `approach_tilt_rad` | .65 rad | Tool approach tilt applied through the full orientation transform |
| `clearance_m` | .05 m | Pre-approach clearance above the grasp point |
| `grasp_below_rim_m` | .025 m | First grasp below the current rim |
| `retry_below_rim_m` | .04 m | Second grasp below the newly observed rim |
| `proof_lift_m` | .05 m | Proof lift height |
| `hold_s` | .5 s | Hold after lifting |
| `transit_speed_m_s` | .25 m/s | Peak approach and lift speed |
| `descent_speed_m_s` | .12 m/s | Descent speed |
| `max_attempts` | 2 | Maximum actual grasps per episode |

Back-project the pixel, apply the task offset, then convert the TCP pose to the robot's end-effector pose. To vary parameters, first compose existing motions in an independent task adapter or configuration. For a required public interface extension, save a separate version, record the changes, freeze again, and regenerate any motion qualification for that version. Keep the shared default dictionary stable across Agents.

### Motion context

| `motion_context` | When to use it |
|---|---|
| `empty` | Measured gripper is open and the image confirms unloaded movement. |
| `contact_possible` | The gripper is closed without a confirmed grasp, or contact is possible. |
| `visually_held` | Current task evidence confirms `held` visually. |
| `unknown` | Load is uncertain. Use conservative conditions. |

Hard protection includes 40 mm path position error, 15 mm endpoint position error, and .08 rad endpoint orientation error. Check tight tolerances for small handles and thin edges. Keep protection limits fixed for scoring.

## 5. Task composition and recovery

| Module | Purpose | What to reuse |
|---|---|---|
| `modular.programs` | `step/anchor/program_steps` | Describe stages with named observation points and relative offsets. See [task entry points](../../tasks/README.md). |
| `modular.control` | `observe/decide/resolve/validate` | Validate measurements, resolve anchors, dispatch skills, and audit. |
| `recovery.control` | Bounded grasp retry | Confirm the miss, withdraw and open, relocalize from a fresh image, and make a meaningful correction. Up to two grasps under one evaluation. |
| `generalization.programs` | Existing task stages | Compositions for closing the centrifuge lid and removing the Petri dish, among others. |
| `generalization.observe` | Optional wrist RGB | Add a view while retaining calibrated fixed-view RGB-D for geometry. |
| `generalization.act` | Legacy interaction and execution source archive | Uses `planner_state.json`. TCP interaction uses `controller_state.json`. |

Use `attempt/assess/continue/finish` with `recovery.control` and `pickup/retry/assess/finish` with `cross_robot.control`. Keep their stages and state files separate.

## 6. Other directories

| Directory | Contents | How to use it |
|---|---|---|
| `platform_adapter/config/` | Robot tool and drive definitions | Verify hardware descriptions before reuse. Generate layouts in the experiment directory. |
| `tests/` | Interface, geometry, and control checks | Run affected code checks. Documentation edits can be checked without starting simulation. |
| `results/` | Raw results, source snapshots, and conclusions | Evaluation evidence. Preregister whether historical data is visible to the Agent. |

## 7. Diagnose a task before extending the modules

1. Verify the target comes from a current image. Check for depth passing through a hollow target and verify units, pixels, and extrinsics.
2. Identify the semantic grasp point and distinguish surface, cylinder center, edge, and tool grasp center.
3. Check whether the measured TCP arrived within the task's grasp tolerance.
4. Check clearance for the palm, fingers, object, and full path before changing posture.
5. Inspect the lifted object for a failed grasp, slip, or rotation in the gripper.
6. Check backend action names, state fields, gripper units, and `motion_context`.
7. If these checks show a real shared capability gap, document it and evaluate the extension separately.
