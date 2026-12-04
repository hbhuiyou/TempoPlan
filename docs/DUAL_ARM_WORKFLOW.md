# Dual-arm fixture and assembly template

This workflow comes from the dual-arm tightening example on `Base-AutoBio`. One arm holds the workpiece and the other moves the mating part for coaxial engagement or assembly. The platform branch supplies the robots, assets, cameras, thread pitch, deadline, and native evaluator.

## Integration and calibration

- Create a `ContinuousController` for each arm, such as `fixture` for the holding arm and `assembly` for the assembly arm. Both share the scene, RGB-D observations, clock, and evaluator. While one arm acts, the platform holds the other arm's pose and grasp and checks for interference.
- Run `calibrate()` separately for each arm in an inspected unloaded scene with the arm's tool transform, driver identity, and probe settings. Store the two `qualification.json` files and their probe records in separate directories.
- Create the experiment with `Experiment.create(..., qualification=qualifications)`. Use matching arm names in the qualification paths, controllers, and identities passed to `Experiment.run(..., arm=controllers, identity=identities)`. Set `require_gripper=True` for tasks that require grasping. Both arms and both experiment phases use the platform's original `original_deadline_s`.

## Decide actions from each observation

| Stage | What the policy supplies and verifies |
|---|---|
| Secure the workpiece | Locate the workpiece and grasp point in synchronized RGB-D. Choose approach, grasp, and lift actions for the holding arm. Inspect a new image to verify the grasp and the direction of the opening or mating axis. |
| Grasp the mating part | Locate the mating part in the current observation. Use the assembly arm to grasp and lift it, then verify the grasp and the orientation of the mating surface. The platform holds the first arm. |
| Align the axes | Use current images and both measured TCP poses to estimate offset, axial distance, approach direction, and inter-arm clearance. Explicitly command the pre-engagement pose. |
| Engage | Submit one segment at a time from current observations. For threaded tightening, combine rotation and axial advance into one TCP target. After each segment check alignment, slip, contact, and remaining time before choosing the next segment. |
| Release and withdraw | Choose the release order from the task constraints. Issue an explicit withdrawal command for each arm. Verify that both arms have cleared the object and that it remains stable at the target. |

`session.capabilities()` returns available actions and speed limits for each arm. `observe(views)` returns both TCP poses, measured gripper openings, and a shared `measurement_id`. Use one ID for a single action or explicit plan on one arm. Observe again before switching arms, continuing to another segment, or retrying a grasp. Count each arm's gripper closes against its own limit. Both arms' actions, withdrawal, and stability verification share the original deadline. After a [TCP recovery status](WORKFLOW.md#observation-execution-and-feedback), use a fresh observation to submit a single TCP action on the same arm. Switch arms or continue the plan after recovery succeeds.

## Python template

Copy or import the [dual-arm assembly example](../examples/dual_arm_assembly.py). The policy passes current capabilities, an observation, and previous plan feedback to `decide`. Implement `decide` on the platform branch. Inspect the current episode's images, record the measurement ID, images, rationale, and stage, then return `ArmPlan(arm, actions)`. The caller picks the stage and action parameters from the task and current observation. Once withdrawal and stability are confirmed, return `None` so the runner can use the native evaluator and visual reviewer.

~~~python
from examples.dual_arm_assembly import ArmPlan, DualArmAssemblyPolicy, axial_step
from robot_base.experiment import Experiment

# In decide(), confirm the grasp and inspect coaxial contact before constructing a tightening segment.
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

`axis` is the world-frame axis determined from the current observation. If the thread specification is known, estimate travel by multiplying the pitch by the fraction of a turn, then check it against current depth and engagement. Use the actual axis direction and thread handedness to choose the signs of rotation and travel. If the center of rotation differs from the current TCP, compute the full target pose from the current pose and issue `move_tcp_pose` directly.

Include the `robot_base/` code in use, adapter, template, decision code, operational prompts, and layout configuration in `frozen_source_files`. The experiment also freezes both arms' qualification and probe records. When final stability requires images from two simulation times, explicitly hold within the remaining budget and archive the before and after images. The final reviewer reads observations and evidence and delivers a verdict with paths. Formal tests use new declared layouts, the frozen 90/10 decision rules, and the platform's original deadline.

The unit suite covers the shared clock, measurement IDs when switching arms, motion protection, dual-arm evidence freezing, and axial assembly commands. Validate collision protection, grasp stability, and the native evaluator in the actual simulator.
