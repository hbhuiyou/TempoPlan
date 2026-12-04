# Agent guide from objective to task development

Updated November 15, 2026. Project root `/root/Coding Agent`. Run all experiments in Isaac Sim.

## 1. What the Agent does

Compare how different Agents use the same library to complete tasks. The Agent interprets the task, selects points from images, works out geometry, composes existing skills, analyzes failures, adjusts task parameters, and verifies generalization.

For reproduction, use the [released task workflow](#6-independent-memory-and-reproduction). The release provides modules, recipes, and configuration. The reproducer generates fresh observations, analysis, and results.

Example for tube pickup:

~~~text
Read the modules → Identify the rim in the current image → Localize with RGB-D
→ Choose grasp offset and pose → Approach → Descend → Close → Lift → Hold
→ Inspect the grasp → Run the native evaluator
                 ↓ Missed grasp and recovery allowed
             Withdraw and open → Relocalize → Adjust → Retry
~~~

Reuse existing back-projection, TCP conversion, kinematics, trajectory execution, gripper control, and logs. The documentation and templates describe the protocol and available entry points. The Agent coordinates model access and task integration. Report outcomes from executed tasks.

## 2. Reference material

| Need | Where to look |
|---|---|
| Modules and parameters | [Module reference](MODULES.md) |
| Compare Agents on development and success rate | [Evaluation protocol](EVALUATION.md) |
| Set instructions so the Agent can receive just a goal | [Project prompt](PROMPT.md) |
| Record experiment conditions | [Experiment template](experiment.template.json) |
| Integrate another arm or qualify the current one | [Platform adapter](../../platform_adapter/README.md) and [optional TCP motion qualification](#optional-tcp-motion-qualification) |
| Compose legacy skills and retry a grasp | [Task entry points](../../tasks/README.md) and [module reference](MODULES.md) |

## 3. Choose a compatible backend

| Route | Use | Entry point |
|---|---|---|
| A. Shared TCP backend | Tube pickup or comparison across robots | `platform_adapter.cross_robot.control` |
| B. Legacy task skills | Lid closing, dish removal, pipette transfer, or tube placement on a balance | [Task entry points](../../tasks/README.md), using `generalization`, `recovery`, and `modular` under `platform_adapter` |
| C. New task composition | Objectives outside the current task list | Follow independent development and reuse existing modules first. |

The TCP bridge rejects legacy `move_relative`, `move_continuous`, `rotate_tool`, `push_relative`, and `force_push`. For route A, use `pickup_commands`, `move_tcp_pose`, and the TCP state schema. Use `MotionSkills.grasp()` with the legacy route. Report results by backend.

## 4. Workflow after receiving a task

### Start timing and create an experiment

Record `development_started_at` before reading task modules or analyzing the objective. Common installation can happen beforehand and is tracked separately. Count post-assignment reading, finding modules, inspecting images, and debugging.

~~~text
experiments/<experiment_id>/
  experiment.json           # Declare model, conditions, budget, and test count
  module_reuse.md           # Need, existing module, parameters, and rationale
  task_config.json          # Task geometry without absolute targets for one layout
  task_adapter.py           # Optional task composition calling existing modules
  events.jsonl              # UTC, phase, pauses, failures, and reasons for changes
  freeze.json               # Frozen execution strategy and configuration hashes
  report.md                 # Final results
results/agent_benchmark/<experiment_id>/
  calibration/...           # Calibration outside task episode counts
  dev/...                   # All development attempts, including failures
  test/...                  # Formal tests after freezing
~~~

The Agent or coordinator fills these protocol records and checks them.

### Map subgoals to modules

Record the mapping in `module_reuse.md`:

| Subgoal | Suggested module | Values to determine |
|---|---|---|
| Locate a target | `modular.perception` | Current pixel or region, camera, valid depth |
| Grasp a tube | `cross_robot.recipes.pickup_commands` or compatible `MotionSkills.grasp` | Below-rim offset, approach clearance and direction, speed |
| Verify a grasp | Existing lift, hold, and visual review | Lift height, hold time, and actual `held` verdict |
| Place an object | `MotionSkills.place` or a TCP composition | Support surface, object-to-tool offset, withdrawal direction |
| Retry a missed grasp | `cross_robot.control` or `recovery.control` | New target, correction, remaining attempts and time |

Read and reuse existing recipes by default. To evaluate planning from primitives, hide successful recipes and their historical conclusions in the shared environment before the experiment and compare that condition separately.

### Check capabilities and robot integration

Read `capabilities`, robot state, and tool configuration. Verify the origin and compatibility of any qualification.

- Position is in meters, angles in radians, and quaternions in `w,x,y,z` order.
- The TCP interface controls the tool point. Most legacy actions control a palm reference.
- For a different arm, supply its joints, units, limits, base, drives, and full EE-to-TCP transform. Use gains appropriate to that arm.
- The released TCP task runs continuously and supports optional `--qualification`. A supplied record must match hardware, sources, and evidence. Grasp tasks need a passing gripper check.
- Reuse robot kinematics and bounded IK. Verify collision clearance and grasping separately.

Generate local motion qualification when checking a new environment. Count calibration separately from development and follow the timing protocol for diagnostics.

### Compute targets from current images

Choose pixels in actual images and use code for 3D projection:

~~~text
p_camera = depth × inverse(K) × [u, v, 1]
p_world  = R_world_from_camera × p_camera + camera_position
p_grasp  = p_world + declared_task_geometry_offset
~~~

Depth is optical-axis Z. A ray through a hollow rim can hit the background, so use a tight region or a real surface sample. Use synchronized images, depths, and extrinsics. Select fresh points at each new location. Reuse a geometric offset when it applies, such as 25 mm below the rim. Keep historic absolute coordinates out of the policy.

### Develop the composition and apply bounded corrections

Use development layouts only. Save current target choices, parameters, reasons, feedback, and source hashes. Allow at most two actual grasps per episode. Lift after the first close and inspect:

- `held` means the object moves with the tool. Continue transport or hold.
- `empty/lost` allows a retry if no execution error occurred and budget remains. Withdraw, open, relocalize from a new image, and document the correction.
- `uncertain` calls for another observation. If still uncertain, end without claiming success.
- Tracking protection, joint limits, or another execution fault ends the episode. Preserve failure flags and start a new episode after revising the approach.

`cross_robot.control` and `recovery.control` enforce grasp counts through task-specific entry points.

If the first attempt succeeds, record one development episode and actual elapsed time. If the declared resource limit is reached first, record the resources used and leave time to first success empty.

### Freeze at the first complete success

Require the original geometry and stability conditions, successful action execution, and final visual evidence. For placement, check release, tool withdrawal, and stability.

Save the first successful episode, timestamp, attempt count, and total development time. Freeze execution sources, task adapter and configuration, tool and drives, operational prompts, model and inference settings, perception, and evaluation rules. Guidance documents such as `AGENTS.md`, READMEs, and guides remain editable.

Development and formal testing use the original platform deadline. Preserve timeouts as failures. Measure first-success time through final verification. If an issue requires a change to frozen execution inputs, preserve original test results and start a new development and freeze version.

### Run formal tests and report

Follow the [evaluation protocol](EVALUATION.md) and run the declared count on preregistered independent layouts. Score one task per location. Keep recovery rules and fixed configuration stable. Select allowed modules, actions, and parameters from the current observation.

Report development attempts and time to first success, formal successes and denominator, native-deadline success rate, simulation and end-to-end times, module reuse, and failure categories. Mark unexecuted work **Not measured**.

## 5. Existing tube pickup entry point

The following shows the existing pipeline. For formal comparisons, use separate experiment directories and common new layouts.

Run from the repository root in an environment with GPU access. Replace the experiment ID:

~~~bash
cd '/root/Coding Agent'
export PYTHONDONTWRITEBYTECODE=1
/isaac-sim/python.sh -m tasks prepare \
  --study results/UNIQUE_EXPERIMENT --model MODEL_AND_DEPLOYMENT
/isaac-sim/python.sh -m tasks.pick_up_the_tube development \
  --study results/UNIQUE_EXPERIMENT
~~~

Pass the reproducer's own `--qualification` at preparation if needed. When the launcher prints `ready`, take the attempt path as `RUN` and inspect images before calling control. CPU-side Python needs NumPy, SciPy, and Pillow. A verified Isaac Python environment can be used.

~~~python
from platform_adapter.cross_robot.control import observe, execute

packet = observe(RUN)
print(packet['panel'])
# Open this panel with the Agent's image tool before the next call.
~~~

After inspecting the panel, choose the view, pixel, bounding box, and rationale:

~~~python
packet = execute(
    RUN, stage='pickup', reason=reviewed_image_rationale,
    target={'view': view, 'pixel': [u, v], 'box': [x0, y0, x1, y1]},
)
# Check execution_error and open the new panel.
~~~

From fresh images, call `execute(RUN, 'assess', reason=..., verdict='held')` or submit the actual other verdict. For a miss, wait for the dispatcher to withdraw, open, and return a fresh image, then use `stage='retry'` with a fresh target. Observe and review at the end, and submit the actual verdict through `platform_adapter.review.finish(RUN, 'task_complete', reason=...)`. The launcher archives the result and exits.

`observe()` returns `panel/robot/phase`. `controller_state.json` holds the measurement ID, which normal `execute` handles itself. Replace example placeholders with values from the interactive inspection.

## 6. Independent memory and reproduction

Each Agent builds experience from its own session or experiment files. Shared source and recipes form the common baseline. Author and other Agent results are hidden by default. Declare memory storage and update rules when the experiment begins. The 90/10 priority uses successes first and failures for risk review. Choose actual action parameters from current observations and frozen rules.

`tasks prepare` creates independent folders for the [five Pipette tasks](../../tasks/README.md). It reads native deadlines, generates one `dev_0` and 100 test layouts per task, and records the model and execution snapshot. Each task's `development` produces its evidence. For independent-development comparisons follow the full workflow above.

Run these commands with Isaac Python and Pipette from the project root. Choose a separate study directory for each Agent and batch:

~~~bash
/isaac-sim/python.sh -m tasks prepare \
  --study results/UNIQUE_EXPERIMENT --model MODEL_AND_DEPLOYMENT
/isaac-sim/python.sh -m tasks.pick_up_the_tube development \
  --study results/UNIQUE_EXPERIMENT
/isaac-sim/python.sh -m tasks status \
  --study results/UNIQUE_EXPERIMENT
~~~

`development` uses the task's own `dev_0` and retains all failures. An eligible `test --index INDEX --study ...` run requires a complete first success. The test entry point checks the task's `freeze.json`, native evaluation, actions, and final visual evidence. Each task generates its own `REPORT.md`. The TCP task can take a local `--qualification` at preparation.

After action completion, inspect new final-state images and submit the verdict through `platform_adapter.review.finish`. Use `released_and_stable` for placement on the balance and `task_complete` for the other four tasks. Use `not_complete` for an incomplete task and `uncertain` when the evidence is inconclusive.

A native evaluator may report `timeout` for an incomplete episode ended at zero actions and zero elapsed simulation seconds. Use the action trace, elapsed time, and errors to classify the actual stop.

## Optional TCP motion qualification

Start unloaded tube-pickup calibration in an independent directory. Inspect capabilities and scene images and confirm clearance around the probes. Run qualification in a second terminal, then close the calibration episode:

~~~bash
/isaac-sim/python.sh -m tasks.pick_up_the_tube calibrate \
  --output results/MY_CALIBRATION
/isaac-sim/python.sh -m platform_adapter.cross_robot.qualification --run results/MY_CALIBRATION
/isaac-sim/python.sh -m platform_adapter.cap.call --exchange results/MY_CALIBRATION finish
~~~

The certificate is `results/MY_CALIBRATION/qualification.json`. Report calibration, development, and test counts separately.
