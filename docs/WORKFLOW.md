# Workflow examples

A platform branch implements the [platform adapter protocol](PLATFORM_ADAPTER.md). It supplies an `adapter`, tool transform `tool`, configuration identity `identity`, and task evaluator. Put the following code in the platform branch's entry point and use its actual layout IDs and criteria.

## Minimal task example

From the project root, run `python -m examples.minimal_task demo --directory results/my_first_run`. Use a new or empty directory. The example generates calibration, development evidence, a freeze, and a test report. To run individual stages, use `inspect`, `calibrate`, `development`, `test test_near`, `test test_far`, and `status` with the same `--directory`. `demo` writes `run/summary.json` and `run/REPORT.md`. `status` summarizes existing episodes. Replace `MockPlatform` with your own integration and implement the task policy, evaluator, and visual review.

## Unloaded calibration

Run probes in an inspected, unloaded scene with enough clearance. The model or developer picks the probe directions and magnitudes. The configuration identity contains the platform, robot, adapter revision, and actual asset, drive, and physics identifiers or hashes.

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

`probes.json` stores measured actions, errors, and gripper openings. `qualification.json` binds the configuration, tool, control period, applicable Base sources, and probe hashes. Calibration covers unloaded behavior near the probe poses. Evaluate behavior while holding an object in new task episodes. For a platform with motion only, omit `gripper=adapter` and set `gripper=False`.

## Observation, execution, and feedback

The runner supplies `session`. In a verified debugging environment, you can instantiate it with `RobotSession(arm, adapter)`.

~~~python
from robot_base.session import Action

def policy(session):
    capabilities = session.capabilities()
    observation = session.observe([capabilities["camera_views"][0]])
    # Inspect the image before selecting an action. This is an explicit 1 cm upward move.
    result = session.execute(
        Action("move_relative", {"delta_world_m": [0.0, 0.0, 0.01],
                                 "speed_m_s": 0.05, "motion_context": "empty"}),
        measurement_id=observation["measurement_id"],
    )
    # Give the feedback to the policy. Observe again before attempting TCP recovery.
~~~

For image-derived targets, use `point_from_pixel()` or `point_from_region()` to obtain world coordinates and their `measurement_id`. An observation token authorizes one explicit action or a complete plan. Advancing simulation, consuming the token, or taking a new observation invalidates the old token.

With an episode budget, both single- and dual-arm observations provide `remaining_sim_s`. Reserve time for withdrawal and stability verification.

`execute_plan()` executes the given action list in order. Each plan permits at most one gripper close. An unrecoverable action error ends the plan and the episode's action permissions. Use [action composition helpers](../robot_base/actions.py) such as `grasp_actions()` and `release_actions()` to supply approach, grasp, placement, and withdrawal poses and speeds. Explicitly lift after closing and inspect the image. If the grasp missed and time remains, localize again from a new observation and submit a retry plan. Verify withdrawal and stability after releasing. Feedback includes request parameters, the observation ID, measured start and end TCP poses, simulation duration, execution status, and stop reason.

TCP recovery is enabled by default in single- and dual-arm `execute()` and `execute_plan()`.

| Status | Trigger |
|---|---|
| `tracking_retry_required` | Position tracking error along the trajectory exceeds its limit. |
| `endpoint_retry_required` | Endpoint position or orientation is outside tolerance. Feedback reports whether the endpoint is stable. |
| `tcp_retry_required` | The settling or trajectory step budget was exhausted, the hold drifted, or another TCP controller stop occurred. |

After one of these statuses, get a new observation and submit one `move_tcp_pose`, `move_relative`, `rotate_relative`, or `hold`. For dual arms use the original `arm`. Resume unfinished steps from current observations after recovery. Recovery shares the remaining episode time. Platform protection, unavailable state, or timeout ends the episode.

### Connect an external agent

After local `inspect` and `calibrate`, use `python -m examples.minimal_task development --interactive --directory results/my_agent_run` to create an interactive experiment. The experiment stores that mode. Use the same directory for later `development` or `test` commands. Reuse `AgentPolicy` and `exchange_files` to exchange messages in a separate directory for each episode.

- Open `agent/decision_000.request.json` and inspect the actual RGB images referenced by `observation.cameras`. Decide using the images, depth, pose, remaining time, and `previous_feedback`. The mock example uses PPM images for synthetic target markers. Use your platform's viewable RGB format for integration.
- Atomically write the corresponding `.response.json`. Include the current `measurement_id`, `viewed_images` paths, and `reason`. To act, supply `actions` with entries like `{"name": "move_relative", "parameters": {...}}`. Include `arm` for dual-arm tasks. Set `"finish": true` to finish the policy.
- After a TCP recovery status, inspect the next request's fresh image and measurement ID. Use `actions` to submit one TCP action. In dual-arm tasks reuse the same `arm`.
- Inspect the images from `review.request.json` and submit `review.response.json` with its measurement ID, image paths, rationale, and `verdict`. The example verdicts are `target_verified` and `target_unverified`. The interactive example records `self_reviewed`.
- Waiting for a reply has a separate wall-clock timeout. The platform holds the simulation clock while waiting, so the task is scored against the original simulation deadline.

## Development, freezing, and independent testing

With a verifiable first success, use [independent formal batches](TEST_BATCHES.md) to declare and archive new layouts. This example shows the basic interface from development to testing layouts in the original plan.

Create an experiment and record its conditions. All formal tests use the frozen `policy` entry point, module implementations, adapter, and evaluator. For each episode, choose existing modules, action order, and call parameters using the current observation. See the [decision priority guide](DEVELOPMENT_AND_TESTING.md#the-9010-decision-priority-for-reference-episodes) for reference cases.

Copy the [experiment template](experiment.template.json) to `results/experiment.plan.json` and fill in the actual conditions. For one arm, `qualification` is a qualification file path. For two arms, map arm names to qualification paths. Save the run in a fresh directory.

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
    # Submit to the independent reviewer and get a verdict and archived image paths.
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
write_task_report(experiment, task_id="your_task", label="Task name",
                  summary=summary, episodes=episodes)
~~~

Use actual paths in `source_files`. Include shared Base code used by the task, task and module implementations, the adapter, evaluator, operational prompts, and execution configuration. Documentation such as `AGENTS.md`, READMEs, and guides is editable after freezing. Each episode archives `episode.json` and the `events.jsonl` action and observation log. The independent evaluator reports whether the original task criteria passed. The visual reviewer receives only observation access and supplies a real verdict with traceable evidence. The policy receives only the public session. A separate process or file permissions can further isolate private evaluator data under the same account. The summary reports development and test wall times, scores, incomplete layouts, infrastructure failures, and the Wilson 95% interval.

To work in stages, open the existing experiment with `Experiment("results/run_001", ".")`. After confirming the interrupted process stopped, use `record_interruption(phase, layout_id, reason)` and resubmit the layout. If the first success was archived but automatic freezing was interrupted, run `freeze()` to finish freezing. Run the report code above when done.

For two arms alternating in one scene, use the same per-arm calibration, original deadline, and freezing workflow with the [dual-arm fixture and assembly template](DUAL_ARM_WORKFLOW.md).
