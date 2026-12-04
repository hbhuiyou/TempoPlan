# Task development and independent testing

## Before starting

Use the platform's original per-episode deadline for development, grasp retries, tuning, and formal testing. All actions, retries, and stability checks share the remaining time. A timeout counts as a failure and cannot qualify as a first success or trigger freezing. Track total development wall time separately from the per-episode simulation time budget.

Declare `original_deadline_s` in the experiment. Before reset, the runner checks it for each layout using the platform's `task_deadline_s(layout_id)`. Score episodes using `success_within_original_deadline`.

1. Copy the [experiment template](experiment.template.json) to a separate plan. Declare layouts, the original deadline, retry limits for infrastructure failures, reference episode scope, execution sources, and calibration qualification paths. Pass `spec`, `source_files`, and `qualification` to the creation entry point shown in the [workflow](WORKFLOW.md#development-freezing-and-independent-testing) to generate the experiment directory and `experiment.json`.
2. The runner measures development wall time from experiment creation to the first complete success. Record earlier work such as finding modules, tuning, and debugging separately. List standalone calibration and inspection separately. Use `pause_development()` and `resume_development()` for pauses within the experiment.
3. Complete the [platform integration checks](PLATFORM_ADAPTER.md). Get observations and capabilities from the adapter, and compose actions with the shared TCP, tool transform, and RGB-D helpers.

## Development and first success

- After the gripper closes, lift and inspect the image. If it missed the object, use a fresh observation to localize it again and explicitly command another grasp within the original deadline. Each plan can close the gripper at most once. Count all closes from the same episode in `grasp_attempts`. End and preserve the episode after an unrecoverable failure, platform motion protection, or unavailable state.
- All tasks use the same TCP recovery procedure. After `tracking_retry_required`, `endpoint_retry_required`, or `tcp_retry_required`, pause subsequent steps, observe again, and use the fresh measurement to submit a single TCP action. In a dual-arm task, recover with the original arm. After recovery, continue unfinished steps. Recovery and final verification share the original deadline. When the policy ends with recovery pending, score the episode as a failure. First-success verification checks the stop feedback, new observation, and completed recovery.
- A task policy selects targets from current images and the depth and extrinsics of the same measurement. The evaluator handles private ground truth and applies the task criteria. Verify a grasp by lifting and inspecting it. Verify placement by checking release, tool withdrawal, and stability.
- A complete first success requires a passing task evaluation, final visual evidence, and successful actions or completed recovery within the original deadline. Record development episodes and wall time to first success. Freeze the execution code, model, operational prompts, configuration, calibration, and scoring rules. Documentation may be edited or translated after freezing.
- Use a fresh directory for each episode. Save the run identity, layout ID, source hashes, actions, observations, failure reasons, and stop mechanism. Retain historical results and failed attempts.

## Independent testing after freezing

1. Declare new layouts independent of development before each formal batch. With a verifiable first success, you can [declare another formal batch](TEST_BATCHES.md) for new layouts. For comparisons between agents, keep the layouts, robots, drives, controllers, information available to the models, and task deadline consistent. Use one frozen execution version and the declared conditions for the entire batch.
2. Score each layout once. Grasp retries in the same episode share the original deadline. Track infrastructure failures separately and retain their evidence. The layout may be retried within the declared retry limit.
3. The native evaluator reports pass or fail and a reason. The runner records simulation time and action errors. The visual review supplies the verdict, evidence paths, and review source. [`score_episode`](../robot_base/evaluation.py) scores the episode against the original deadline. Mark model self-review as `self_reviewed`. Prefer a fixed independent reviewer for formal comparisons.
4. Report completed and incomplete counts, successes among scored episodes, failure categories, simulation time, and end-to-end wall time. Use `wilson_interval` for a 95% interval. Mark an empty test batch **Not measured**.

### The 90/10 decision priority for reference episodes

- **Prioritize successful approaches.** Start with comparable successes confirmed by the evaluator and visual evidence. Use them to decide on an approach, action order, modules, and parameters, then calculate the actual values from the current observation.
- **Use failures to check risks.** Consult relevant failed episodes to identify risks and decide whether additional observation or an adjustment is warranted. Respond immediately to signs of danger and motion protection. Record the absence of comparable successes and decide from current observations when needed.
- 90/10 describes decision priority. Retain a reference episode's original values. Avoid weighted averages of coordinates, speeds, plans, or success rates. Record case counts, sampling ratios, and test scores according to the declared protocol.
- Each episode records the successful approaches considered, the risks checked against failures, and how current observations inform actions, parameters, and module choices.
- Declare the reference mode before the batch. `rolling_completed` allows completed, verifiable episodes from earlier in the same batch to be used. Record their order and which were used. `frozen_reference` uses a case library fixed before testing and measures independent generalization. Report the reference mode and score every valid episode against the same criteria.

Describe the reference rules in the template's `decision_priority`, `success_role`, and `failure_role` fields.

### Choices the model can make during an episode

The model can use actual images, depth, and robot state from the current episode to select existing modules, order actions, and choose parameters such as target points, TCP poses, waypoints, and speeds. Platform capabilities, motion protection, and the original deadline apply. Reference cases inform action structure and judgment. Compute coordinates and distances from the current observation and record the case references, chosen parameters, and rationale.

When execution code, model, evaluator, calibration, or the task deadline changes, close and retain the current batch, then validate and freeze a new version. For a layout-only change, declare an independent batch using the original task's first success and execution freeze.

Unit tests exercise control, geometry, measurements, error handling, and scoring. Platform integration tests separately exercise startup, synchronized stepping, camera coordinates, stopping after a failure, and cleanup. Save episode records and images for formal task simulation.

[`Experiment`](../robot_base/experiment.py) writes `freeze.json` and a source snapshot after the first complete success within the original deadline. Before each formal layout, it verifies conditions, the policy entry point, execution sources, and calibration evidence. Formal visual review defaults to an independent source. A scored layout cannot be repeated. Declared infrastructure retries create a new attempt directory. After confirming the interrupted process stopped, record it using `record_interruption()`. Use `summary()` to compute the report from episode records.

In summaries, `started_tests` counts layouts and failure categories count attempts. `test_sim_s` aggregates recorded simulation time, and `test_sim_measured_attempts` gives the number of attempts covered. `calibration_wall_s` measures calibration probes and verification, summed across arms for multi-arm tasks.

## First-success verification and retries

Before launching simulation, `run("test")` checks frozen conditions and execution source hashes, then uses `test_ready()` to verify the episode named by `first_success`. The episode must use a declared development layout and agree with the frozen definition, archived source hashes, and policy.

Documentation-only edits can reuse an existing first success, including English translations and later edits to `AGENTS.md`, READMEs, and guides. New freezes exclude Markdown and reStructuredText documentation. Keep task code, operational prompts such as `PROMPT.md` and `prior_protocol.md`, configuration, calibration, evaluators, and deadlines in the execution freeze. Older freezes that archived documentation still verify the original snapshot, while the live documentation can change.

The upgrade to English accepts the exact earlier and translated versions of the updated runner, reporting files, and operational prompts. Later changes to execution inputs require a new first success.

The runner reads the native evaluator's result, `events.jsonl` action feedback, and the final visual review, then recalculates the score against the frozen original deadline. Every image cited by the review must be inside the attempt directory and match its archived SHA-256. Missing, inconsistent, or failing evidence blocks testing with a specific reason. New episodes store visual evidence paths relative to the attempt directory.

If the runner cannot archive or read an image or action log, the attempt is recorded as an `infrastructure_error` with category `evidence_archive`. Keep the evidence and reason and retry within the declared limit.

Completed episodes include `events_sha256` and review image hashes. Formal testing requires a first-success record in the supported schema. Create a new experiment to generate evidence for an incompatible record format. Use `policy_config` for settings fixed across the batch and save each episode's decisions with its action records.

Each layout yields one scored attempt. For unscored attempts, resubmit the same layout within the declared limit:

| Attempt result | Record | In success-rate denominator | In scored execution time | Retry allowed |
|---|---|---|---|---|
| Success or failure with a normal score | `status=completed` with `score` | Yes | Yes | No |
| Action or policy exception without interruption | `status=execution_error` and `failure_category != interrupted` | Yes, as a failure | Yes | No |
| Startup failure before evaluation | `status=infrastructure_error` | No | No | Yes, up to `max_unscored_retries` |
| Infrastructure or archival failure after evaluation starts | `status=infrastructure_error` | No | No | Yes, under the same limit |
| Operator-confirmed interruption after evaluation starts | `failure_category=interrupted` | No | No | Yes, up to `max_unscored_retries` |

The summary lists unscored attempts separately by failure category. They are excluded from `scored_tests`, `success_rate`, `test_wall_s`, and `test_sim_s`. `incomplete_tests = planned_tests - scored_tests`. Declare `max_unscored_retries` before the batch. Its default is 10.

## Generate the task ledger

Use a dedicated experiment directory for each task. When the experiment ends, use `robot_base.report.write_task_report` to generate a Markdown ledger:

~~~python
from robot_base.report import write_task_report

write_task_report(experiment, task_id="pick_up_the_tube", label="Pick up the tube")
~~~

The ledger contains the conclusion, metrics, failure reasons and counts for testing and development, and timing definitions from `summary()` and each `episode.json`. It reports measured simulation time, end-to-end test wall time, calibration time, and the Wilson 95% interval. Use `sections=[("Controller errors by episode", "Details")]` to add task-specific analysis. Use `reason_labels` to customize native failure labels. Pass `zoneinfo.ZoneInfo("Asia/Shanghai")` as `tz` to show local times. Agent execution time adds `evaluation_started_epoch` to `finished_epoch` intervals from scored episodes. Startup waits and interrupted episodes are excluded from measured time and the success-rate denominator.

The minimal example's `demo` command writes the ledger to `run/REPORT.md`.
