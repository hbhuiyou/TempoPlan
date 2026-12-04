# Robot Simulation Agent Guide

Read the [README](README.md), [platform adapter guide](docs/PLATFORM_ADAPTER.md), and [development and testing guide](docs/DEVELOPMENT_AND_TESTING.md) first. Then read the [workflow examples](docs/WORKFLOW.md) and the task instructions for the platform branch.

- Use the platform's original per-episode deadline for development, recovery, tuning, and formal testing. All attempts and final verification share the time remaining in that episode. A timeout counts as a failure.
- Work in simulation only. Verify the platform adapter, coordinate frames, units, joint capabilities, tool calibration, and scene before issuing actions.
- The model selects target poses, waypoints, speeds, and action order from the current observation. Query `capabilities()` before calling public actions. The platform converts commands and enforces motion limits and safety protections. Report the specific limit if the platform cannot execute a command.
- Use `RobotSession.observe()` to get an observation and use its `measurement_id` for one action or explicit plan. Check `success`, the measured endpoint, and the stop reason in each response. If the gripper closes and visual inspection shows the object was missed, use a fresh image to locate it again and explicitly command another grasp within the remaining time. After `tracking_retry_required`, `endpoint_retry_required`, or `tcp_retry_required`, pause subsequent actions, inspect a fresh image, and use its new measurement to submit one TCP action. In dual-arm tasks, recover with the same arm. Recovery and final verification share the original deadline. Platform motion protection, unavailable state, or a timeout ends the episode.
- Reuse `robot_base/` where possible. Put SDK, driver, camera, and scene integration in the platform branch. Compose actions and define goal criteria at the task layer.
- Derive visually guided targets from images actually inspected during the current episode and their matching measurements. The evaluator can read private ground truth. The task policy receives only permitted observations.
- Declare the deadline, layout groups, first-success criteria, retry limit, and output directory using the experiment template. Give each episode a new directory and retain failed attempts and their reasons.
- After grasping, lift and inspect the image. After placing, verify release, tool withdrawal, and stability.
- Apply the **90/10 decision priority** to reference episodes. Base the main decision on comparable successes confirmed by the task evaluator and visual evidence. Use failures to identify risks, prompt checks, or refine actions. Use the current observation for actual parameters and respond immediately to signs of danger or motion protection. Score each valid episode against the original criteria.
- After the first complete success, freeze the execution code, including the task entry point, module implementations, platform adapter, and evaluator. Formal batches use the declared experiment conditions. For each episode, the model may choose among existing modules, action orders, and call parameters using the current observation, subject to platform capabilities, protections, and the original deadline. Use new layouts declared in advance and retain each episode's decisions, denominator, incomplete count, and evaluation evidence.
- Report development episodes, development wall time, task simulation time, end-to-end formal test wall time, and calibration separately. Mark anything that was never run as **Not measured**. At the end of each task, use `write_task_report()` to generate `REPORT.md` and keep it alongside `summary.json`.

## First-success requirement before testing

Before formal testing, reproduction testing, or batch acceptance, verify that the target experiment has a valid success record. `freeze.json` must identify the first complete success. The episode's `episode.json` must pass the original evaluator, action feedback, visual evidence, and original deadline checks. **A valid success record is required to test.**

Documentation-only revisions, including translations and edits to `AGENTS.md`, the README, and guides, may reuse the existing first success. The runner allows the live copies of these files to change. Executable code, task configuration, and operational prompts such as `PROMPT.md` remain frozen. The archived evidence is still verified before a task test.

`Experiment.run("test")` reads the development evaluator result, `events.jsonl` action feedback, visual review, and image hashes. It recomputes the score using the frozen original deadline. It refuses to start if `episode.json` or evidence is missing, evidence was replaced, an action failure remains unresolved, or recomputing the score fails. Startup failures, interruptions after evaluation starts, and evidence archival failures count toward neither the score nor measured time. Record retries separately and rerun within the declared `max_unscored_retries` limit, which defaults to 10.

If the record is missing, explain the available routes, costs, and budget already used before starting development. Let the person reproducing the task choose:

1. **Develop with the released code.** Follow the development workflow with the released code until the first complete success, then freeze and test.
2. **Iterate and verify.** When task-layer changes are allowed, run each revision until the first complete success. Count those runs as development, retain earlier failures, and exclude them from the formal test denominator.

Wait for an explicit choice before running development or task test commands. Use actual development episodes for first-success evidence. If the record is missing, report **Not measured** for formal testing. Development success, self-review, and results from other branches or batches cannot substitute for formal test results.

## Applying the 90/10 decision priority

In each formal episode, use the reference cases and current observations to inform action selection. Record the rationale before issuing actions. Use the `reason` field when available. Record all three points within the reference scope and mode declared for the batch:

1. **Successful approaches.** Prioritize comparable episodes confirmed by the task evaluator and visual evidence. Record their IDs and the approach used in this episode.
2. **Failure risks.** Record the relevant failure episode IDs, the risks to verify, and the checks or adjustments made in this episode.
3. **Current evidence.** Explain how the images, depth measurements, or robot state actually observed determined the target, action order, modules, or parameters.

If comparable successes or relevant failures are unavailable, record what is missing and decide from the current observation.

The Agent applies 90/10 when reviewing experience. Control code, action sampling, trajectory blending, and scoring follow their own declared rules.

### Per-episode reflection and feedback in formal tests

- **Review each finished episode.** Before starting the next episode, compare the expectations recorded before acting with the actual images, action feedback, and original evaluator result. Identify which judgments held up, which need revision, and what the evidence says about success or failure. If the cause is uncertain, record what to verify. Leave an approach, adjustment, or check for later episodes and state when it applies. Review the final episode as well.
- **Apply relevant findings in the next episode.** When the reference scope allows it, review earlier reflections before issuing the first action. Cite relevant episode IDs, assess whether their findings apply to the current observation, and record the checks, reused approaches, or changes to actions and parameters. If retaining an approach, explain what current evidence or checks support it. For example, if earlier images and depth suggested an excessive descent, verify the current target surface depth and set the descent from the valid reading.
- **Declare the feedback mode before testing.** Use `rolling_completed` when feedback from completed episodes in the batch should inform subsequent actions. Declare which episodes may be cited and what can be adjusted during the run. Use `frozen_reference` to measure independent generalization against a fixed reference set. Each episode still requires reflection, and subsequent actions use the fixed pre-test references and current observations. All adjustments must follow the frozen code, configuration, model, operational prompt, module selection rules, and original task deadline.
- **Verify that reflections were applied.** Before reporting, check that every episode has an evidence-based reflection. In a rolling feedback batch, also verify that subsequent decisions explain why relevant findings were applied or set aside. Logs, case IDs, and risk lists alone are insufficient. Mark incomplete reflections, keep the original scores, and report the feedback requirement as incomplete. To repeat verification, create a new batch and retain the original records.

Score each test episode against the original evaluator, visual evidence, and deadline. Keep case coordinates, speeds, and success rates in their original context. Avoid 90/10 weighted averages, fixed sampling ratios, or copying parameters verbatim. Declare the scope of reference cases and how it may change before the batch begins. See the [decision priority guide](docs/DEVELOPMENT_AND_TESTING.md#the-9010-decision-priority-for-reference-episodes).

## AutoBio tasks

Read the [AutoBio reproduction guide](docs/AUTOBIO.md) and the prompts in the relevant task directory. Run only in AutoBio simulation and preserve the platform installation and historical results. Allow at most two actual grasp attempts and localize again before retrying. Count discrete gripper commands separately. Use each task's own current experiment directory and first-success evidence.
