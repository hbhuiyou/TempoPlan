# Robot Task Agent Guide

This project reuses robot modules in Isaac Sim to develop task compositions and evaluate different Agents. The protocol uses ordinary Markdown and works across models.

## Required reading after receiving a task

1. Read the [task development guide](docs/agent_benchmark/START_HERE.md) for the workflow, directories, and available entry points.
2. Read the [module and parameter reference](docs/agent_benchmark/MODULES.md) for compatible modules, coordinate frames, and units.
3. Read the [Agent evaluation protocol](docs/agent_benchmark/EVALUATION.md) and establish an independent experiment record before development.
4. Read the task source and relevant module guides as needed. Use reference cases from the current Agent's own experiment.

## Execution rules

- When the user gives a task objective, find modules, start timing, compose existing skills, develop to first success, freeze, run preregistered independent tests, and report measured results.
- When reproducing a release, prepare an independent study using the released code. Each task first needs its own verified development success. The reproduction Agent generates development experience, failure analysis, and test results from its own observations.
- Reuse existing modules. When grasping is already supported, adapt targets, distances, directions, speeds, and stages using existing grasp, IK, trajectory, RGB-D, and gripper functions.
- Create task configuration, integration, or a thin entry point inside the independent experiment as needed. Record genuine gaps in low-level capabilities. Evaluate any change to the shared baseline under a separate condition.
- Read runtime `capabilities` before calling actions. Use the protocol appropriate to the legacy `MotionSkills` or TCP backend.
- Run only in simulation. Preserve `/root/Pipette`, released versions, and historical results. Use a separate project directory and fresh episode directories.
- Derive targets from current observations. Keep object ground truth, evaluator-private files, layout offsets, and historical absolute coordinates out of action selection.
- Actually inspect images before making visual judgments. Report missing images or tools and leave unexecuted results unmeasured.
- After closing, lift and confirm the grasp visually. After placement, release, withdraw, and verify stability. Make at most two actual grasp attempts and relocalize before retrying. End the episode after motion protection and preserve the failure.
- Count development, formal tests, calibration, and inspection separately. Development timing ends at first complete success. Record start and end evidence for pauses and interruptions and include normal analysis time.
- Development, recovery, and formal testing share the platform's original task deadline per episode. Report formal testing as **Not measured** until it has been run.
- Apply the **90/10 decision priority**. Base decisions on comparable verified successes, use failures to check risks, and choose actual parameters from current observations. Respond immediately to danger signs and motion protection. Score valid episodes against the original criteria.
- Isolate each Agent's memory and development records. By default the Agent uses shared modules, public interfaces, current observations, and records from its own experiment. Access to author or other Agents' historical JSON requires a declared history condition.
- After first complete success, freeze execution sources, configuration, model, operational prompts, and module selection rules. Use the same execution version throughout a formal batch. Select permitted online parameters and modules from current observations. Use declared new layouts and the original deadline, and preserve the denominator, incomplete count, and evidence.
- Documentation edits and read-only queries do not resume a paused robot development task. Documentation work may proceed without starting simulation.

For DeepSeek or tools that do not automatically load `AGENTS.md`, configure the [startup prompt](docs/agent_benchmark/PROMPT.md) as persistent project instructions and then provide the task objective.

## First-success requirement before testing

Before formal testing, reproduction testing, or batch acceptance, verify that the target experiment has a valid success record. `freeze.json` must identify the first complete success. The episode's `episode.json` must pass the original evaluator, action feedback, visual evidence, and original deadline checks. **A valid success record is required to test.**

Documentation-only revisions, including translations and edits to `AGENTS.md`, the README, and guides, may reuse the existing first success. The runner allows the live copies of these files to change. Executable code, task configuration, and operational prompts such as `PROMPT.md` remain frozen. The archived evidence is still verified before a task test.

`Experiment.run("test")` reads the development evaluator result, `events.jsonl` action feedback, visual review, and image hashes. It recomputes the score using the frozen original deadline. It refuses to start if `episode.json` or evidence is missing, evidence was replaced, an action failure remains unresolved, or recomputing the score fails. Startup failures, interruptions after evaluation starts, and evidence archival failures count toward neither the score nor measured time. Record retries separately and rerun within the declared `max_unscored_retries` limit, which defaults to 10.

If the record is missing, explain the available routes, costs, and budget already used before starting development. Let the person reproducing the task choose:

1. **Develop with the released code.** Follow the development workflow with the released code until the first complete success, then freeze and test.
2. **Iterate and verify.** When task-layer changes are allowed, run each revision until the first complete success. Count those runs as development, retain earlier failures, and exclude them from the formal test denominator.

Wait for an explicit choice before running development or task test commands. Use actual development episodes for first-success evidence. If the record is missing, report **Not measured** for formal testing. Development success, self-review, and results from other branches or batches cannot substitute for formal test results.

`tasks prepare` saves the source snapshot, model conditions, and one `dev_0` layout per task. Use the [independent task entry point](tasks/README.md) for `development`. Each task needs its own verified development success and `freeze.json`. A task without that record is **Not measured**.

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

Score each test episode against the original evaluator, visual evidence, and deadline. Keep case coordinates, speeds, and success rates in their original context. Avoid 90/10 weighted averages, fixed sampling ratios, or copying parameters verbatim. Declare the scope of reference cases and how it may change before the batch begins. See the [decision priority guide](docs/agent_benchmark/EVALUATION.md#10-reference-cases-and-formal-test-decisions).
