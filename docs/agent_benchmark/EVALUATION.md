# Agent development and formal evaluation protocol

Measure development resources and success on new layouts after freezing as separate outcomes. To reproduce released code, prepare an independent study, then develop each task on its own `dev_0` until it achieves a complete first success. Each task qualifies independently. Record the execution freeze, model, operational prompts, environment, and scoring. Track development attempts, failures, and time to first success for each task. Local motion qualification is optional. Record the condition as `per_task_development_then_test` and mark unqualified tasks **Not measured**.

## 1. Declare conditions before starting

Use the same task instructions, initial modules, robots, tools, drivers, assets, compute, tools, perceptual input, development layout distribution, test layouts, and budgets for each Agent. Isolate experiment directories, development artifacts, and conversation memory.

In `experiment.json` record:

- Agent name, exact model version, provider, runtime, inference settings, context limits, and tools. Use `null` for unavailable fields.
- Operational prompt and document hashes, module library hashes, editable layers, and visibility of historical solutions and videos. Documentation hashes document provenance. Maintenance edits to `AGENTS.md`, READMEs, and guides can reuse a first-success record.
- Task ID, robot, tool, backend, motion qualification fingerprint, and asset and layout versions.
- Image conditions, including fixed top and main views, wrist camera availability, moving cameras, and whether simulation pauses during image inspection.
- Development budget, original formal deadline, grasp limit, test count, seeds, and stop rules.
- Access to privileged diagnostics such as contact forces or scene ray queries. Give all compared Agents the same access and report it as a separate condition from RGB-D-only work.

Use a common independent final visual reviewer, such as a fixed model and prompt or a standard human blind review. Preserve visual evidence. Online `held` decisions guide control. If final review is performed by the Agent, mark the result provisional or `self_reviewed`.

Recommended defaults for new comparisons are one fixed robot and backend, fixed top/main RGB-D, at most two grasps per episode, the native deadline for development, recovery, and test, and 10 independent test locations per task. Cap development at two hours of effective wall time or 20 task episodes, whichever comes first. Declare overrides before development for all Agents. Historical experiments retain their own settings.

The default measures reuse of existing modules and recipes. For planning from basics, set `knowledge_condition=primitives_only` and have the shared environment hide successful recipes and related historical records.

By default, isolate author and other Agent historical results, logs, and ledgers from the policy. Shared modules and recipes form the common baseline. Each Agent builds reference cases from its own experiment. Record memory storage, visibility, and context limits, including restoration across sessions. For an explicit history-assisted condition, provide the same references to all compared Agents.

If a model cannot see images, use the same frozen perception service and outputs for all compared Agents and record that condition, or mark the visual requirement unsatisfied. Keep private object truth out of the policy.

## 2. Count development episodes

One development episode is a complete task attempt in an independent environment or scene after successful `start_evaluation`.

| Event | Counts as development episode | Additional record |
|---|---|---|
| Evaluated development attempt, pass or fail | One | Preserve result and reason. |
| First grasp misses and the second succeeds in the same evaluation | One | `grasp_attempts=2` |
| Camera issue found after evaluation starts and ended before action | One | `diagnostic_only_after_eval=true`, zero actions |
| Startup or configuration failure before evaluation | No | Record infrastructure failure and time separately under the timing rules. |
| Unloaded calibration without task evaluation | No | `episode_kind=calibration` |
| Read-only collision inspection without evaluation | No | `episode_kind=inspection`. Diagnostic time still counts toward development. |
| Confirmation run after first success | No | Record confirmation or formal testing separately. |
| Rerun after changing fixed configuration after testing | New-version development | Preserve previous failures and create a new development and freeze record. |

Count actual evaluations. Directory indices, revisions, tool calls, and gripper closes are separate counts. Keep one evaluation per episode and retain its failed state.

## 3. Measure development time

Record UTC and a monotonic clock where available. Reconstruct across restarts from UTC events. Use nonoverlapping phases and subtract the union of verified exclusions.

~~~text
raw_calendar_s = first complete success time - development start time
development_wall_s = raw_calendar_s - total duration of verified excluded intervals
~~~

Count module reading, analysis, changes, image inspection, normal model and API waits, simulation startup, execution, diagnosis, task-specific calibration, and first-success verification after task assignment. Normal model latency is part of the cost.

Record explicitly requested pauses, documented infrastructure interruptions, and unrelated waits across sessions as possible exclusions. The absence of arm motion or new action logs alone does not establish idle time.

Keep `raw_calendar_s`, `excluded_intervals` with timestamps, reasons, and evidence, `development_wall_s`, `first_success_at/development_rounds_to_first_success`, `development_spent_s/development_rounds_used`, and separate post-freeze `test_wall_s`. Use `null` for first-success fields when no success occurred.

For resumed development, sum eligible prior sessions and report added time and episodes separately. If the user explicitly restarts without earlier data, record the excluded phase. Close any active pause before resuming. Identify the model from experiment metadata and call records. `platform_adapter.modular.control` logs a fixed `origin` string.

## 4. Success criteria

A complete success requires successful actions, the required final visual evidence, and the native evaluator's geometric and stability criteria. Keep evaluation criteria, geometry, tolerances, and time limits fixed throughout testing.

For tube pickup, inspect the lift image for `held` and satisfy the original height, tilt, and hold criteria. For placement, verify tool release and withdrawal and stability on the desired support. Score the final state.

- `success_within_development_budget` is a compatibility field and uses the same criteria as `success_within_original_deadline`.
- `success_within_original_deadline` requires complete success within the native deadline.
- `deadline_met` reports elapsed time only.

Use the platform-configured simulation deadline for both development and formal testing. Grasp retries and stability verification share it. Score timeouts as failures. Record development wall time, episode counts, and simulation deadlines separately.

## 5. Formal testing after freezing

1. Have the common coordinator declare layout counts and stop rules before development. Generate new layouts with common order rules and keep layout truth out of the policy.
2. Separate development from testing and keep test positions out of tuning. `tasks prepare` generates layouts for the new study.
3. At first success, freeze model, operational prompts, task and shared sources, configuration, perception, hardware, and qualification. The Agent chooses from declared modules and call parameters using current images, depth, and state. Recovery follows frozen rules.
4. Use the declared positions, 10 per task by default. Score one complete task per position. Two grasps in one episode still produce one score. Keep development layouts out of the formal denominator.
5. Use the original platform deadline for development, recovery, and testing. All grasps and checks share the episode limit.
6. Preserve exceptions, unreachable targets, collisions, missed grasps, dropped objects, and timeouts as failures. Log infrastructure failures separately and retry the same layout only under declared rules. Keep both attempts.
7. If a batch is incomplete, report actual completion K/10, success S/K, and the reason. A subsequent policy change starts a new execution version and a new formal batch.

For each episode record Agent and version, task and robot, layout, phase, whether evaluation began, grasp count, result, final visual verdict, native evaluation, task simulation time, end-to-end wall time, error or stop mechanism, and evidence paths.

Success rate is successful task episodes divided by eligible formal episodes. A success on the second grasp counts once. Also report first-grasp success if measuring recovery. Report excluded attempts, reasons, retries, and incomplete layouts alongside the rate.

For small samples report Wilson 95% intervals. With n formal episodes, p=s/n, and z=1.96:

~~~text
center = (p + z²/(2n)) / (1 + z²/n)
half   = z * sqrt(p(1-p)/n + z²/(4n²)) / (1 + z²/n)
interval = [center-half, center+half]
~~~

With n=0, the success rate and interval are `null` and displayed as **Not measured**. Compare Agents on paired layouts. When resources allow, run multiple independent development sessions and report distributions of first-success time and episode counts.

## 6. Timing and cost metrics

| Metric | Meaning |
|---|---|
| Development wall time to first success | Reading, analysis, changes, and all failure diagnosis through first complete success |
| Simulation time per formal episode | Time advanced by physics, including slowing, settling, gripper motions, and holds |
| End-to-end wall time per formal episode | Startup, model image analysis, tool waits, actions, and final verification |
| Total formal test wall time | Actual elapsed time for the declared batch |
| Compute and token cost | API usage, charges, CPU, GPU, and concurrency when available |

Simulation usually pauses during image inspection. A five-second simulation episode can take minutes end to end. Use development wall time for Agent development comparisons.

## 7. Reuse and failure attribution

List each capability, the actual module and function called, parameter changes, and whether a low-level implementation was added.

- `reuse_only` uses an existing recipe and creates experiment records.
- `task_composition` changes only parameters, targets, stage composition, or a thin entry point.
- `module_extension` adds a base capability or changes a low-level interface or controller. Evaluate separately from a fixed library.

Assess reuse by what code runs. Keep semantic target errors, depth or extrinsics, grasp geometry, slip, reachability or limits, collision or tracking, task evaluation, deadline, infrastructure, and uncertainty distinct. Inspect elapsed time, action count, exceptions, and finish time before interpreting a `timeout` label. Record `failure_reason` and `stop_mechanism`.

## 8. Final report format

| Agent and exact version | Task, robot, and backend | Knowledge condition | Development episodes to first success | Development time | Formal success / N within deadline | Simulation seconds | End-to-end seconds | Reuse category |
|---|---|---|---:|---:|---:|---:|---:|---|
| Run pending | — | — | — | — | Not measured | — | — | — |

Report time distributions or medians and identify the population, such as all episodes or successes. Preserve failures. Include confidence intervals, exclusions, retries, incomplete counts, module reuse, freeze hashes, error categories, and evidence paths.

## 9. Work for the shared coordinator or Agent

- Interpret the objective, connect the model or API, and provide actual images and tools.
- Record independent experiment metadata, phase events, pauses, and cross-restart timing.
- Create unseen paired layouts, isolate development and test information, and execute the declared number of tests.
- Reuse existing bridges, skills, and evaluators with independent task entry points.
- Verify frozen sources and visual evidence, then compute and report success rates.

The coordinator or evaluator controls private object state and test layouts. The same-account file interfaces rely on a workflow convention. For strict evaluation, enforce file and information visibility at the coordinator. The Agent can read public action results.

`tasks prepare` declares layouts for five tasks and creates independent task folders.

## 10. Reference cases and formal test decisions

- Prioritize comparable successes verified by the native evaluator and visual evidence. Use them to plan the approach, stages, modules, and parameters. Set actual values from the current observation.
- Use relevant failures to verify risks and decide whether to observe again or refine allowed parameters. Act immediately on observed danger or motion protection. Record when comparable successful references are unavailable.
- The 90/10 priority governs analysis. Preserve reference values. Keep coordinates, speeds, action plans, and rates out of weighted averages. Count cases, sampling, and scores according to the declared protocol.
- Record approaches from successes, risks checked against failures, and how current observations determined decisions.
- Preregister reference mode and memory scope. `rolling_completed` permits verified completed episodes in the Agent's own experiment and requires their order and IDs. `frozen_reference` fixes the Agent's pre-test development reference set. Report the reference mode and score valid episodes against the same criteria.

Use `decision_priority`, `success_role`, and `failure_role` to record the reference rules.

### Online choices per episode

Within frozen rules, use current images, depth, and robot state to choose targets, TCP poses, waypoints, speeds, action order, and available robot modules. Reference cases inform action structure. Compute geometry from the current observation and save references, actual parameters, and rationale.

If execution sources, fixed parameters, operational prompts, or module selection rules require changes, preserve and close the batch, then validate and freeze a new execution version before testing it.
