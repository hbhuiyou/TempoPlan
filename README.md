# Coding Agent Base

> **Reproduction status:** This branch does not include a task-specific first-success archive. A simulator installation and a valid first-success record are required before formal task testing. If the record is missing, follow the choice procedure in [AGENTS.md](AGENTS.md) before starting development or testing. Preserve calibration, action logs, visual evidence, `freeze.json`, `summary.json`, and `REPORT.md` in the experiment directory. Results not actually run are **Not measured**.

## AutoBio reproduction prerequisites

This branch integrates thermal cycler opening, centrifuge tube transfer, and dual-arm cap tightening. It requires the external [AutoBio simulator](https://github.com/autobio-bench/AutoBio) and its assets and dependencies, including MuJoCo; the repository's `requirements.txt` covers only Base dependencies. The adapter expects `/root/AutoBio/autobio`; check the actual adapter before changing installation paths. The required AutoBio revision and a complete locked environment are not specified here, so record the versions and validate the scenes and original deadlines before an experiment.

| Task | Original per-episode deadline | Instructions |
| --- | --- | --- |
| Thermal cycler opening | 22.5 simulation seconds | [Prompt](tasks/thermal_open/PROMPT.md) |
| Centrifuge tube transfer | 15 simulation seconds | [Prompt](tasks/transfer_tube/PROMPT.md) |
| Dual-arm cap tightening | 45 simulation seconds | [Prompt](tasks/screw_tighten/PROMPT.md) |

Read the [AutoBio guide](docs/AUTOBIO.md) and [AGENTS.md](AGENTS.md) before using the command examples. The guide's test commands require a verified first success for the same experiment; they do not provide one. Development, recovery and final checks share the original deadline.

A baseline for building robot simulation tasks. Models use public interfaces to observe the scene, command robotic arms, and check feedback. `robot_base/` provides TCP control, RGB-D localization, action composition, calibration checks, and the workflow from development through frozen evaluation. Platform branches contain the SDK integration, scenes, cameras, and task evaluators.

## Quick start

Use Python 3.10 or later. From the project root, run:

~~~bash
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
~~~

The unit tests exercise the interfaces with mock adapters and synthetic sensor data. To integrate a new simulator, branch from `Base` and implement its adapter, cameras, and scenes:

~~~bash
git switch -c Base-Platform Base
~~~

Shared code lives in [robot_base/](robot_base/). Implement the [adapter protocol](robot_base/adapter.py), follow the [platform adapter guide](docs/PLATFORM_ADAPTER.md), and see the [workflow examples](docs/WORKFLOW.md) for observations, actions, and evaluation.

### Verify the template in an empty directory

~~~bash
python -m examples.minimal_task demo --directory results/my_first_run
~~~

The local mock example runs integration checks, unloaded calibration, development, and tests on two independent layouts. It writes observations, action logs, `freeze.json`, `run/summary.json`, and `run/REPORT.md` to a new directory. Use the [minimal task example](examples/minimal_task.py) as a starting point and substitute your platform adapter, policy, and evaluator. Use a dedicated experiment directory and evidence from your actual run. The example uses synthetic RGB-D data and ideal position tracking. Validate your simulator separately.

## Usage

Development, recovery, tuning, and formal testing use the platform's original per-episode deadline. If visual inspection shows the object was missed after closing the gripper, use a fresh observation and retry within the remaining time. All three AutoBio tasks support TCP recovery throughout the task. When the controller stops an action, use a fresh observation to submit a single recovery action. TCP recovery, grasp retries, and final verification share the same deadline. A timeout counts as a failure.

1. Implement the adapter, tool calibration, and camera configuration on the platform branch. Verify that unloaded motions execute and settle.
2. Give the task to an AI coding agent. Ask it to read `AGENTS.md` and follow the experiment template for development, freezing, and independent testing.
3. Check the recorded development episode count and timing, successful and total formal tests, and main failure causes. Anything that was never run should be **Not measured**.

Example prompt for developing a task with this template:

~~~text
Read the project's AGENTS.md. Use its guidelines and experiment template to develop and test [task] in [simulator]. Write the code in this project.

Reuse the Base observation, arm control, and evaluation interfaces wherever possible. Implement any necessary platform integration. Decide the actions, targets, and order from current observations. Achieve the first complete success within the deadline on a development layout, then freeze the execution inputs and test on independent layouts under the original task deadline.

Run the task and record development episodes and time to first success, successful and total formal tests, and the main failure causes. Mark work that was never run as Not measured.
~~~

Replace `[simulator]` and `[task]` before sending. After development and freezing, start a separate conversation for formal testing:

~~~text
Follow AGENTS.md and run formal tests for [task] on [test layouts] in [experiment directory]. Report the results using the project protocol.
~~~

Fill in the experiment directory, task, and layouts, then verify the first-success record as described in `AGENTS.md` before testing. Documentation-only edits can reuse the existing first success.

## Documentation

| File | Purpose |
|---|---|
| [AGENTS.md](AGENTS.md) | Agent instructions, execution order, and reporting requirements |
| [docs/PLATFORM_ADAPTER.md](docs/PLATFORM_ADAPTER.md) | Adapter interfaces, coordinate frames, units, and integration checks |
| [docs/DEVELOPMENT_AND_TESTING.md](docs/DEVELOPMENT_AND_TESTING.md) | Development, first-success freezing, and independent testing |
| [docs/WORKFLOW.md](docs/WORKFLOW.md) | Calibration, observation, action, and experiment examples |
| [docs/TEST_BATCHES.md](docs/TEST_BATCHES.md) | Declaring and running new formal layouts with an existing first success |
| [docs/DUAL_ARM_WORKFLOW.md](docs/DUAL_ARM_WORKFLOW.md) | Dual-arm fixture and assembly template |
| [docs/experiment.template.json](docs/experiment.template.json) | Experiment record template |

Finish unloaded calibration before task development. Before formal testing, freeze the execution code and declare the batch conditions. Store each episode in its own directory with actions, observations, and image evidence so that counts and failure causes can be traced to the original record.

## AutoBio

Thermal cycler opening, centrifuge tube transfer, and dual-arm centrifuge tube cap tightening each have their own task directory. Each uses the native AutoBio MuJoCo scene, deadline, and evaluator. The [reproduction guide](docs/AUTOBIO.md) covers entry points, evidence formats, and layout rules.
