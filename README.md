# Coding Agent Base

> **Reproduction status:** This branch does not include a task-specific first-success archive. A simulator installation and a valid first-success record are required before formal task testing. If the record is missing, follow the choice procedure in [AGENTS.md](AGENTS.md) before starting development or testing. Preserve calibration, action logs, visual evidence, `freeze.json`, `summary.json`, and `REPORT.md` in the experiment directory. Results not actually run are **Not measured**.

## LabUtopia reproduction prerequisites

This branch integrates Level-1 Shake, Level-2 Pour Liquid and Level-3 Open Door with the external [LabUtopia simulator](https://github.com/Rui-li023/LabUtopia), Isaac Sim and scene assets. `requirements.txt` provides only Base Python dependencies; it does not install or configure the simulator. The Shake guide identifies LabUtopia revision `206ad8b` and Isaac Sim 5.1; verify that the installed simulator, SDK, assets and task evaluator match each task before running. The Open Door guide uses `/root/LabUtopia` and `/root/isaacsim/python.sh` by default; see its environment-variable instructions.

| Task | Task guide |
| --- | --- |
| Shake | [Instructions and conditions](tasks/shake/README.md) |
| Pour Liquid | [Instructions and conditions](tasks/pour_liquid/README.md) |
| Open Door | [Instructions and conditions](tasks/open_door/README.md) |

The tracked Open Door files in this branch include both `agent_run.py` and the deterministic `policy.py` / `run.py` path. They have different policy identities and cannot share a first-success record merely because they address the same task. Select the desired entry point and use its own experiment and frozen evidence. The task guides describe development and test commands; follow [AGENTS.md](AGENTS.md) when no verified first success is available.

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

Development, recovery, tuning, and formal testing use the platform's original per-episode deadline. If visual inspection shows the object was missed after closing the gripper, use a fresh observation and retry within the remaining time. Grasp retries and final verification share the original deadline. A timeout counts as a failure.

All tasks use the same TCP recovery workflow. Path error, endpoint error, an exhausted settling window, or hold drift pauses the current plan. The policy uses a fresh observation to recover within the remaining time before it resumes unfinished steps.

This branch provides [LabUtopia Level-1 Shake](tasks/shake/README.md#reproduce-the-task-in-a-new-experiment), [Level-2 Pour Liquid](tasks/pour_liquid/README.md#reproduce-the-task-in-a-new-experiment), and [Level-3 Open Door](tasks/open_door/README.md). Their guides give the commands for separate calibration and experiment directories. Formal testing requires the experiment's own verified first success. Each task uses its native evaluator and original deadline. Each formal layout is scored once. The task ledger is `REPORT.md` in the experiment directory. Pour Liquid also retains the native evaluator's `native_summary.json`.

Task policies, entry points, and reproduction guides are in `tasks/`. The [platform adapters](platform_adapter/) include [`ShakePlatform`](platform_adapter/shake.py), which connects the Isaac Sim scene, Franka controls, and RGB-D observations, and [`PourPlatform`](platform_adapter/pour_liquid.py), which extends it with the Pour Liquid scene and native evaluator.

Older experiments can be verified against the source paths and hashes of their original revisions. `6db7d3e` used adapters under `tasks/`, `d541102` used `task.*` entry points, and `ac0e4a1` used entry points in the repository root.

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
