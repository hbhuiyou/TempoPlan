# TempoPlan

> **Reproduction status:** This branch does not include a task-specific first-success archive. A simulator installation and a valid first-success record are required before formal task testing. If the record is missing, follow the choice procedure in [AGENTS.md](AGENTS.md) before starting development or testing. Preserve calibration, action logs, visual evidence, `freeze.json`, `summary.json`, and `REPORT.md` in the experiment directory. Results not actually run are **Not measured**.

## Branches and scope

| Branch | Contents | External environment |
| --- | --- | --- |
| `Base` | Shared interfaces and mock examples | Python and Base dependencies for the mock |
| [`Base-AutoBio`](https://github.com/hbhuiyou/TempoPlan/tree/Base-AutoBio) | AutoBio simulator adapters and tasks | AutoBio and MuJoCo |
| [`Base-LabUtopia`](https://github.com/hbhuiyou/TempoPlan/tree/Base-LabUtopia) | LabUtopia task adapters and policies | LabUtopia, Isaac Sim, and its assets |
| [`Base-Pipette`](https://github.com/hbhuiyou/TempoPlan/tree/Base-Pipette) | Pipette task workflows | Pipette, Isaac Sim / Isaac Lab, and its assets |

The Base mock demonstrates the workflow with synthetic sensors and ideal tracking. Platform dependencies and task evidence are not supplied by installing `requirements.txt`. Consult each branch's README for its actual revision and task instructions.

### A reusable foundation for observation-driven robot simulation and evaluation

TempoPlan provides shared interfaces for building robot simulation tasks with AI coding agents. An agent observes the scene, selects actions using current measurements, and checks action feedback and task evidence. The Base branch brings together TCP control, RGB-D localization, calibration, experiment records, and evaluation; simulator-specific integrations belong in platform branches.

## Platform Overview

![TempoPlan overview of simulation platforms, tasks and evaluation](docs/images/tempoplan-overview.png)

The workflow connects four stages:

1. **Integrate and calibrate** a simulator, robot, tool, and cameras.
2. **Observe and act** using measured robot state and synchronized images.
3. **Develop and freeze** the execution inputs after the first complete success.
4. **Evaluate and review** on declared test layouts, retaining the evidence for each episode.

The model or task policy chooses targets, waypoints, speeds, and action order from current observations. The platform adapter translates these commands and enforces the simulator's motion limits and protections. The task evaluator checks success using the task's own criteria.

## Repository Structure

```text
TempoPlan/
├── robot_base/          # Shared control, perception, sessions, and experiment tools
├── platform_adapter/    # Starting point for simulator-specific integration
├── tasks/               # Starting point for platform-specific tasks
├── formal_testing/      # Formal batch evaluation helpers
├── examples/            # Minimal mock task and dual-arm example
├── tests/               # Unit tests using mock adapters and synthetic data
├── docs/                # Integration, workflow, and testing guides
├── AGENTS.md            # Instructions for coding agents
└── requirements.txt     # Base Python dependencies
```

The Base branch is a framework and template. Concrete simulator SDK integrations, scenes, and task evaluators are developed on platform branches.

## Highlights

- **Observation-driven actions:** pair each action or plan with a current observation and its measurement ID.
- **TCP and gripper control:** command tool poses, translations, rotations, holds, and gripper actions through public interfaces.
- **RGB-D localization:** derive targets from inspected images and matching depth and camera calibration.
- **Single- and dual-arm workflows:** compose actions against shared interfaces and synchronized scene observations.
- **Calibration and feedback:** record unloaded probes, measured endpoints, stop reasons, and recovery actions.
- **Traceable evaluation:** preserve episode evidence, first-success records, frozen execution inputs, summaries, and reports.

## Benchmark Tasks

### Example Videos

The previews below are excerpts from the supplied simulation replays. Click a preview to open its individual MP4. The videos illustrate task behavior; they do not replace first-success or formal evaluation evidence.

#### AutoBio

| [![Thermal cycler opening](docs/media/autobio-thermal-cycler.gif)](docs/media/autobio-thermal-cycler.mp4)<br>**Thermal cycler opening** | [![Centrifuge tube transfer](docs/media/autobio-tube-transfer.gif)](docs/media/autobio-tube-transfer.mp4)<br>**Centrifuge tube transfer** | [![Dual-arm tube cap tightening](docs/media/autobio-cap-tightening.gif)](docs/media/autobio-cap-tightening.mp4)<br>**Dual-arm tube cap tightening** |
| :---: | :---: | :---: |

#### LabUtopia

| [![Shake](docs/media/labutopia-shake.gif)](docs/media/labutopia-shake.mp4)<br>**Shake** | [![Pour Liquid](docs/media/labutopia-pour-liquid.gif)](docs/media/labutopia-pour-liquid.mp4)<br>**Pour Liquid** | [![Open Door](docs/media/labutopia-open-door.gif)](docs/media/labutopia-open-door.mp4)<br>**Open Door** |
| :---: | :---: | :---: |

#### Pipette

| [![Pick up a tube](docs/media/pipette-pick-up-tube.gif)](docs/media/pipette-pick-up-tube.mp4)<br>**Pick up a tube** | [![Pick up and transfer a pipette](docs/media/pipette-transfer-pipette.gif)](docs/media/pipette-transfer-pipette.mp4)<br>**Pick up and transfer a pipette** | [![Close the centrifuge lid](docs/media/pipette-close-centrifuge.gif)](docs/media/pipette-close-centrifuge.mp4)<br>**Close the centrifuge lid** |
| :---: | :---: | :---: |

| [![Remove a Petri dish](docs/media/pipette-remove-petri-dish.gif)](docs/media/pipette-remove-petri-dish.mp4)<br>**Remove a Petri dish** | [![Place a tube on the balance](docs/media/pipette-place-tube-balance.gif)](docs/media/pipette-place-tube-balance.mp4)<br>**Place a tube on the balance** |  |
| :---: | :---: | :---: |

## Getting Started

### Requirements and installation

Use Python 3.10 or later. From the repository root, install the Base dependencies and run the unit tests:

```bash
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
```

These tests use mock adapters and synthetic sensor data. A real simulator integration requires its own SDK, assets, environment, and calibration.

### Run the minimal example

Use a new or empty output directory:

```bash
python -m examples.minimal_task demo --directory results/my_first_run
```

The mock example runs integration checks, unloaded calibration, development, and testing on two independent layouts. It writes observations, action logs, `freeze.json`, `run/summary.json`, and `run/REPORT.md`. The example uses synthetic RGB-D data and ideal position tracking; validate each simulator separately. See [examples/minimal_task.py](examples/minimal_task.py) and the [workflow guide](docs/WORKFLOW.md).

## Integrating a Simulator

Create a platform branch from `Base`, then implement the [adapter protocol](robot_base/adapter.py), scene, cameras, tool calibration, and task evaluator for the chosen simulator:

```bash
git switch -c Base-Platform Base
```

Before task actions, verify coordinate frames, units, joint capabilities, tool calibration, the scene, and unloaded motion. Read the [platform adapter guide](docs/PLATFORM_ADAPTER.md) for interfaces and integration checks, and the [dual-arm workflow](docs/DUAL_ARM_WORKFLOW.md) for two-arm scenes.

## Task Development and Evaluation

1. Declare the original episode deadline, layout groups, success criteria, retry limit, and output directory using the [experiment template](docs/experiment.template.json). Give each episode a separate directory.
2. Develop in simulation using current images and matching measurements. Check action success, measured endpoint, and stop reason. After grasping, lift and inspect; after placing, verify release, withdrawal, and stability.
3. Obtain a complete development success within the original deadline and freeze the execution inputs. If the required success record is missing, follow the choice and approval procedure in [AGENTS.md](AGENTS.md) before running development or testing.
4. Declare formal test layouts and feedback mode in advance. Verify the first-success evidence before testing, evaluate each episode against the original criteria, and retain decisions, reflections, failures, and visual evidence.
5. Report development episodes and wall time, task simulation time, formal test wall time, and calibration separately. Mark work that was not run as **Not measured**; generate `REPORT.md` alongside `summary.json`.

Development, retries, recovery, and final verification share the platform's original per-episode deadline. A timeout counts as a failure. After a retry-required controller stop, obtain a fresh observation and follow the recovery procedure in [AGENTS.md](AGENTS.md).

For a detailed protocol, including the 90/10 decision priority and per-episode reflection, see [Development and Testing](docs/DEVELOPMENT_AND_TESTING.md). For additional batches using a verified first success, see [Test Batches](docs/TEST_BATCHES.md).

### Example agent prompt

```text
Read the project's AGENTS.md. Use its guidelines and experiment template to develop and test [task] in [simulator]. Write the code in this project.

Reuse the Base observation, arm control, and evaluation interfaces wherever possible. Implement any necessary platform integration. Decide the actions, targets, and order from current observations. Achieve the first complete success within the deadline on a development layout, then freeze the execution inputs and test on independent layouts under the original task deadline.

Run the task and record development episodes and time to first success, successful and total formal tests, and the main failure causes. Mark work that was never run as Not measured.
```

Replace the placeholders with your task and simulator. Follow the first-success requirement and experiment conditions in [AGENTS.md](AGENTS.md).

## Documentation

| Guide | Contents |
| --- | --- |
| [AGENTS.md](AGENTS.md) | Agent instructions and experiment requirements |
| [Platform Adapter](docs/PLATFORM_ADAPTER.md) | Frames, units, interfaces, and integration checks |
| [Development and Testing](docs/DEVELOPMENT_AND_TESTING.md) | First success, freezing, evaluation, and reporting |
| [Workflow Examples](docs/WORKFLOW.md) | Calibration, observations, actions, and experiment examples |
| [Test Batches](docs/TEST_BATCHES.md) | Additional test layouts with frozen evidence |
| [Dual-Arm Workflow](docs/DUAL_ARM_WORKFLOW.md) | Dual-arm fixture and assembly template |
| [Experiment Template](docs/experiment.template.json) | Experiment declaration fields |

## Limitations

- Base provides shared interfaces and a mock example; it does not by itself install or validate a simulator.
- Mock tests and ideal tracking do not establish physical task success or performance on a simulator.
- Evaluation results depend on the task, platform, calibration, declared layouts, and original deadline. Do not treat results from another branch or batch as a substitute for a task's own formal tests.
- This project workflow is for simulation; validate platform protections and task-specific behavior before use in a new scene.
