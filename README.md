# Pipette Code-as-Policy

> **Reproduction status:** This branch does not include a task-specific first-success archive. A simulator installation and a valid first-success record are required before formal task testing. If the record is missing, follow the choice procedure in [AGENTS.md](AGENTS.md) before starting development or testing. Preserve calibration, action logs, visual evidence, `freeze.json`, `summary.json`, and `REPORT.md` in the experiment directory. Results not actually run are **Not measured**.

## Reproduction prerequisites

The five task workflows depend on the external [Pipette project](https://github.com/hbhuiyou/Pipette), its simulator assets, Isaac Sim and Isaac Lab. Install and validate those components separately; this branch's `requirements.txt` is not a complete simulator environment. The [agent guide](docs/agent_benchmark/START_HERE.md) additionally identifies Pillow for CPU-side Python. The repository does not pin every external dependency and asset revision: record the exact simulator, asset, SDK and model versions used for a reproduction.

The commands below describe the released workflow; the repository does not include a verified first-success record for any of the five tasks. If one is missing, follow [AGENTS.md](AGENTS.md) and obtain the reproducer's explicit choice before starting task development or testing. Each task needs its own eligible first success, original deadline, action feedback and visual evidence. Consult [task entry points](tasks/README.md) and the [evaluation protocol](docs/agent_benchmark/EVALUATION.md) for backend-specific instructions.

This project provides robot control modules, task recipes, configuration, tests, and an Agent workflow for Isaac Sim. Reproduce the released code by preparing a study and developing each task to its first complete success before testing. Each Coding Agent generates its own observations, calibration, development experience, failure analysis, and results.

The scripts use the external Pipette simulator with Linux paths. The default simulator directory is `/root/Pipette` and Isaac Python is `/isaac-sim/python.sh`. Configure them and the dependencies for your environment.

## Prepare, develop, and test each task

Run in the project root with a unique study name.

~~~bash
/isaac-sim/python.sh -m tasks prepare \
  --study results/UNIQUE_EXPERIMENT --model MODEL_AND_DEPLOYMENT
/isaac-sim/python.sh -m tasks.pick_up_the_tube development \
  --study results/UNIQUE_EXPERIMENT
/isaac-sim/python.sh -m tasks.pick_up_the_tube test \
  --study results/UNIQUE_EXPERIMENT --index 0
~~~

Preparation declares one `dev_0` layout and 100 test layouts for each of the [five Pipette tasks](tasks/README.md). It records the model, source snapshot, and hashes in the new study directory. Development begins separately for each task. A task's first complete success writes `freeze.json`. Formal testing checks the development phase, native evaluation, action log, visual evidence, and original deadline independently for each task. Documentation-only edits to `AGENTS.md`, READMEs, and guides can reuse that first success.

After launch, read the capabilities from the reported attempt directory, inspect the actual images, and use the task's control interface to select modules and parameters. Development and testing use the original platform deadline and allow up to two actual grasps per episode. Each formal layout starts evaluation once. Infrastructure failure before evaluation can be retried once. A later interruption is recorded as incomplete.

Check progress with:

~~~bash
/isaac-sim/python.sh -m tasks status \
  --study results/UNIQUE_EXPERIMENT
~~~

The TCP backend for tube pickup supports standalone unloaded calibration. Follow the [task guide](docs/agent_benchmark/START_HERE.md#optional-tcp-motion-qualification) to generate a current qualification and pass `--qualification PATH` to `prepare`.

Each task directory contains `experiment.json`, `episodes/`, `summary.json`, and `REPORT.md`. The first-success archive adds `freeze.json`. Use `pause --reason ...` and `resume` to record pauses. Once the simulator is confirmed stopped, use `interrupt --reason ...` for an interrupted episode. Include `--index` for a formal layout.

## Agent documentation

- [Project instructions](AGENTS.md)
- [Task development and frozen testing guide](docs/agent_benchmark/START_HERE.md)
- [Module and parameter reference](docs/agent_benchmark/MODULES.md)
- [Evaluation protocol](docs/agent_benchmark/EVALUATION.md)
- [Fixed operational prompt](docs/agent_benchmark/PROMPT.md)
- [Experiment record template](docs/agent_benchmark/experiment.template.json)

## Repository layout

| Directory | Contents |
|---|---|
| [tasks/](tasks/README.md) | Five task entry points and shared experiment workflow |
| [platform_adapter/](platform_adapter/README.md) | Isaac Lab subprocesses, platform configuration, RPC, TCP and skill backends |
| [robot_base/](robot_base/) | Shared actions, geometry, first-success verification, and reporting |
| `docs/`, `examples/`, `tests/` | Documentation, Base examples, and offline checks |
