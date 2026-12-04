# LabUtopia Level 2 Pour Liquid

The task uses a Franka Panda in Isaac Sim's Lab_001 scene. The native deadline is 1,000 steps, or about 16.67 simulation seconds at 60 Hz. `PickPourTaskController._check_phase_success` checks that the source cup is lifted, tilted near the receiving cup, and returned upright while held. The scene has no liquid particles. The evaluator tracks container actions.

Use a dedicated experiment directory for each development run. Its `REPORT.md`, `summary.json`, and per-episode evidence define the results.

## Reproduce the task in a new experiment

The task uses the [shared TCP recovery flow](../../docs/WORKFLOW.md#observation-execution-and-feedback). Path error above 40 mm, endpoint error, exhausted settling, or hold drift stops the current action and pauses subsequent steps. Get fresh RGB-D and a new measurement ID. Relocalize the target or check the grasp, recover the interrupted action individually, and continue unfinished steps.

When recovering a tilt or upright motion, localize the cup using the measured TCP orientation and correct the target from the receiving cup's new position. After an interrupted hold, visually confirm the grasp and issue a new hold from the measured pose. Recovery, remaining actions, and final verification share the original deadline. Platform limits still apply.

Control parameters freeze with calibration and execution sources. For a new execution version, calibrate in a fresh directory, obtain a development success, and freeze before formal testing. The visual review source is `self_reviewed`.

- The [task implementation](.) includes `experiment.py`, which preregisters root seed 42, `test_00` through `test_29`, and SHA-256 seed derivation, as well as `test_batch.py` and `policy.py`.
- The [Pour Liquid adapter](../../platform_adapter/pour_liquid.py) connects the native scene and evaluator.
- The [formal batch entry point](test_batch.py) requires `--experiment` and uses that experiment's development episodes for reference by default. Use `--development-reference` only when explicitly reusing external development records.

Keep failed episodes and repeat development until the first complete success freezes the experiment:

~~~bash
bash tasks/pour_liquid/run.sh calibrate --output results/<your_exp>/calibration
bash tasks/pour_liquid/run.sh development \
  --experiment results/<your_exp>/experiment \
  --calibration results/<your_exp>/calibration \
  --output results/<your_exp>/dev_00
python -m tasks.pour_liquid.test_batch --experiment results/<your_exp>/experiment
~~~

`test_batch` requires `freeze.json` and a complete first success. It writes `test_manifest.json`, `native_summary.json`, each `episode.json`, and case references to the experiment directory. Set `ISAAC_SIM_PYTHON` for formal batches. The default is `/root/isaacsim/python.sh`.
