# LabUtopia Level-1 Shake

Use a Franka Panda in Isaac Sim to grasp and shake a beaker, then hold it stable. Reproduce the task in a dedicated experiment directory and use its `REPORT.md`, `summary.json`, and per-episode evidence.

## Experiment conditions

| Item | Setting |
|---|---|
| Simulation task | LabUtopia `206ad8b`, `level1_shake`, Franka Panda, Isaac Sim 5.1 |
| Development layout | `dev_00`, seed 121 |
| Preregistered formal layouts | `test_00` through `test_29`, with 30 distinct scene seeds derived from root seed 42 |
| Episode deadline | Native `ShakeTask.step()` uses 2,000 steps. Convert using the live physics period. This overrides the YAML's 1,000 steps. |
| Scoring | Native Shake criteria, current RGB-D verification of the grasp, original deadline, and successful actions |
| Retries | At most one gripper close per episode and zero infrastructure retries in formal testing |
| Control | Base TCP and gripper actions. Compute targets and shake directions from current measurements. |
| Model and data | Local RGB-D geometric policy without model weights or datasets |
| Review source | Visual review by the same policy, recorded as `self_reviewed` |
| References | `frozen_reference` with an empty preregistered reference set |

## Reproduce the task in a new experiment

The policy uses the [shared TCP recovery flow](../../docs/WORKFLOW.md#observation-execution-and-feedback). On path or endpoint error, an exhausted settling window, or hold drift, stop the current action and observe again. Localize from fresh images for approach and grasp. While holding the beaker, inspect the grasp before recovering that action. Recovery and later steps share the original deadline.

The policy can correct a stable TCP endpoint error during coarse approach, descent, lift, shake, or return. Before grasping, relocalize the beaker in current top-view RGB-D. After grasping, check the grip in a fresh image and retain the original shake amplitude and return anchor. Preserve completed closes and recover only unfinished actions. Use an independent calibration and development success for formal tests.

- The [task implementation](.) defines the experiment, criteria, budget, and perception. The [Shake adapter](../../platform_adapter/shake.py) calls native `ShakeTaskController` criteria.
- The [preregistration](experiment.plan.json) records root seed 42, SHA-256 seed derivation, freeze scope, budget, and review source.

Use separate output directories, keep failed attempts, and repeat development until success:

~~~bash
python -m tasks.shake.run calibrate --output results/<your_exp>/calibration
python -m tasks.shake.run development \
  --experiment results/<your_exp>/experiment \
  --qualification results/<your_exp>/calibration/qualification/qualification.json \
  --tool results/<your_exp>/calibration/tool.json \
  --output results/<your_exp>/dev_00
python -m tasks.shake.run test \
  --experiment results/<your_exp>/experiment \
  --qualification results/<your_exp>/calibration/qualification/qualification.json \
  --tool results/<your_exp>/calibration/tool.json \
  --layout test_00 --output results/<your_exp>/test_00
~~~

`test` requires a complete first success and `freeze.json` in that experiment directory. Use a new `--output` for each layout. Calibration and development are excluded from formal test counts.

## Experimental setup in the paper

The local `LabUtopia.pdf` describes LabBench manipulation with a Franka Emika Panda. Objects are randomized over roughly 15 cm × 15 cm subject to object size and workspace constraints. The state must remain within goal tolerance for two consecutive seconds, and success rate is the aggregate metric. The atomic Shake task calls for three left-right shakes before returning to the initial position and settling. The composite Shake Beaker task also requires first grasping and lifting above 20 cm. This implementation connects Level-1 atomic Shake and scores it using the native evaluator.

The paper does not specify Shake evaluation seeds or the number of episodes per model. This repository uses the root seed and layout count from the [preregistration](experiment.plan.json).

### Native implementation and paper criteria

`config/level1_shake.yaml` places the beaker at x=`[0.19, 0.34]` and y=`[-0.075, 0.075]`, a 15 cm × 15 cm area. `tasks/shake_task.py` caps the task at 2,000 physics steps, or about 33.33 simulation seconds at 60 Hz.

The paper describes three complete left-right shakes, a return to the initial position, and two seconds of continuous stability. Native `ShakeTaskController.is_success()` counts five displacement events of at least 5 cm and requires 60 consecutive stable samples. The adapter uses the native condition and additionally checks action feedback, visual review, and the original deadline.
