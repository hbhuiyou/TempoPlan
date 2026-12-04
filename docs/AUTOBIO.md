# Reproduce AutoBio tasks locally

The branch provides adapters, shared actions, and interactive channels for thermal cycler opening, centrifuge tube transfer, and dual-arm centrifuge tube cap tightening. Install the original AutoBio simulator and its dependencies. The adapter currently uses `/root/AutoBio/autobio`. Run actions in simulation only. Use the original deadlines for development, tuning, and formal testing. Thermal cycler opening has 22.5 seconds, tube transfer has 15 seconds, and cap tightening has 45 seconds. Timeouts count as failures.

Use a separate experiment directory per Agent. Generate calibration, observations, decisions, successful episodes, and failure analysis locally. Task policies use only public instructions, inspected images, RGB-D measurements, and their own robot state. AutoBio's native evaluator supplies the task verdict.

## TCP recovery for all three tasks

In all stages of all three tasks, `tracking_retry_required`, `endpoint_retry_required`, or `tcp_retry_required` in `result_XXX.json` means the controller stopped the current action and paused later steps. The next `observation_XXX.json` includes `tcp_retry_status` and, for dual arms, `tcp_retry_arm`.

Inspect fresh RGB-D and the measured TCP, then submit exactly one `move_tcp_pose`, `move_relative`, `rotate_relative`, or `hold` using the new `measurement_id`. Use the same arm for recovery. Once recovery succeeds, use a fresh observation to continue unfinished steps. Completed closes, releases, and holds keep their original counts. The thermal cycler stage helper can generate regular plans. For recovery, write a decision with one action directly.

Path limits report the measured error and threshold. Endpoint errors report measured position or orientation error and stability. An exhausted settling or trajectory step budget or hold drift also enters recovery. Original motion thresholds and episode deadlines apply. Platform protection, unavailable state, or timeout ends the episode. If recovery is still pending at the end, the episode fails. Formal entry verifies stop feedback, the new observation, and completion of recovery.

## Thermal cycler opening

Generate local calibration in an inspected scene with sufficient clearance for unloaded motion:

~~~bash
python -m tasks.thermal_open.run calibrate --directory results/my_thermal
~~~

Run a development episode. The first complete success freezes the execution code, operational prompts, configuration, and local calibration. If an episode fails, the next call creates a new development attempt.

~~~bash
python -m tasks.thermal_open.run development dev_0 --directory results/my_thermal
~~~

`test` checks the first success, native evaluator, action log, visual evidence, and original deadline before launching the platform. Use `freeze` to finish an interrupted archive of a successful episode. The experiment declares 100 test seeds from 200 by default. Use `--test-count` and `--test-seed-start` to change the count or starting seed at experiment creation.

~~~bash
python -m tasks.thermal_open.run test test_200 --directory results/my_thermal
python -m tasks.thermal_open.run status --directory results/my_thermal
~~~

The runner prints the current episode's `decisions/` path. Set `ATTEMPT` to its parent. Inspect images from `decisions/observation_XXX.json` before submitting a decision. With the stage helper, select the stage, pixels, and parameters from the current observation.

~~~bash
python -m tasks.thermal_open.decide 0 start --channel "$ATTEMPT/decisions" \
  --pixel U V --reason "Explain the localization and action using the current image"
~~~

At the end, inspect `decisions/review_observation.json` and submit `decisions/review.json` with `measurement_id`, the inspected `viewed_images`, `reason`, and `verdict`. Complete success requires native evaluator success, successful actions or completed recovery, and final visual evidence of release, withdrawal, and stability within 22.5 seconds. Review source is `self_reviewed`.

## Centrifuge tube transfer

Generate your own calibration and run development. The first complete success freezes the experiment.

~~~bash
python -m tasks.transfer_tube.run calibrate --directory results/my_transfer
python -m tasks.transfer_tube.run development dev_0 --directory results/my_transfer
~~~

If development has no success yet, `freeze` reports an error. Obtain a complete development success before testing, then run and check progress:

~~~bash
python -m tasks.transfer_tube.run test test_200 --directory results/my_transfer
python -m tasks.transfer_tube.run status --directory results/my_transfer
~~~

Use the public instruction from `decisions/instruction.json` and current images to locate the source and destination slot, then submit `decision_XXX.json`. Submit final visual evidence that the tube is seated, released, clear of the tool, and stable within 15 seconds.

## Centrifuge tube cap tightening

The native `screw_tighten` scene and evaluator use two Aloha VX300s arms sharing 45 simulation seconds. Inspect the initial scene and run unloaded probes on each arm.

~~~bash
python -m tasks.screw_tighten.run inspect dev_0 --directory results/my_screw
python -m tasks.screw_tighten.run calibrate --directory results/my_screw
python -m tasks.screw_tighten.run development dev_0 --directory results/my_screw
python -m tasks.screw_tighten.run status --directory results/my_screw
~~~

Each episode's `decisions/` contains capabilities, public instructions, and `observation_XXX.json`. Inspect its RGB images and submit `decision_XXX.json`. For public actions include `measurement_id`, `viewed_images`, `reason`, `arm`, and `actions`. Select `cap_arm` or `tube_arm`. Each action uses the public `name` and a `parameters` mapping. See `capabilities.json` for camera names and action parameters. `observe` switches views without advancing simulation. `cap_align` and `cap_turn` can generate cap-arm actions from current RGB-D points. Write decisions atomically. Rejected submissions are archived as `*.rejected_*.json` in the same directory. Fix the reported error and resubmit with the same observation.

Follow the [shared TCP recovery workflow](#tcp-recovery-for-all-three-tasks) for controller stops. Use a public action on the original arm or, when appropriate for that arm, use `cap_align` or `cap_turn` based on the fresh image.

After both arms release and withdraw, observe and execute a separate `hold` of at least 0.7 seconds. Then submit `finish: true` for the current measurement. Use the new measurement from `review_observation.json` for final review. For a successful verdict, provide final `viewed_images` and `stability_images` from the same views before the hold. See the [task prompt](../tasks/screw_tighten/PROMPT.md) for parameters and review format.

The first success confirmed by the native evaluator and visual review within 45 seconds freezes the experiment. Run `python -m tasks.screw_tighten.run test test_200 --directory results/my_screw` to start independent testing. The default test seeds are 200 through 299. Before experiment creation, use `--directory`, `--test-count`, `--test-seed-start`, and `--model` to declare local conditions. Use `reconcile` with the layout ID, `--interrupted-phase`, and `--reason` to record interrupted episodes.

To reproduce the official AutoBio evaluation script's 100 random episode seeds, run `calibrate`, `development`, and `test` in the **same new experiment directory**. Calibration writes each arm's `qualification.json` and `probes.json` there. Experiment creation derives 100 distinct episode seeds from the master seed. The first successful development episode freezes the experiment. Testing requires that freeze. Pass each ID in `run/experiment.json` under `test_layouts` to `test`, once per episode seed.

~~~bash
python -m tasks.screw_tighten.run calibrate \
  --directory results/my_screw_masterseed200
python -m tasks.screw_tighten.run development dev_0 \
  --directory results/my_screw_masterseed200 \
  --master-seed 200 --test-count 100
python -m tasks.screw_tighten.run test test_163480228 \
  --directory results/my_screw_masterseed200
~~~

Take test layout IDs from the frozen `run/experiment.json`. The example uses the first ID generated by master seed 200. The project's paper uses three training seeds and evaluates each trained run on 100 episodes before aggregating. This local protocol evaluates one fixed policy on 100 episode seeds.

## Parameter changes and versioning

For each episode, select targets, speeds, and waypoints within declared ranges from current observations. Parameter helpers compute actions. The Agent chooses the points and stages and supplies visual judgments.

When fixed execution code, operational prompts, or parameter ranges change, start a new `--directory` and obtain a first success in development before testing. Documentation such as `AGENTS.md` and this guide can change without a new first success. Use `--test-seed-start 400` to declare a separate formal seed range from tuning. If hardware and controller match, reuse your own valid calibration explicitly with `--qualification`.

~~~bash
python -m tasks.thermal_open.run development dev_0 --directory results/my_thermal_v2 \
  --qualification results/my_thermal/calibration/qualification.json
~~~

Keep episodes and failures from each execution version separate. Label tuning tests and use newly declared seeds and layouts for formal generalization. `summary()` reports the first development success and first test success separately. An experiment remains incomplete without a development success.

Each `test` command starts one interactive episode. `run/summary.json` and `run/REPORT.md` report development, test denominator, incomplete episodes, and scores within the deadline. AutoBio defines the scope of native randomization. Changing seeds alone cannot establish generalization to instrument positions.
