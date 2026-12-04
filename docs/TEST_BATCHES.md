# LabUtopia independent formal layout batches

Shake and Pour Liquid each use their own frozen first development success. Declare new layout IDs and seeds in the same experiment to reuse the original policy, adapter, tool calibration, evaluator, and deadline. Batch startup checks the first success, execution freeze, and layout list. Documentation-only edits can reuse that record.

Prepare a JSON object mapping layout IDs to unsigned 32-bit integer seeds, for example `{"new_01": 731, "new_02": 812}`. Use distinct seeds that differ from actual development seeds. In the Shake example, `--experiment` points directly to the experiment directory with `freeze.json`.

~~~bash
python -m formal_testing declare new_layouts --task shake \
  --experiment results/my_shake/experiment --layout-file results/shake_seeds.json

PYTHONPATH="$PWD:${LABUTOPIA_DEPS:-/root/work/verify_gpu/deps}:${PYTHONPATH:-}" \
  "${ISAAC_SIM_PYTHON:-/root/isaacsim/python.sh}" -m formal_testing test new_layouts --task shake \
  --experiment results/my_shake/experiment --layout new_01

python -m formal_testing status new_layouts --task shake \
  --experiment results/my_shake/experiment
~~~

Run with the project's configured Isaac Sim Python. Set `LABUTOPIA_REPO` for a nondefault installation. If Shake development used a custom tool file, supply that frozen file with `--tool` for formal tests. For Pour Liquid, select `--task pour_liquid` and supply its own experiment directory and seed file. Pour Liquid uses the declared 90/10 reference mode, drawing on development episodes from the original experiment and scored episodes from this batch.

Records are under `<experiment>/test_batches/new_layouts/`. The batch stores `layouts.json`, `batch.json`, `summary.json`, and `REPORT.md`. Formal evidence goes in `episodes/test/`, and launcher output and pouring decisions go in `launches/`. Create another batch for a different layout list. For interruptions, confirm the process stopped and record them with `reconcile`, `--layout`, and `--reason`.
