# Test new layouts with a frozen first success

AutoBio verifies the original experiment's development success, execution code, adapter, native evaluator, and calibration. Declare test seeds separately for each batch. With a verified first success, create another formal batch for the same task using different seeds. Documentation edits can reuse that record.

For example, after the dual-arm cap tightening task achieves its first development success, set `--directory` to the original experiment and use `new_layouts` as the batch name:

~~~bash
python -m tasks.formal_batch declare new_layouts --task screw_tighten \
  --directory results/my_screw --seed-file results/new_seeds.json
python -m tasks.formal_batch test new_layouts --task screw_tighten \
  --directory results/my_screw --layout test_400
python -m tasks.formal_batch status new_layouts --task screw_tighten \
  --directory results/my_screw
~~~

The seed file accepts a JSON array, such as `[400, 417, 482]`, or IDs such as `test_400`. To generate a new list, use `--seed-start 400 --test-count 100` or `--master-seed 400 --test-count 100` for random episode seeds. AutoBio resets by numeric seed, so `dev_0` and `test_0` both use seed 0 and the batch rejects that overlap.

Batch records go in `run/test_batches/new_layouts/` under the original experiment. `batch.json` contains the declared layouts. Results go in `episodes/test/`, `summary.json`, and `REPORT.md`. The original test and interruption records stay in their existing directories. Each batch reports counts for its own layout list. Use a new batch name for another list.

`--task` also accepts `thermal_open` or `transfer_tube`. For an interrupted episode, confirm the simulator stopped and call `reconcile` with `--layout` and `--reason`.
