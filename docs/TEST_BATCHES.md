# Pipette independent formal layout batches

Each of the five tasks uses its own verified development success. Store scene layouts separately for each formal batch so you can choose new offsets, layouts, or batch sizes. Run under the original study's execution sources, model, control backend, evaluator, and deadline. Documentation-only changes can reuse the existing success.

Point `--study` at the prepared study directory. The task subdirectory must have its own `freeze.json`. Declare the batch, then test one layout ID at a time:

~~~bash
python -m formal_testing declare new_layouts --task pick_up_the_tube \
  --study results/my_study --seed 400 --test-count 100
python -m formal_testing test new_layouts --task pick_up_the_tube \
  --study results/my_study --layout test_000
python -m formal_testing status new_layouts --task pick_up_the_tube \
  --study results/my_study
~~~

`--seed` uses Pipette's native layout sampler and requires importing its task registry. Supply an existing list with `--layout-file PATH`. Use the study's `placements` array format with `task`, `id`, `split: "test"`, and `group_offsets` in each row. The entry point selects the task's test layouts and verifies the offsets differ from development. The simulator loads the offsets while the Agent selects modules and parameters from current images and robot state.

When the launcher prints `ready`, use the task's control and visual review workflow from a second terminal. Retry infrastructure failures before evaluation within the study's declared limit. Interruptions after evaluation starts remain incomplete. After confirming the process stopped, record the interrupted episode with `reconcile`, `--layout`, and `--reason`.

Batches live in `<study>/<task>/test_batches/new_layouts/`. See `layouts.json`, `batch.json`, `episodes/test/`, `summary.json`, and `REPORT.md`. The `tasks` entry point serves the original evaluation plan. Declare new scene lists using the batch entry point and a new batch name.
