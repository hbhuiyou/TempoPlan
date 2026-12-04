# Test new layouts with a frozen first success

After the first complete success, later batches reuse the original `freeze.json`, development episode, execution sources, policy identity, calibration, and task conditions. Declare each batch's formal layouts before running it. Use a fresh batch for another layout set. Documentation-only edits can reuse the existing first success.

Get the original adapter, controller, qualification identity, policy, and reviewer from the task entry point, then declare and run a batch:

~~~python
from formal_testing import FormalBatch
from robot_base.experiment import Experiment

origin = Experiment("results/run_001", ".")
batch = FormalBatch.declare(origin, "new_layouts", ["test_400", "test_417"])

batch.run("test", "test_400", arm=arm, platform=adapter, identity=identity,
          policy=policy, review=review)
batch.report("your_task", "Task name")
~~~

Reopen the batch in later processes with `FormalBatch(origin, "new_layouts")`. Records are under `test_batches/new_layouts/`, including `batch.json`, `experiment.json`, `episodes/test/`, `summary.json`, and `REPORT.md`.

The platform resets the declared ID and uses the original deadline. To provide seeds or scene offsets, pass `layout_data=` to write `layouts.json`. Read verified data with `batch.layout_data()` and pass it to the platform for reset. The platform ensures that actual test layouts are independent of development. The policy chooses targets and actions from current observations.

Each batch launch rechecks the original first success, frozen execution sources, and this batch's layouts. Records and statistics from the original experiment stay with their original batch. Use a new batch name for a new layout list so each batch has its own denominator, incomplete count, and evidence.
