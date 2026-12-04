# Task directory

Create `tasks/<task_name>/` for each task on a platform branch. Put its entry point, policy, experiment definition, and usage instructions in that directory.

- **Entry point and policy.** Connect the scene through `platform_adapter/`. Use `RobotSession` for observations and choose public actions, order, and parameters from images and measurements that were actually inspected. Keep task-specific perception and action composition here.
- **TCP recovery.** Public sessions let the policy recover from path or endpoint errors, failed settling, and hold drift. After a stop, use a fresh image and `measurement_id` for one TCP action. Resume unfinished steps after recovery. In dual-arm tasks use the original arm. All steps share the original deadline. See [action feedback and recovery](../docs/WORKFLOW.md#observation-execution-and-feedback).
- **Experiment definition and review.** Declare the task objective, development and formal layouts, seeds, original deadline, retry budget, and visual pass criteria. The experiment obtains native evaluation results through the adapter. The task policy reads only permitted observations.
- **Reproduction instructions.** Document calibration, development, and formal test entry points and the experiment output directory. Keep images, `episode.json`, `freeze.json`, `summary.json`, and `REPORT.md` with each experiment in the results directory.

See the [minimal task example](../examples/minimal_task.py) and [experiment template](../docs/experiment.template.json). Follow the [development and testing guide](../docs/DEVELOPMENT_AND_TESTING.md) to freeze the execution sources after a complete first success. In formal tests, the model continues to select existing modules and parameters from current observations within the freeze.
