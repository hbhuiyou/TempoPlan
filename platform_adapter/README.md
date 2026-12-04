# Platform adapter directory

After creating a platform branch from `Base`, put code that depends directly on the simulator engine, SDK, native scene, or equipment interface in `platform_adapter/`. Keep shared drivers, cameras, and scene integration here for reuse across tasks.

- **Platform startup and scenes.** Load the SDK and assets, create, reset, and close the simulation. Load scenes by layout and expose the native episode deadline and physics clock.
- **Arms, tools, and safety.** Integrate arms, grippers, and sensors. Convert frames, units, and commands, and enforce workspace, joint, and motion limits. Keep robot, tool, camera, and drive configuration here.
- **Observations and native evaluation.** Provide RGB-D and camera calibration synchronized with the robot state. Invoke the native evaluator and translate its output. Private ground truth stays within the evaluation path.

Implement the [Base adapter protocol](../robot_base/adapter.py) using the [platform adapter guide](../docs/PLATFORM_ADAPTER.md). Policies in the [task directory](../tasks/README.md) choose targets, action order, and parameters. Include the adapters and execution sources actually used in `source_files`.
