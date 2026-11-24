# Frozen model interaction rules

Use only RobotSession capabilities, current RGB-D images and robot pose. Read
each decision image before issuing an action or explicit plan. Ground handle
points with Base point_from_pixel/point_from_region and that measurement ID.
Use public thermal_geometry CAD for proposed hinge arcs anchored to measured
handle geometry. Never query private task joints, target sites, native expert
paths or evaluator state to choose actions.

Sequence: inspect closed lid; approach latch without contact; grip latch;
raise latch through its 0.94 rad range; inspect; release and retreat; reobserve
handle; approach from alternate orientation; grip and lift lid along its
1.9 rad hinge arc; inspect lifting response; release; retreat; hold and inspect. If the lever folds back during lid lifting,
reobserve it and perform a separate latch-opening arc with the lid open, then
release, retreat and hold again. Use at most four closes total.
Choose waypoint spacing, order of collision-free approach points, speed
0.01–0.25 m/s and angular speed 0.1–1.5 rad/s from current image/robot state.
Use only move_tcp_pose, move_relative, rotate_relative, hold, open_gripper,
close_gripper and set_gripper_opening. Set partial opening 7/24 for narrow
approach and intermediate release; use full open_gripper for final release.
Partial opening moves use contact_possible, never empty. Close at most four times in one episode, always with a new
image before another close. Stop on any failed action or motion protection.
No task reset, teleportation, forces or truth access are permitted in policy.

Formal review is model self_reviewed. Require final visible open lid and
unlocked handle, gripper release and tool withdrawal, plus native evaluator.
Use frozen_reference from this agent's own experiment, with success experience
as the primary reference and failure experience for risk review. The freeze is
created automatically by the first success; code cannot be frozen for testing
before it. Changes to code, prompt or fixed parameters
start a new version and batch; retain all earlier results.
