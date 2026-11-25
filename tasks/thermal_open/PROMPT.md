# Strict original-deadline thermal cycler task

Success requires the native original check, completed TCP recovery where needed,
and reviewed release, withdrawal and stability within 22.5 simulation seconds. Development also
stops at 22.5s. Overtime never qualifies a first success or a freeze.

Use only RobotSession capabilities, robot state and current reviewed RGB-D.
Display each decision image in a separate tool call BEFORE submitting commands.
Ground the visible handle with Base RGB-D and retain measurement provenance.
Public CAD thermal_geometry is allowed for proposed hinge arcs, never live
instrument joints, target sites, expert paths or private evaluator truth.

Allowed modules: Base move_tcp_pose, move_relative, rotate_relative, hold,
open_gripper, close_gripper, and adapter set_gripper_opening. Allowed online
choices: approach waypoints, angle increments in lid[-1.9,0], latch[-.94,0],
grasp frames1/2 (90deg local-x offset), speed(.01,.25] m/s, angular speed
[.1,1.5]rad/s, gripper aperture[0,1], release order, hold times. Commands must
remain within actual capabilities. The TCP controller can stop an action with
`tracking_retry_required`, `endpoint_retry_required`, or `tcp_retry_required`.
Read the next observation, review its images, and submit one TCP move, rotation,
or hold with the new measurement ID. Continue the unfinished steps after
recovery and share the remaining task time. A platform protection, unavailable
state, or episode timeout ends the attempt.

Inspect shut lid and latch; approach, grip, lift latch and REVIEW. Finish unlock,
release, retreat and REVIEW before another grasp. Grip lid via raised handle,
lift and REVIEW, then open along CAD hinge arc. Review latch relative to lid.
If it folds back, optionally correct latch with lid open using a reviewed new
grasp; choose wrist-above frame when below-mechanism clearance is poor.
Consider retaining the first grip or rotating its frame only when current
image and clearance support it. After release withdraw and hold, then REVIEW.
At most4 closes; new image before each subsequent close. Partial-open moves
use contact_possible. Full-open does not alone prove object release.

Formal review is self_reviewed. Use frozen_reference from this agent's own
experiment. Success experience takes priority and failure experience supports
risk review. Development freezes automatically on first success; provided code
cannot be frozen for testing before a success. Record successes from actual runs.
Declare test seeds before execution. Changes to fixed policy parameters require
a new version and test batch; retain all earlier results.

Development contact-point calibration permits explicit world offsets up to15mm per axis relative to RGB-D/CAD targets. This is a task planning range, not a relaxation of robot tracking/workspace/speed protection. Record the selected offset and image evidence.
