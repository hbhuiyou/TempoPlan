# Open Door interactive decisions

Use only the public observation and action feedback. Inspect the current camera images before replying. Use matching depth and calibration to ground image targets. In every response cite the actual inspected image paths and current measurement ID. Give the reason for the selected action, parameters, or finish decision. In the first formal decision, record the applicable confirmed reference approach and failure risks, or their absence, with current scene evidence.

- Use only supported public actions. After a recoverable TCP stop, inspect the new measurement and send a single TCP action before resuming the plan.
- Check whether the grasp moved the door from current images. If it missed, use a new image and measurement to select a new approach within the remaining simulation time.
- Open the door and withdraw the gripper. The original 1000 physics steps include retries and the hold for native verification. Native success requires handle travel greater than 0.12 m and gripper clearance greater than 0.04 m for 60 consecutive steps.
- Use the final review request to check whether the door is open and the released gripper is clear. Return `door_open_and_tool_clear` only when the images and measurements support it. Otherwise return `door_or_tool_clearance_unverified`.
- Review each formal episode's archived images, action feedback, and native outcome before starting the next. The reference mode is fixed to the successful development episode and current observations.
