"""Verify task metadata and read-only observations before calibration or runs."""
import math
from numbers import Real
from pathlib import Path

from .dual_session import DualRobotSession
from .session import RobotSession


def check_task_deadline(platform, layout_id, declared_s=None, *, required=False):
    """Verify the platform deadline when available, preserving legacy adapters."""
    read_deadline = getattr(platform, "task_deadline_s", None)
    if read_deadline is None:
        if required:
            raise ValueError("Provide task_deadline_s(layout_id) from the platform task configuration")
        return None
    deadline = read_deadline(layout_id)
    if isinstance(deadline, bool) or not isinstance(deadline, Real) or not math.isfinite(deadline) or deadline <= 0:
        raise ValueError(f"Invalid platform original deadline for {layout_id}: {deadline!r}")
    if declared_s is not None and not math.isclose(deadline, declared_s, rel_tol=0, abs_tol=1e-9):
        raise ValueError(f"Original deadline for {layout_id} is {deadline} s on the platform, declared {declared_s} s")
    return float(deadline)


def validate_evaluator(evaluator):
    """Require the boolean passed flag and text reason used by scoring and gates."""
    if (not isinstance(evaluator, dict) or type(evaluator.get("passed")) is not bool
            or not isinstance(evaluator.get("reason"), str)):
        raise ValueError("Evaluator must return a boolean 'passed' and a text 'reason'")
    return evaluator


def inspect_platform(platform, arm, *, layout_id, directory, views=(), declared_deadline_s=None):
    """Reset an inspection layout and check capabilities, synchronized reads and evaluator shape."""
    deadline = check_task_deadline(platform, layout_id, declared_deadline_s, required=True)
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=False)
    platform.reset(layout_id, directory)
    if isinstance(arm, dict):
        session = DualRobotSession(arm, platform, allow_gripper=dict.fromkeys(arm, False))
    else:
        session = RobotSession(arm, platform, allow_gripper=False)
    try:
        capabilities = session.capabilities()
        observation = session.observe(views)
        evaluator = validate_evaluator(platform.evaluate())
        if float(platform.sim_time_s()) != observation["sim_time_s"]:
            raise ValueError("Evaluator advanced the simulation clock during inspection")
        return {"layout_id": layout_id, "original_deadline_s": deadline,
                "capabilities": capabilities, "observation": observation,
                "evaluator": evaluator}
    finally:
        session.close()
