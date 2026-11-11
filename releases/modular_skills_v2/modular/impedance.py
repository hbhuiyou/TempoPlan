"""Temporary robot motor gains for force interaction, restored on every exit."""
from contextlib import contextmanager


@contextmanager
def arm_damping_mode(robot, joint_ids, damping=5.):
    original=robot.data.joint_damping[:,joint_ids].clone()
    try:
        robot.write_joint_damping_to_sim(damping,joint_ids=joint_ids)
        yield original
    finally:
        robot.write_joint_damping_to_sim(original,joint_ids=joint_ids)
