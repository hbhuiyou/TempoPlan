"""The boundary between portable Cartesian control and a simulator."""
from dataclasses import dataclass
from typing import Protocol, Sequence


@dataclass(frozen=True)
class ArmState:
    """Measured end-effector state after the last physics step."""

    ee_position_world_m: Sequence[float]
    ee_quaternion_wxyz: Sequence[float]
    max_joint_speed_fraction: float
    gripper_opening: Sequence[float] = ()


@dataclass(frozen=True)
class CartesianCommand:
    """End-effector target and feedforward, all expressed in world axes."""

    ee_position_world_m: Sequence[float]
    ee_quaternion_wxyz: Sequence[float]
    linear_velocity_world_m_s: Sequence[float]
    angular_velocity_world_rad_s: Sequence[float]


class MotionLimitError(RuntimeError):
    """The simulator cannot execute the requested command within its limits."""


class ArmAdapter(Protocol):
    dt: float

    def read_state(self) -> ArmState:
        """Read the current robot state without advancing simulation."""
        ...

    def step(self, command: CartesianCommand) -> None:
        """Apply the requested target and advance one control period.

        Convert to platform commands and apply limits. Raise MotionLimitError
        when a limit prevents execution of the requested motion.
        """
        ...

    def stop_motion(self) -> None:
        """Clear feedforward and safely hold the arm, without advancing simulation."""
        ...


class GripperAdapter(Protocol):
    def set_gripper(self, *, closed: bool) -> None:
        """Execute the requested open or close action with the arm held.

        Use the platform's measured limits and report a blocked action.
        """
        ...
