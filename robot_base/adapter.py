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
    joint_bounds_rad: tuple[tuple[str, float, float], ...] = ()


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
    def set_gripper(self, *, closed: bool, remaining_sim_s: float | None = None) -> None:
        """Execute the requested open or close action with the arm held.

        Implementations that step multiple times should stop at remaining_sim_s.
        Use the platform's measured limits and report a blocked action.
        """
        ...


class ObservationAdapter(Protocol):
    camera_views: Sequence[str]

    def sim_time_s(self) -> float:
        """Return the current simulation time without advancing it."""
        ...

    def capture(self, views: Sequence[str]) -> dict:
        """Return synchronized public camera frames from the current step."""
        ...


class InfrastructureError(RuntimeError):
    """A platform failure outside the task policy, eligible for declared retry."""


class EpisodeAdapter(ObservationAdapter, Protocol):
    def reset(self, layout_id: str, episode_directory) -> None:
        """Load the layout and use episode_directory for captured evidence."""
        ...

    def evaluate(self) -> dict:
        """Return the evaluator's passed flag and reason, without advancing time."""
        ...


class TaskDeadlineAdapter(Protocol):
    def task_deadline_s(self, layout_id: str) -> float:
        """Read the platform's original task duration without resetting the scene."""
        ...


@dataclass(frozen=True)
class ForceCommand:
    direction_world: Sequence[float]
    force_n: float
    max_travel_m: float
    max_duration_s: float


class ForceAdapter(Protocol):
    def apply_force(self, command: ForceCommand) -> None:
        """Apply the force within travel, duration and platform limits."""
        ...


class ContactAdapter(Protocol):
    def read_contacts(self) -> Sequence[dict]:
        """Return public sensor readings with world forces in newtons."""
        ...
