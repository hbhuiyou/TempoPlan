"""The public observe and act interface for a single simulation episode."""
from copy import copy, deepcopy
from dataclasses import dataclass
from inspect import signature
import math
from pathlib import Path
from uuid import uuid4

import numpy as np

from .adapter import (
    ContactAdapter, ForceAdapter, ForceCommand, InfrastructureError, MotionLimitError,
    ObservationAdapter,
)
from .controller import ContinuousController, EndpointMotionError, MotionError, PathTrackingError
from .records import (
    ENDPOINT_RETRY_REQUIRED, TCP_ACTIONS, TCP_RETRY_REQUIRED, TCP_RETRY_STATUSES, TRACKING_RETRY_REQUIRED,
)


@dataclass(frozen=True)
class Action:
    name: str
    parameters: dict


class _SimulationDeadline(RuntimeError):
    pass


class RobotSession:
    def __init__(
        self, arm: ContinuousController, observer: ObservationAdapter, *,
        force: ForceAdapter | None = None, contacts: ContactAdapter | None = None,
        require_observation=True, allow_gripper=True,
        deadline_sim_s=None, record=None,
    ):
        self._arm = copy(arm)
        self._observer = observer
        self._force = force
        self._contacts = contacts
        self._require_observation = require_observation
        self._record = record
        self._deadline_sim_s = deadline_sim_s
        if deadline_sim_s is not None:
            if not math.isfinite(deadline_sim_s) or deadline_sim_s < 0:
                raise ValueError("Invalid simulation deadline")
            self._arm._before_step = self._check_step
        self._measurement = None
        self._grasp_attempts = 0
        self.action_failed = False
        self._retry_pending = None
        self._closed = False
        self._actions = {name: getattr(self._arm, name) for name in arm.capabilities()["actions"]
                         if name != "read_tcp_pose"}
        if not allow_gripper:
            for name in ("open_gripper", "close_gripper"):
                self._actions.pop(name, None)
        if force is not None:
            self._actions["apply_force"] = self._apply_force

    def capabilities(self):
        return {
            **self._arm.capabilities(),
            "actions": list(self._actions),
            "camera_views": list(self._observer.camera_views),
            "contact_sensing": self._contacts is not None,
            "require_observation": self._require_observation,
        }

    @property
    def grasp_attempts(self):
        """Number of close commands sent to the controller in this episode."""
        return self._grasp_attempts

    @property
    def endpoint_retry_pending(self):
        return self.retry_pending == ENDPOINT_RETRY_REQUIRED

    @property
    def retry_pending(self):
        return self._retry_pending

    def close(self):
        """Expire action access when the owning episode has ended."""
        self._closed = True
        self._measurement = None

    def _emit(self, event):
        if self._record is not None:
            self._record(deepcopy(event))

    def _time(self):
        timestamp = float(self._observer.sim_time_s())
        if not math.isfinite(timestamp) or timestamp < 0:
            raise ValueError("Invalid platform simulation time")
        return timestamp

    def _pose(self):
        position, quaternion = self._arm.read_tcp_pose()
        return {"position_world_m": position, "quaternion_wxyz": quaternion}

    def _check_step(self):
        if self._time() + self._arm.dt > self._deadline_sim_s + 1e-9:
            raise _SimulationDeadline("Next simulation step would exceed the episode budget")

    def observe(self, views=(), *, include_contacts=False):
        """Capture requested public sensors and the TCP pose at one simulation time."""
        if self._closed:
            raise RuntimeError("The episode has ended")
        if isinstance(views, (str, bytes)):
            raise ValueError("Pass a sequence of camera names")
        views = tuple(views)
        if len(views) != len(set(views)) or not set(views) <= set(self._observer.camera_views):
            raise ValueError("Only declared camera views can be requested")
        if include_contacts and self._contacts is None:
            raise NotImplementedError("This platform does not expose contact sensing")

        self._measurement = None
        timestamp = self._time()
        cameras = self._observer.capture(views) if views else {}
        if set(cameras) != set(views):
            raise ValueError("The platform must return exactly the requested camera views")
        pose = self._pose()
        contacts = deepcopy(self._contacts.read_contacts()) if include_contacts else None
        if self._time() != timestamp:
            raise RuntimeError("Observation advanced simulation instead of reading one step")
        measurement_id = uuid4().hex
        observation = {
            "measurement_id": measurement_id,
            "sim_time_s": timestamp,
            "tcp_pose": pose,
            "cameras": deepcopy(cameras),
        }
        if include_contacts:
            observation["contacts"] = contacts
        self._measurement = (measurement_id, timestamp)
        files = {view: {name: str(value) for name, value in frame.items()
                        if name in {"rgb", "depth_m"} and isinstance(value, (str, Path))}
                 for view, frame in cameras.items()}
        event = {"event": "observation", "measurement_id": measurement_id,
                 "sim_time_s": timestamp, "views": list(views), "tcp_pose": pose, "files": files}
        if self._deadline_sim_s is not None:
            remaining = max(0., self._deadline_sim_s - timestamp)
            observation["remaining_sim_s"] = event["remaining_sim_s"] = remaining
        if include_contacts:
            event["contacts"] = contacts
        self._emit(event)
        return observation

    def execute(self, action: Action, *, measurement_id=None):
        return self.execute_plan([action], measurement_id=measurement_id)[0]

    def execute_plan(self, actions, *, measurement_id=None, retry_endpoint=False, retry_tracking=False):
        """Run actions in order until one stops. TCP recovery is always available.

        The former recovery flags remain accepted for existing callers.
        """
        if self._closed or self.action_failed:
            raise RuntimeError("This episode cannot execute further actions")
        actions = tuple(actions)
        if not actions:
            raise ValueError("At least one action is required")
        if any(not isinstance(action, Action) or action.name not in self._actions for action in actions):
            raise ValueError("All actions must be supported by this session")
        if self.retry_pending and not (len(actions) == 1 and actions[0].name in TCP_ACTIONS):
            raise ValueError("Complete the pending TCP recovery with a single TCP action before other actions")
        commands = []
        for action in actions:
            parameters = deepcopy(action.parameters)
            signature(self._actions[action.name]).bind(**parameters)
            commands.append(Action(action.name, parameters))
        closing = sum(action.name == "close_gripper" for action in actions)
        if closing > 1:
            raise ValueError("Review a new observation before issuing another grasp attempt")
        if (self._require_observation or self.retry_pending or (closing and self.grasp_attempts)
                or measurement_id is not None):
            if not self._measurement or (measurement_id, self._time()) != self._measurement:
                raise ValueError("A current, unused measurement_id is required")
        self._measurement = None

        plan_id = uuid4().hex if any(action.name in TCP_ACTIONS for action in actions) else None
        results = []
        for command in commands:
            report = self._execute(command, measurement_id, plan_id=plan_id)
            results.append(report)
            if not report["success"]:
                break
        return results

    def _execute(self, action, measurement_id, *, plan_id):
        tcp_action = action.name in TCP_ACTIONS
        started = start_pose = None
        details = {}
        status, reason = "completed", None
        try:
            started = self._time()
            start_pose = self._pose()
            if (self._deadline_sim_s is not None and
                    (started >= self._deadline_sim_s or
                     started + self._arm.dt > self._deadline_sim_s + 1e-9)):
                status, reason = "time_limit", "Episode simulation budget reached"
            else:
                parameters = deepcopy(action.parameters)
                method = self._actions[action.name]
                if action.name in {"open_gripper", "close_gripper"} and self._deadline_sim_s is not None:
                    parameters["remaining_sim_s"] = self._deadline_sim_s - started
                if action.name == "close_gripper":
                    self._grasp_attempts += 1
                details = method(**parameters)
                if details.get("settled") is False:
                    status = TCP_RETRY_REQUIRED if tcp_action else "unsettled"
                    reason = details["settling_stop_reason"]
        except MotionLimitError as exc:
            status, reason = "motion_limit", str(exc)
        except _SimulationDeadline as exc:
            status, reason = "time_limit", str(exc)
        except EndpointMotionError as exc:
            details = exc.details
            status = ENDPOINT_RETRY_REQUIRED if tcp_action else "tracking_error"
            reason = str(exc)
        except PathTrackingError as exc:
            details = exc.details
            status = TRACKING_RETRY_REQUIRED if tcp_action else "tracking_error"
            reason = str(exc)
        except MotionError as exc:
            status = TCP_RETRY_REQUIRED if tcp_action else "tracking_error"
            reason = str(exc)
        except InfrastructureError as exc:
            status, reason = "infrastructure_error", str(exc)
        except Exception as exc:
            status, reason = ("state_unavailable" if start_pose is None else "execution_error"), str(exc)

        end_pose, elapsed = None, None
        try:
            end_pose = self._pose()
            finished = self._time()
            elapsed = finished - started if started is not None else None
            if elapsed is not None and elapsed < 0:
                raise RuntimeError("Platform simulation time moved backwards")
            if ((status == "completed" or status in TCP_RETRY_STATUSES) and self._deadline_sim_s is not None and
                    finished > self._deadline_sim_s + 1e-9):
                status, reason = "time_limit", "Platform action exceeded the episode budget"
        except Exception as exc:
            elapsed = None
            if status == "completed" or status in TCP_RETRY_STATUSES:
                status = "state_unavailable"
            reason = f"{reason}; final state unavailable: {exc}" if reason else str(exc)
        report = {
            "event": "action", "action_id": uuid4().hex, "action": action.name,
            "requested": action.parameters, "measurement_id": measurement_id,
            "start_tcp_pose": start_pose, "end_tcp_pose": end_pose,
            "elapsed_sim_s": elapsed, "success": status == "completed",
            "status": status, "stop_reason": reason, "details": details,
        }
        if plan_id is not None:
            report["plan_id"] = plan_id
        if tcp_action:
            report["tcp_retry_enabled"] = True
        self._retry_pending = status if status in TCP_RETRY_STATUSES else None
        if not report["success"] and not self.retry_pending:
            self.action_failed = True
        self._emit(report)
        if status == "infrastructure_error":
            raise InfrastructureError(reason)
        return report

    def _apply_force(self, direction_world, force_n, max_travel_m, max_duration_s):
        direction = np.asarray(direction_world, dtype=float)
        if direction.shape != (3,) or not np.isfinite(direction).all() or not np.any(direction):
            raise ValueError("Expected a finite nonzero world direction")
        if any(not math.isfinite(value) or value <= 0 for value in (force_n, max_travel_m, max_duration_s)):
            raise ValueError("Force, travel and duration must be positive and finite")
        if self._deadline_sim_s is not None:
            remaining = self._deadline_sim_s - self._time()
            if remaining <= 0:
                raise _SimulationDeadline("No simulation budget remains for force control")
            max_duration_s = min(max_duration_s, remaining)
        direction = direction / np.max(np.abs(direction))
        direction = direction / np.linalg.norm(direction)
        try:
            self._force.apply_force(ForceCommand(direction.tolist(), force_n, max_travel_m, max_duration_s))
        finally:
            self._arm.adapter.stop_motion()
        return {}
