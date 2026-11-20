"""Configuration-bound motion and gripper calibration from measured simulation probes."""
import hashlib
import json
import math
from pathlib import Path
import time

import numpy as np

from .io import sha256, write_json
from .session import Action, RobotSession


def _identity(arm, platform):
    for key in ("platform", "robot", "adapter_revision", "configuration"):
        if not platform.get(key):
            raise ValueError(f"Calibration identity requires {key}")
    return {
        "platform": platform,
        "tool": arm.tool,
        "controller": arm.capabilities(),
        "motion_contract": arm.contract.to_dict(),
        "base_sources": {name: sha256(Path(__file__).with_name(name)) for name in (
            "adapter.py", "controller.py", "geometry.py", "motion.py", "qualification.py",
            "session.py", "trajectory.py",
        )},
    }


def _fingerprint(identity):
    return hashlib.sha256(json.dumps(identity, sort_keys=True, allow_nan=False).encode()).hexdigest()


def calibrate(
    directory, arm, observer, platform, *, translation_world_m, rotation_vector_world_rad,
    speed_m_s, angular_speed_rad_s, position_tolerance_m, orientation_tolerance_rad,
    gripper=False, gripper_tolerance=.06,
):
    """Run caller-selected probes in a prechecked empty scene and persist measured evidence."""
    started = time.monotonic()
    identity = _identity(arm, platform)
    fingerprint = _fingerprint(identity)
    for value in (position_tolerance_m, orientation_tolerance_rad, gripper_tolerance):
        if not math.isfinite(value) or value <= 0:
            raise ValueError("Calibration tolerances must be positive and finite")
    if (position_tolerance_m > arm.contract.endpoint_position_limit_m or
            orientation_tolerance_rad > arm.contract.endpoint_angle_limit_rad or gripper_tolerance >= .5):
        raise ValueError("Calibration tolerances exceed the measurement acceptance range")
    if gripper and "open_gripper" not in arm.capabilities()["actions"]:
        raise ValueError("Gripper calibration requires an adapter with a gripper")
    for value in (translation_world_m, rotation_vector_world_rad):
        vector = np.asarray(value, dtype=float)
        if vector.shape != (3,) or not np.isfinite(vector).all() or not np.any(vector):
            raise ValueError("Calibration requires finite, nonzero XYZ probe vectors")
    if np.linalg.norm(rotation_vector_world_rad) >= math.pi:
        raise ValueError("Calibration rotation must be under pi radians")
    if (not 0 < speed_m_s <= arm.max_linear_speed_m_s or
            not 0 < angular_speed_rad_s <= arm.max_angular_speed_rad_s):
        raise ValueError("Calibration speed exceeds the configured range")

    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=False)
    session = RobotSession(arm, observer, require_observation=False)
    position, orientation = arm.read_tcp_pose()
    return_to_start = Action("move_tcp_pose", {
        "position_world_m": position, "quaternion_wxyz": orientation,
        "speed_m_s": speed_m_s, "angular_speed_rad_s": angular_speed_rad_s,
        "motion_context": "empty",
    })
    actions = [
        Action("move_relative", {"delta_world_m": translation_world_m, "speed_m_s": speed_m_s,
                                 "motion_context": "empty"}),
        return_to_start,
        Action("rotate_relative", {"rotation_vector_world_rad": rotation_vector_world_rad,
                                   "angular_speed_rad_s": angular_speed_rad_s, "motion_context": "empty"}),
        return_to_start,
    ]
    if gripper:
        actions = [Action("open_gripper", {}), *actions, Action("close_gripper", {}),
                   Action("open_gripper", {})]
    reports = session.execute_plan(actions)
    motion = [report for report in reports if report["action"] in
              {"move_tcp_pose", "move_relative", "rotate_relative"}]
    motion_passed = len(motion) == 4 and all(
        report["success"] and report["details"]["endpoint_error_m"] <= position_tolerance_m
        and report["details"]["orientation_error_rad"] <= orientation_tolerance_rad
        for report in motion
    )
    claw = [report for report in reports if report["action"] in {"open_gripper", "close_gripper"}]
    gripper_passed = gripper and len(claw) == 3
    for report, expected in zip(claw, (1., 0., 1.)):
        opening = report["details"].get("normalized_opening_per_joint")
        gripper_passed = gripper_passed and bool(
            report["success"] and opening and all(abs(value - expected) <= gripper_tolerance for value in opening)
        )

    evidence = directory / "probes.json"
    write_json(evidence, {
        "fingerprint": fingerprint, "reports": reports,
        "position_tolerance_m": position_tolerance_m,
        "orientation_tolerance_rad": orientation_tolerance_rad,
        "gripper_tolerance": gripper_tolerance, "motion_passed": motion_passed,
        "gripper_passed": gripper_passed,
        "wall_s": time.monotonic() - started,
    })
    certificate = directory / "qualification.json"
    write_json(certificate, {
        "scope": "empty_scene_near_probe_pose", "identity": identity, "fingerprint": fingerprint,
        "motion_passed": motion_passed, "gripper_passed": gripper_passed,
        "probe_sha256": sha256(evidence),
    })
    return certificate


def verify_qualification(certificate, arm, platform, *, require_gripper=False):
    certificate = Path(certificate)
    record = json.loads(certificate.read_text(encoding="utf-8"))
    if (record["fingerprint"] != _fingerprint(_identity(arm, platform)) or
            record["fingerprint"] != _fingerprint(record["identity"])):
        raise ValueError("Calibration configuration, adapter or Base source changed")
    evidence = certificate.parent / "probes.json"
    if not evidence.is_file() or sha256(evidence) != record["probe_sha256"]:
        raise ValueError("Calibration measurement evidence is missing or changed")
    probe = json.loads(evidence.read_text(encoding="utf-8"))
    if (probe["fingerprint"] != record["fingerprint"] or
            any(probe[key] != record[key] for key in ("motion_passed", "gripper_passed"))):
        raise ValueError("Calibration verdict does not match the measured evidence")
    if probe["motion_passed"] is not True or (require_gripper and probe["gripper_passed"] is not True):
        raise ValueError("Required motion or gripper probe did not pass")
    return record
