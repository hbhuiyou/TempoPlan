"""Portable development, freeze and held-out evaluation with durable run records."""
from collections import Counter
from contextlib import contextmanager
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
import hashlib
import inspect
import json
import math
import os
from pathlib import Path
import re
import shutil
from tempfile import TemporaryDirectory
import time
import warnings

from . import records
from .adapter import EpisodeAdapter, InfrastructureError
from .dual_session import DualRobotSession
from .evaluation import score_episode, wilson_interval
from .io import json_default, sha256, write_json
from .preflight import check_task_deadline, validate_evaluator
from .qualification import verify_qualification
from .session import RobotSession


@dataclass(frozen=True)
class ExperimentSpec:
    development_layouts: tuple[str, ...]
    test_layouts: tuple[str, ...]
    original_deadline_s: float
    development_budget_s: float  # Compatibility field; must equal original_deadline_s.
    required_verdict: str
    condition: dict
    max_grasp_attempts: int = 2
    max_infrastructure_retries: int = 0  # Legacy input; read only through from_definition().
    max_unscored_retries: int = 10
    require_gripper: bool = False
    test_review_source: str = "independent"
    policy_config: dict | None = field(default=None, kw_only=True)

    @classmethod
    def from_definition(cls, payload):
        """Build a spec from experiment.json, mapping the legacy retry field once."""
        data = dict(payload)
        legacy = data.pop("max_infrastructure_retries", None)
        if legacy not in (None, 0) and "max_unscored_retries" not in data:
            warnings.warn("max_infrastructure_retries is legacy; use max_unscored_retries",
                          DeprecationWarning, stacklevel=2)
            data["max_unscored_retries"] = legacy
        return cls(**data)

    def to_definition(self):
        """Serialize the spec without deprecated fields."""
        data = asdict(self)
        data.pop("max_infrastructure_retries", None)
        return data

    def __post_init__(self):
        layouts = (*self.development_layouts, *self.test_layouts)
        if (not self.development_layouts or not self.test_layouts or
                len(layouts) != len(set(layouts)) or
                any(not re.fullmatch(r"[A-Za-z0-9_-]+", name) for name in layouts)):
            raise ValueError("Declare distinct, nonempty development and test layout IDs")
        if any(not math.isfinite(value) or value <= 0
               for value in (self.original_deadline_s, self.development_budget_s)):
            raise ValueError("Declare positive simulation time budgets")
        if not math.isclose(self.development_budget_s, self.original_deadline_s, rel_tol=0, abs_tol=1e-9):
            raise ValueError("Development budget must equal the platform original deadline; start a new experiment for legacy expanded-budget records")
        if (type(self.max_grasp_attempts) is not int or self.max_grasp_attempts < 1 or
                type(self.max_unscored_retries) is not int or self.max_unscored_retries < 0):
            raise ValueError("Declare valid grasp and unscored retry counts")
        if not self.required_verdict.strip() or not self.condition:
            raise ValueError("Declare the required visual verdict and experiment conditions")
        if self.policy_config is not None:
            if not isinstance(self.policy_config, dict):
                raise ValueError("policy_config must be a JSON object")
            try:
                json.dumps(self.policy_config, sort_keys=True, allow_nan=False, default=json_default)
            except (TypeError, ValueError) as exc:
                raise ValueError("policy_config must be JSON-serializable") from exc
        if self.test_review_source not in {"independent", "self_reviewed"}:
            raise ValueError("Declare the formal visual review source")


@dataclass(frozen=True)
class VisualReview:
    verdict: str
    evidence: tuple[str, ...]
    source: str


def _read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def _utc(epoch):
    return datetime.fromtimestamp(epoch, timezone.utc).isoformat()


def _policy_identity(policy, config=None):
    implementation = policy if inspect.isfunction(policy) or inspect.ismethod(policy) else type(policy)
    try:
        source = inspect.getsource(implementation)
    except (OSError, TypeError) as exc:
        raise ValueError("Use a policy callable with source code available to freeze") from exc
    identity = {"module": implementation.__module__, "name": implementation.__qualname__,
                "sha256": hashlib.sha256(source.encode("utf-8")).hexdigest()}
    if config is not None:
        payload = json.dumps(config, sort_keys=True, ensure_ascii=False, allow_nan=False, default=json_default)
        identity["config_sha256"] = hashlib.sha256(payload.encode("utf-8")).hexdigest()
    return identity


def _failed_episode_category(row):
    score = row.get("score", {})
    if row["status"] == "running" or records.is_successful(row):
        return None
    if "failure_category" in row:
        return row["failure_category"]
    if row["status"] != "completed":
        return row["status"]
    if not row.get("evaluator", {}).get("passed"):
        return "task_evaluator"
    if not score.get("visual_passed"):
        return "visual_review"
    return "unclassified"


def _is_unscored(row):
    """An attempt that neither scores nor consumes the layout's formal slot."""
    return records.is_unscored(row)


class EvidenceArchiveError(RuntimeError):
    """An episode finished but its evidence could not be archived safely."""


def _effective_policy_config(policy):
    """Read the effective configuration a policy exposes, if it provides one."""
    provider = getattr(policy, "effective_config", None)
    if provider is None:
        return None
    value = provider() if callable(provider) else provider
    if not isinstance(value, dict):
        raise ValueError("Policy effective_config must be a JSON object")
    try:
        json.dumps(value, sort_keys=True, allow_nan=False, default=json_default)
    except (TypeError, ValueError) as exc:
        raise ValueError("Policy effective_config must be JSON-serializable") from exc
    return value


class Experiment:
    def __init__(self, directory, project_root):
        self.directory = Path(directory).resolve(strict=True)
        self.root = Path(project_root).resolve(strict=True)

    @classmethod
    def create(cls, directory, project_root, spec, *, source_files, qualification):
        directory = Path(directory)
        root = Path(project_root).resolve(strict=True)
        files = sorted({cls._inside(root, name).relative_to(root).as_posix() for name in source_files})
        if not files:
            raise ValueError("Declare the files to freeze, including platform and task configuration")
        if isinstance(qualification, dict):
            if len(qualification) != 2 or any(not isinstance(name, str) or not name.strip()
                                             for name in qualification):
                raise ValueError("Declare one qualification for each of two named arms")
            qualification = {name: cls._qualification_path(root, path)
                             for name, path in qualification.items()}
            if len({Path(path).parent for path in qualification.values()}) != 2:
                raise ValueError("Each arm needs a separate calibration directory")
        else:
            qualification = cls._qualification_path(root, qualification)
        certificates = qualification.values() if isinstance(qualification, dict) else (qualification,)
        calibration_times = [_read((root / path).with_name("probes.json")).get("wall_s")
                             for path in certificates]
        calibration_wall_s = (sum(calibration_times) if all(value is not None for value in calibration_times)
                              else None)
        json.dumps(spec.to_definition(), allow_nan=False)
        directory.mkdir(parents=True, exist_ok=False)
        instance = cls(directory, root)
        write_json(directory / "experiment.json", {
            "spec": spec.to_definition(), "source_files": files,
            "qualification": qualification,
            "calibration_wall_s": calibration_wall_s,
            "development_started_epoch": time.time(),
        })
        write_json(directory / "pauses.json", [])
        return instance

    @staticmethod
    def _inside(root, name):
        path = (root / name).resolve(strict=True)
        if not path.is_relative_to(root) or not path.is_file():
            raise ValueError(f"Expected a regular project file: {name}")
        return path

    @classmethod
    def _qualification_path(cls, root, name):
        path = cls._inside(root, Path(name).resolve(strict=True))
        cls._inside(root, path.parent / "probes.json")
        return path.relative_to(root).as_posix()

    @contextmanager
    def _lock(self):
        with (self.directory / ".experiment.lock").open("a+b") as stream:
            stream.seek(0)
            try:
                if os.name == "nt":
                    import msvcrt
                    msvcrt.locking(stream.fileno(), msvcrt.LK_NBLCK, 1)
                else:
                    import fcntl
                    fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError as exc:
                raise RuntimeError("Another process is updating this experiment") from exc
            yield

    def _sources(self, definition):
        qualification = definition["qualification"]
        paths = list(definition["source_files"])
        for name in qualification.values() if isinstance(qualification, dict) else (qualification,):
            path = self._inside(self.root, name)
            paths.extend((path, path.parent / "probes.json"))
        files = [self._inside(self.root, name) for name in paths]
        return {path.relative_to(self.root).as_posix(): sha256(path) for path in files}

    def _episodes(self, *, phase=None, layout=None):
        pattern = Path("episodes") / (phase or "*") / (layout or "*") / "attempt_*" / "episode.json"
        return [_read(path) for path in sorted(self.directory.glob(pattern.as_posix()))]

    def episodes(self):
        """Return the recorded episodes in run order."""
        return self._episodes()

    @staticmethod
    def _first_success(episodes):
        return min((row for row in episodes if row["phase"] == "development"
                    and records.is_successful(row)),
                   key=lambda row: row["finished_epoch"], default=None)

    def pause_development(self, reason):
        if not reason.strip():
            raise ValueError("Record a reason for the development pause")
        with self._lock():
            path = self.directory / "pauses.json"
            pauses = _read(path)
            if self._first_success(self._episodes()) or (pauses and pauses[-1]["end"] is None):
                raise ValueError("Development has already succeeded or is paused")
            pauses.append({"start": time.time(), "end": None, "reason": reason})
            write_json(path, pauses)

    def resume_development(self):
        with self._lock():
            path = self.directory / "pauses.json"
            pauses = _read(path)
            if not pauses or pauses[-1]["end"] is not None:
                raise ValueError("Development is not paused")
            pauses[-1]["end"] = time.time()
            write_json(path, pauses)

    def record_interruption(self, phase, layout_id, reason):
        """Close a stranded attempt after the operator confirms it has stopped."""
        if not reason.strip():
            raise ValueError("Record why the running attempt was interrupted")
        with self._lock():
            running = [row for row in self._episodes() if row["phase"] == phase and
                       row["layout_id"] == layout_id and row["status"] == "running"]
            if len(running) != 1:
                raise ValueError("Expected one interrupted running attempt")
            episode = running[0]
            directory = (self.directory / episode["run"]).resolve()
            if not directory.is_relative_to(self.directory / "episodes"):
                raise ValueError("Interrupted episode path escapes the experiment")
            episode.update(status="execution_error" if episode["evaluation_started"] else "infrastructure_error",
                           failure_category="interrupted", reason=reason, finished_epoch=time.time())
            write_json(directory / "episode.json", episode)

    def freeze(self):
        """Save the exact successful recipe. Can be retried after an interrupted save."""
        with self._lock():
            self._freeze(_read(self.directory / "experiment.json"), self._first_success(self._episodes()))

    def _freeze(self, definition, first):
        if first is None:
            raise ValueError("Complete a successful development episode before freezing")
        if (self.directory / "freeze.json").exists():
            self._verify_freeze(definition)
            return
        sources = self._sources(definition)
        if sources != first["source_hashes"] or first["definition_sha256"] != sha256(self.directory / "experiment.json"):
            raise ValueError("Experiment conditions or files changed after first success")
        snapshot = self.directory / "source_snapshot"
        if snapshot.resolve() != snapshot:
            raise ValueError("Frozen source snapshot must be a regular directory")
        for name, digest in sources.items():
            path = snapshot / name
            if not path.resolve().is_relative_to(snapshot):
                raise ValueError(f"Frozen source destination escapes the snapshot: {name}")
            path.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(self._inside(self.root, name), path)
            if sha256(path) != digest:
                raise ValueError(f"Source changed while copying: {name}")
        write_json(self.directory / "freeze.json", {
            "first_success": first["run"], "definition_sha256": first["definition_sha256"],
            "sources": sources, "policy": first["policy"], "frozen_epoch": time.time(),
        })

    def _verify_freeze(self, definition):
        path = self.directory / "freeze.json"
        if not path.is_file():
            raise ValueError("Complete and freeze development before formal evaluation")
        frozen = _read(path)
        if not records.has_first_success(frozen):
            raise ValueError("This freeze records no development success")
        current = self._sources(definition)
        if (frozen["definition_sha256"] != sha256(self.directory / "experiment.json") or
                frozen["sources"] != current):
            raise ValueError("Frozen experiment conditions or files changed")
        for name, digest in frozen["sources"].items():
            if sha256(self._inside(self.directory / "source_snapshot", name)) != digest:
                raise ValueError(f"Frozen source snapshot changed: {name}")
        return frozen, current

    def success_record(self):
        """Return this experiment's verifiable first-success record, or None."""
        return records.success_record(self.directory)

    def test_ready(self):
        """Return the success record required before a formal test batch."""
        return records.require_success(self.directory)

    def run(self, phase, layout_id, *, arm, platform: EpisodeAdapter, identity,
            policy, review, force=None, contacts=None):
        """Run one layout with a single controller or two named, calibrated controllers."""
        started = time.monotonic()
        with self._lock():
            definition_file = self.directory / "experiment.json"
            definition = _read(definition_file)
            spec = ExperimentSpec.from_definition(definition["spec"])
            policy_identity = _policy_identity(policy, spec.policy_config)
            actual_policy_config = _effective_policy_config(policy)
            if actual_policy_config is not None:
                if spec.policy_config is None:
                    raise ValueError("Policy exposes effective_config; declare it in policy_config")
                if actual_policy_config != spec.policy_config:
                    raise ValueError("Policy effective config differs from the declared policy_config")
            if phase == "development":
                current_sources = self._sources(definition)
                if (self.directory / "freeze.json").exists():
                    raise ValueError("This experiment is frozen; create a new version to adjust the strategy")
                previous = self._episodes(phase="development")
                if self._first_success(previous) is not None:
                    raise ValueError("Development already succeeded; use the frozen test phase")
                pauses = _read(self.directory / "pauses.json")
                if pauses and pauses[-1]["end"] is None:
                    raise ValueError("Development is paused")
                layouts, budget = spec.development_layouts, spec.original_deadline_s
            elif phase == "test":
                frozen, current_sources = self._verify_freeze(definition)
                self.test_ready()
                if frozen["policy"] != policy_identity:
                    raise ValueError("Policy callable differs from the frozen development policy")
                layouts, budget = spec.test_layouts, spec.original_deadline_s
            else:
                raise ValueError("Use development or test phase")
            if layout_id not in layouts:
                raise ValueError("Layout was not declared for this phase")
            check_task_deadline(platform, layout_id, budget)
            same = self._episodes(phase=phase, layout=layout_id)
            if any(row["status"] == "running" for row in same):
                raise ValueError("Reconcile the interrupted episode before starting another")
            if phase == "test":
                scored = [row for row in same if not _is_unscored(row)]
                unscored = [row for row in same if _is_unscored(row)]
                if scored:
                    raise ValueError("Formal layout already has a scored attempt; no silent repeat")
                if len(unscored) > spec.max_unscored_retries:
                    raise ValueError("Formal layout exhausted its declared unscored retries")
            qualification = definition["qualification"]
            dual = isinstance(qualification, dict)
            if dual:
                if (not isinstance(arm, dict) or not isinstance(identity, dict) or
                        arm.keys() != qualification.keys() or identity.keys() != qualification.keys()):
                    raise ValueError("Controller, identity and qualification arm names must match")
                if force is not None or contacts is not None:
                    raise ValueError("Dual-arm sessions support Cartesian and gripper commands")
                allow_gripper = {
                    name: verify_qualification(
                        self._inside(self.root, path), arm[name], identity[name],
                        require_gripper=spec.require_gripper,
                    )["gripper_passed"]
                    for name, path in qualification.items()
                }
            else:
                if isinstance(arm, dict):
                    raise ValueError("Two arm controllers require two named qualifications")
                allow_gripper = verify_qualification(
                    self._inside(self.root, qualification), arm, identity,
                    require_gripper=spec.require_gripper,
                )["gripper_passed"]
            run = Path("episodes") / phase / layout_id / f"attempt_{len(same):03d}"
            directory = self.directory / run
            episode_path = directory / "episode.json"
            episode = {
                "run": run.as_posix(), "phase": phase, "layout_id": layout_id, "status": "running",
                "schema_version": records.RECORD_SCHEMA_VERSION,
                "started_epoch": time.time(), "evaluation_started": False,
                "definition_sha256": sha256(definition_file), "source_hashes": current_sources,
                "policy": policy_identity,
            }
            directory.parent.mkdir(parents=True, exist_ok=True)
            with TemporaryDirectory(prefix=".attempt-", dir=directory.parent) as temporary:
                prepared = Path(temporary)
                write_json(prepared / "episode.json", episode)
                (prepared / "events.jsonl").touch()
                prepared.rename(directory)
            failure = None
            archive_error = None
            session = None
            try:
                platform.reset(layout_id, directory)
                initial_sim_s = float(platform.sim_time_s())
                if not math.isfinite(initial_sim_s) or initial_sim_s < 0:
                    raise InfrastructureError("Platform returned an invalid starting clock")
                episode["evaluation_started"] = True
                episode["evaluation_started_epoch"] = time.time()
                write_json(episode_path, episode)

                def record(event):
                    event["recorded_utc"] = _utc(time.time())
                    with (directory / "events.jsonl").open("a", encoding="utf-8") as stream:
                        stream.write(json.dumps(event, ensure_ascii=False, allow_nan=False, default=json_default) + "\n")
                    if event["event"] == "action" and not event["success"]:
                        episode.update(failure_category=event["status"], reason=event["stop_reason"])

                options = dict(
                    record=record, allow_gripper=allow_gripper,
                    max_grasp_attempts=spec.max_grasp_attempts, deadline_sim_s=initial_sim_s + budget,
                )
                if dual:
                    session = DualRobotSession(arm, platform, **options)
                else:
                    session = RobotSession(arm, platform, force=force, contacts=contacts, **options)
                policy(session)
                before_evaluation = float(platform.sim_time_s())
                elapsed = before_evaluation - initial_sim_s
                if not math.isfinite(elapsed) or elapsed < 0:
                    raise InfrastructureError("Platform returned an invalid elapsed simulation time")
                episode["elapsed_sim_s"] = elapsed
                native = validate_evaluator(platform.evaluate())
                visual = review(session.observe)
                if platform.sim_time_s() != before_evaluation:
                    raise InfrastructureError("Evaluation or review advanced the simulation clock")
                if phase == "test" and visual.source != spec.test_review_source:
                    raise ValueError("Visual review source differs from the declared test protocol")
                evidence = [self._inside(directory, name).relative_to(directory).as_posix()
                            for name in visual.evidence]
                try:
                    hashes = {name: sha256(directory / name) for name in evidence}
                except (OSError, ValueError) as exc:
                    raise EvidenceArchiveError(f"Image evidence could not be archived: {exc}") from exc
                if (episode["definition_sha256"] != sha256(definition_file) or
                        episode["source_hashes"] != self._sources(definition) or
                        episode["policy"] != _policy_identity(policy, spec.policy_config)):
                    raise ValueError("Experiment conditions or sources changed during execution")
                score = score_episode(
                    evaluator_passed=native["passed"], action_error=session.action_failed,
                    elapsed_sim_s=elapsed, original_deadline_s=spec.original_deadline_s,
                    development_budget_s=spec.development_budget_s, visual_verdict=visual.verdict,
                    required_verdict=spec.required_verdict, visual_evidence=evidence, review_source=visual.source,
                )
                episode.update(score=score, status="completed", evaluator=native,
                               visual_review={**asdict(visual), "evidence": evidence},
                               visual_evidence_sha256=hashes)
                if not episode["score"]["deadline_met"]:
                    episode.update(failure_category="time_limit", reason="Original task deadline exceeded")
                elif not session.action_failed and not episode["score"]["success_within_original_deadline"]:
                    if not native["passed"]:
                        episode.update(failure_category="task_evaluator", reason=native.get("reason"))
                    else:
                        episode.update(failure_category="visual_review", reason=visual.verdict)
            except EvidenceArchiveError as exc:
                episode.update(status="infrastructure_error", failure_category="evidence_archive",
                               reason=str(exc))
                failure = exc
            except InfrastructureError as exc:
                stage = "after_start" if episode["evaluation_started"] else "before_start"
                episode.update(status="infrastructure_error", failure_category=f"infrastructure_{stage}",
                               reason=str(exc))
            except Exception as exc:
                if not episode["evaluation_started"]:
                    episode.update(status="infrastructure_error",
                                   failure_category="infrastructure_before_start", reason=str(exc))
                else:
                    episode.update(status="execution_error", reason=str(exc))
                failure = exc
            finally:
                if session is not None:
                    session.close()
                events = directory / "events.jsonl"
                try:
                    if events.is_file():
                        episode["events_sha256"] = sha256(events)
                except Exception as exc:
                    archive_error = exc
                    message = f"Event log could not be archived: {exc}"
                    if episode.get("status") in {"running", "completed"}:
                        episode.update(status="infrastructure_error",
                                       failure_category="evidence_archive", reason=message)
                    else:
                        episode["reason"] = (f"{episode.get('reason')}; {message}"
                                             if episode.get("reason") else message)
                episode.update(finished_epoch=time.time(), wall_s=time.monotonic() - started)
                write_json(episode_path, episode)
            if failure is not None:
                raise failure
            if archive_error is not None:
                raise RuntimeError("Event log could not be archived") from archive_error
            if phase == "development" and records.is_successful(episode):
                self._freeze(definition, episode)
            return episode

    def summary(self, detail=False, *, episodes=None):
        definition = _read(self.directory / "experiment.json")
        episodes = self._episodes() if episodes is None else episodes
        first = self._first_success(episodes)
        freeze_path = self.directory / "freeze.json"
        frozen = _read(freeze_path) if freeze_path.is_file() else {}
        paused = _read(self.directory / "pauses.json")
        start = definition["development_started_epoch"]
        end = first["finished_epoch"] if first else frozen.get("frozen_epoch", time.time())
        pause_s = sum(max(0, min(end, row["end"] or end) - max(start, row["start"])) for row in paused)
        tests = [row for row in episodes if row["phase"] == "test"]
        counted = [row for row in tests if records.is_scored(row)]
        successes = sum(records.is_successful(row) for row in counted)
        first_test_success = min(
            (row for row in counted if records.is_successful(row)),
            key=lambda row: row["finished_epoch"], default=None)
        planned = len(definition["spec"]["test_layouts"])
        test_sim_times = [elapsed for row in counted
                          if (elapsed := row.get("elapsed_sim_s", row.get("score", {}).get("elapsed_sim_s"))) is not None]
        test_failures = Counter(category for row in tests if (category := _failed_episode_category(row)) is not None)
        development_failures = Counter(category for row in episodes if row["phase"] == "development"
                                       and (category := _failed_episode_category(row)) is not None)
        summary = {
            "first_success": first["run"] if first else None,
            "first_test_success": first_test_success["run"] if first_test_success else None,
            "development_started_utc": _utc(start),
            "development_rounds": sum(row["evaluation_started"] for row in episodes
                                      if row["phase"] == "development" and row["status"] in
                                      {"completed", "execution_error"}),
            "development_wall_s": max(0, end - start - pause_s),
            "first_success_wall_s": max(0, end - start - pause_s) if first else None,
            "paused_wall_s": pause_s, "test_wall_s": (sum(row.get("wall_s", 0.) for row in counted)
                                                       if counted else None),
            "calibration_wall_s": definition.get("calibration_wall_s"),
            "test_sim_s": sum(test_sim_times) if test_sim_times else None,
            "test_sim_measured_attempts": len(test_sim_times),
            "development_failures_by_category": dict(sorted(development_failures.items())),
            "test_failures_by_category": dict(sorted(test_failures.items())),
            "started_tests": len({row["layout_id"] for row in tests if row["evaluation_started"]}),
            "planned_tests": planned, "scored_tests": len(counted), "successes": successes,
            "incomplete_tests": planned - len(counted),
            "interrupted_tests": sum(row.get("failure_category") == "interrupted" for row in tests),
            "infrastructure_failures": sum(row["status"] == "infrastructure_error" for row in tests),
            "infrastructure_failures_before_start": sum(
                row.get("failure_category") == "infrastructure_before_start" for row in tests),
            "infrastructure_failures_after_start": sum(
                row.get("failure_category") == "infrastructure_after_start" for row in tests),
            "success_rate": successes / len(counted) if counted else None,
            "confidence_interval_95": wilson_interval(successes, len(counted)),
            "visual_review_source": definition["spec"]["test_review_source"],
        }
        if detail:
            def rows(phase):
                return [{"layout_id": row["layout_id"], "run": row.get("run"), "status": row["status"],
                         "success": records.is_successful(row),
                         "reason": row.get("reason") or row.get("score", {}).get("reason")}
                        for row in episodes if row["phase"] == phase]
            summary["development_results"] = rows("development")
            summary["test_results"] = rows("test")
        return summary
