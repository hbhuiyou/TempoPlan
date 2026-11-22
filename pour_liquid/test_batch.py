"""Execute the predeclared rolling-reference native-evaluator test batch.

The batch never depends on author archives: the case reference defaults to this
experiment's own development episodes, and a formal run is refused until the
experiment records a verifiable first success.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time

from robot_base.experiment import Experiment
from robot_base.evaluation import wilson_interval
from robot_base.io import sha256, write_json
from pour_liquid.case_memory import build_casebook, episode_case, load_development_cases


ROOT = Path(__file__).resolve().parents[1]
MASTER_SEED = 42
COUNT = 30
NAMESPACE = "LabUtopia-Level2-PourLiquid"


def derived_seed(layout_id):
    value = f"{NAMESPACE}:{MASTER_SEED}:{layout_id}".encode("utf-8")
    return int(hashlib.sha256(value).hexdigest()[:8], 16)


def collect_test_cases(directory, rows):
    cases = []
    for row in rows:
        episode_path = directory / "episodes/test" / row["layout_id"] / "episode.json"
        if not episode_path.is_file():
            continue
        episode = json.loads(episode_path.read_text())
        trace_path = episode_path.parent / "decision_trace.json"
        parameters = json.loads(trace_path.read_text()).get("parameters", {}) if trace_path.is_file() else {}
        case = episode_case(f"test:{row['layout_id']}", episode, parameters)
        case["episode_sha256"] = sha256(episode_path)
        cases.append(case)
    return cases


def require_success_record(directory):
    """Refuse a formal batch unless this experiment records a verifiable first success."""
    directory = Path(directory)
    freeze_path = directory / "freeze.json"
    if not freeze_path.is_file():
        raise ValueError(
            "No verifiable development success: freeze.json is missing under " + str(directory)
            + ". Complete a development episode first, tell the reproducer which route you take, "
            "and do not run this formal batch before that decision")
    frozen = json.loads(freeze_path.read_text())
    first = frozen.get("first_success")
    if not first:
        raise ValueError("freeze.json records no first success; complete development before testing")
    episode_path = directory / first / "episode.json"
    if not episode_path.is_file():
        raise ValueError("First-success episode record is missing: " + str(episode_path))
    episode = json.loads(episode_path.read_text())
    if not episode.get("score", {}).get("success_within_original_deadline"):
        raise ValueError("Recorded first success is not within the original deadline: " + first)
    return frozen


def verify_experiment(directory):
    require_success_record(directory)
    experiment = Experiment(directory, ROOT)
    definition = json.loads((directory / "experiment.json").read_text())
    frozen = experiment._verify_freeze(definition)
    layouts = definition["spec"]["test_layouts"]
    seeds = definition["spec"]["condition"]["layout_seeds"]
    if len(layouts) != COUNT or layouts != [f"test_{index:02d}" for index in range(COUNT)]:
        raise ValueError("Expected the frozen test_00 through test_29 layout list")
    if any(seeds.get(layout_id) != derived_seed(layout_id) for layout_id in layouts):
        raise ValueError("Frozen layout seed list does not match root seed 42")
    if frozen["policy"]["module"] != "pour_liquid.policy" or frozen["policy"]["name"] != "policy":
        raise ValueError("Unexpected frozen policy identity")
    return experiment, definition


def initialize_manifest(directory, definition, reference):
    path = directory / "test_manifest.json"
    if path.exists():
        return json.loads(path.read_text())
    manifest = {
        "protocol": "rolling_completed 90/10 references; case source defaults to this experiment",
        "master_seed": MASTER_SEED,
        "count": COUNT,
        "seed_derivation": definition["spec"]["condition"]["test_seed_protocol"]["derivation"],
        "judgment": "native PickPourTaskController._check_phase_success",
        "source_freeze_sha256": sha256(directory / "freeze.json"),
        "case_reference": (str(reference.relative_to(ROOT))
                           if reference.is_relative_to(ROOT) else str(reference)),
        "development_reference_freezes": {
            freeze.parent.name: sha256(freeze)
            for freeze in sorted(reference.glob("experiment_v*/freeze.json"))
        } or {directory.name: sha256(directory / "freeze.json")},
        "started_at_epoch": time.time(),
        "runs": [{"layout_id": f"test_{index:02d}", "seed": derived_seed(f"test_{index:02d}"),
                  "status": "pending"} for index in range(COUNT)],
    }
    write_json(path, manifest)
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--experiment", type=Path, required=True,
                        help="Frozen experiment directory that already records a first success")
    parser.add_argument("--development-reference", type=Path, default=None,
                        help="Optional external development archive; default uses this experiment's own episodes")
    parser.add_argument("--start", type=int, default=0)
    parser.add_argument("--end", type=int, default=COUNT)
    args = parser.parse_args()
    if not (0 <= args.start < args.end <= COUNT):
        parser.error("Require 0 <= --start < --end <= 30")
    directory = args.experiment.resolve()
    if not directory.is_relative_to(ROOT):
        parser.error("--experiment must stay inside the project")
    reference = args.development_reference.resolve() if args.development_reference else directory
    experiment, definition = verify_experiment(directory)
    manifest = initialize_manifest(directory, definition, reference)
    development_cases = load_development_cases(reference)
    if not any(case["native_passed"] and case["visual_passed"] and case["within_deadline"]
               for case in development_cases):
        raise ValueError("No confirmed development success in the case reference: " + str(reference))

    python = os.environ.get("ISAAC_SIM_PYTHON", "/root/isaacsim/python.sh")
    batch_start = time.time()
    for index in range(args.start, args.end):
        row = manifest["runs"][index]
        if row["status"] != "pending":
            raise ValueError(f"Refusing to repeat {row['layout_id']}: {row['status']}")
        layout_id = row["layout_id"]
        input_directory = directory / "case_inputs" / layout_id
        input_directory.mkdir(parents=True, exist_ok=False)
        prior_cases = collect_test_cases(directory, manifest["runs"][:index])
        casebook = build_casebook(development_cases, prior_cases)
        casebook["case_scope"] = {
            "initial_success_and_risk_cases": ("this experiment's own development episodes"
                                               if reference == directory else str(reference)),
            "rolling_cases": "completed formal tests with lower layout index in this batch",
            "excluded_cases": "test attempts from any other batch",
        }
        casebook_path = input_directory / "casebook.json"
        write_json(casebook_path, casebook)
        output = directory / "episodes/test" / layout_id
        log_path = directory / f"{layout_id}.log"
        command = [python, "-m", "pour_liquid.test_episode", "--experiment", str(directory),
                   "--layout", layout_id, "--seed", str(row["seed"]),
                   "--casebook", str(casebook_path), "--output", str(output)]
        environment = os.environ.copy()
        environment["LABUTOPIA_REPO"] = "/root/LabUtopia"
        environment["PYTHONPATH"] = f"{ROOT}:{environment.get('LABUTOPIA_DEPS', '/root/work/verify_gpu/deps')}:{environment.get('PYTHONPATH', '')}"
        for name in ("HTTP_PROXY", "HTTPS_PROXY", "ALL_PROXY", "http_proxy", "https_proxy", "all_proxy"):
            environment.pop(name, None)
        started = time.time()
        with log_path.open("w", encoding="utf-8") as log:
            result = subprocess.run(command, cwd=ROOT, env=environment, stdout=log,
                                    stderr=subprocess.STDOUT, check=False)
        row.update(started_epoch=started, finished_epoch=time.time(), return_code=result.returncode,
                   status="completed" if result.returncode == 0 else "process_error",
                   casebook=str(casebook_path.relative_to(directory)),
                   casebook_sha256=sha256(casebook_path))
        episode_path = output / "episode.json"
        if episode_path.is_file():
            episode = json.loads(episode_path.read_text())
            row.update(episode=str(episode_path.relative_to(directory)),
                       native_passed=episode.get("evaluator", {}).get("passed"),
                       native_reason=episode.get("evaluator", {}).get("reason"),
                       elapsed_sim_s=episode.get("elapsed_sim_s"),
                       native_evidence_sha256=episode.get("evaluator", {}).get("native_evidence_sha256"),
                       episode_sha256=sha256(episode_path))
            trace = output / "decision_trace.json"
            if trace.is_file():
                row["decision_trace"] = str(trace.relative_to(directory))
                row["decision_trace_sha256"] = sha256(trace)
        else:
            row["error"] = "No episode record; see launcher log"
        write_json(directory / "test_manifest.json", manifest)
        print(f"{index + 1:02d}/{COUNT} {layout_id} seed={row['seed']} status={row['status']} "
              f"native={row.get('native_passed', 'unavailable')} refs="
              f"{len(casebook['success_cases'])} success/{len(casebook['failure_cases'])} risk", flush=True)

    manifest["last_range"] = [args.start, args.end]
    manifest["finished_at_epoch"] = time.time()
    manifest["batch_wall_s"] = time.time() - batch_start
    scored = [row for row in manifest["runs"] if "native_passed" in row]
    native_successes = sum(bool(row["native_passed"]) for row in scored)
    manifest["native_summary"] = {
        "planned": COUNT,
        "started": sum(row["status"] != "pending" for row in manifest["runs"]),
        "scored": len(scored),
        "native_successes": native_successes,
        "incomplete": COUNT - len(scored),
        "success_rate": native_successes / len(scored) if scored else None,
        "confidence_interval_95": wilson_interval(native_successes, len(scored)),
    }
    write_json(directory / "test_manifest.json", manifest)
    write_json(directory / "summary.json", experiment.summary())
    write_json(directory / "native_summary.json", manifest["native_summary"])
    Experiment(directory, ROOT)._verify_freeze(definition)
    print(f"POUR_BATCH_COMPLETE native={native_successes}/{len(scored)}", flush=True)


if __name__ == "__main__":
    main()
