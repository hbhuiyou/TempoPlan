"""Build and select auditable 90/10 episode references."""
import json
from pathlib import Path


def episode_case(case_id, episode, decision_parameters=None):
    return {
        "case_id": case_id,
        "phase": episode.get("phase"),
        "layout_id": episode.get("layout_id"),
        "native_passed": bool(episode.get("evaluator", {}).get("passed")),
        "visual_passed": bool(episode.get("score", {}).get("visual_passed")),
        "within_deadline": bool(episode.get("score", {}).get("deadline_met")),
        "failure_category": episode.get("failure_category"),
        "evaluator": episode.get("evaluator", {}),
        "score": episode.get("score", {}),
        "decision_parameters": decision_parameters or {},
        "episode_sha256": episode.get("episode_sha256"),
    }


def load_development_cases(experiment_directory):
    root = Path(experiment_directory)
    cases = []
    experiments = sorted(root.glob("experiment_v*")) if (root / "experiment_v1").exists() else [root]
    for experiment in experiments:
        for path in sorted((experiment / "episodes/development/dev_00").glob("attempt_*/episode.json")):
            episode = json.loads(path.read_text())
            case_id = f"development:{experiment.name}:{path.parent.name}"
            cases.append(episode_case(case_id, episode))
    return cases


def build_casebook(development_cases, test_cases):
    eligible = [case for case in [*development_cases, *test_cases]
                if case["native_passed"] and case["visual_passed"] and case["within_deadline"]]
    failures = [case for case in [*development_cases, *test_cases] if case not in eligible]
    return {
        "reference_mode": "rolling_completed",
        "decision_priority": "90/10",
        "success_role": "primary_judgment",
        "failure_role": "risk_review_and_refinement",
        "success_cases": eligible,
        "failure_cases": failures,
        "test_case_ids": [case["case_id"] for case in test_cases],
    }
