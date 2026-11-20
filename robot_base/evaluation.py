"""Task-neutral scoring for completed simulation episodes."""
import math


def score_episode(
    *, evaluator_passed, action_error, elapsed_sim_s, original_deadline_s, development_budget_s=None,
    visual_verdict, required_verdict, visual_evidence, review_source
):
    """Combine evaluator and visual evidence under the platform task deadline."""
    if not math.isfinite(elapsed_sim_s) or elapsed_sim_s < 0:
        raise ValueError("Elapsed simulation time must be finite and nonnegative")
    if development_budget_s is None:
        development_budget_s = original_deadline_s
    for budget in (original_deadline_s, development_budget_s):
        if not math.isfinite(budget) or budget <= 0:
            raise ValueError("Time budgets must be positive and finite")
    if not math.isclose(development_budget_s, original_deadline_s, rel_tol=0, abs_tol=1e-9):
        raise ValueError("Development budget must equal the platform original deadline")
    if review_source not in {"independent", "self_reviewed"}:
        raise ValueError("Specify whether the visual evidence was independently reviewed")
    if not isinstance(required_verdict, str) or not required_verdict.strip():
        raise ValueError("Declare a visual verdict before scoring")
    visual_passed = visual_verdict == required_verdict and bool(visual_evidence)
    complete = bool(evaluator_passed and not action_error and visual_passed)
    deadline_met = elapsed_sim_s <= original_deadline_s + 1e-6
    return {
        "complete": complete,
        "elapsed_sim_s": elapsed_sim_s,
        "deadline_met": deadline_met,
        "review_source": review_source,
        "visual_passed": visual_passed,
        "success_within_original_deadline": complete and deadline_met,
        "success_within_development_budget": complete and deadline_met,
    }


def wilson_interval(successes, total):
    """Return a 95% interval, or None for an untested batch."""
    if not isinstance(successes, int) or not isinstance(total, int) or not 0 <= successes <= total:
        raise ValueError("Expected integer counts with 0 <= successes <= total")
    if not total:
        return None
    z = 1.96
    rate = successes / total
    factor = 1 + z**2 / total
    center = (rate + z**2 / (2 * total)) / factor
    half_width = z * math.sqrt((rate * (1 - rate) + z**2 / (4 * total)) / total) / factor
    return [max(0., center - half_width), min(1., center + half_width)]
