"""Strict JSON representation of unobserved evaluator metrics."""
import math


def finite_metrics(value):
    if isinstance(value, dict):
        return {key: finite_metrics(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite_metrics(item) for item in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value
