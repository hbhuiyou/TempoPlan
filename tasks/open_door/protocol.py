"""Predeclared layouts and budgets for Level-3 Open Door."""
import json
from pathlib import Path

PLAN_PATH = Path(__file__).with_name("experiment.plan.json")
PLAN = json.loads(PLAN_PATH.read_text(encoding="utf-8"))
SPEC = PLAN["spec"]
LAYOUTS = SPEC["condition"]["layouts"]
DEVELOPMENT = SPEC["development_layouts"]
VIEWS = ("front", "oblique")
