"""Load the predeclared Level-1 Shake experiment plan."""
import json
from pathlib import Path

PLAN_PATH = Path(__file__).with_name("experiment.plan.json")
PLAN = json.loads(PLAN_PATH.read_text())
DEVELOPMENT = tuple(PLAN["layouts"]["development_ids"])
HELD_OUT = tuple(PLAN["layouts"]["held_out_ids"])
LAYOUTS = PLAN["layouts"]["seeds"]
