# Pipette platform adapter

Task entry points live in `tasks/`. This directory manages Isaac Lab subprocesses, file RPC, and native Pipette scenes and evaluators. Tasks use the platform deadline. `evidence.py` archives episode evidence for Base scoring and reporting.

| Location | Purpose |
|---|---|
| `bridge.py`, `launcher.py` | Start native Pipette, select a backend, and manage the episode process |
| `cap/`, `ablation/` | Robot RPC, observations, depth archives, and shared bridge base classes |
| `cross_robot/` | Tube pickup TCP motions, recipes, calibration, and qualification |
| `modular/`, `recovery/`, `generalization/` | Original skills, limited recovery, and compositions for the other four tasks |
| `config/` | Tool, arm, and historical layout configuration |
| `review.py`, `evidence.py` | Record actual visual review and archive native evaluation, feedback, and evidence hashes |
