# Pipette task entry points

Each task has its own runnable package, development layout, first-success archive, and test ledger. Derive target poses and action parameters from current images and robot state. Formal testing freezes the execution code, configuration, model conditions, and available modules.

| Task package | Backend | Original policy entry and parameter source |
|---|---|---|
| [Pick up the tube](pick_up_the_tube/) | TCP | [Grasp recipe](../platform_adapter/cross_robot/recipes.py) and [interactive control](../platform_adapter/cross_robot/control.py). The recipe supplies rim offsets, lifts, and speeds for two grasps. |
| [Pick up and transfer the pipette](pick_up_the_pipette/) | `frozen_v2` | [Grasp, withdrawal, and transport stages](pick_up_the_pipette/policy.py). Localize the white handle, inspect after lifting and withdrawing, and recheck during transport and at arrival. |
| [Close the centrifuge lid](close_the_centrifuge_lid/) | `frozen_v2` | [Approach, force press, and stability stages](../platform_adapter/generalization/programs.py). Localize the free edge of the lid in the current top view. |
| [Take a Petri dish out of the incubator](take_out_the_petri_dish/) | `frozen_v2` | The [dish recipe](../platform_adapter/generalization/programs.py) reuses [lateral grasp and withdrawal](../platform_adapter/modular/programs.py). Relocalize the dish edge before removing it. |
| [Place the centrifuge tube on the balance](place_the_centrifuge_tube_on_the_balance/) | `frozen_v2` | [Tube grasp and placement stages](place_the_centrifuge_tube_on_the_balance/policy.py). Localize the cap and weigh pan from current images. Use wrist RGB when fixed views cannot confirm the grasp. Inspect stability after release and withdrawal. |

See the [project README](../README.md) for the common commands and episode directories. Each experiment uses its own evaluation, action, and image evidence for test admission and scoring.

For pipette pickup, call `attempt` through `platform_adapter.generalization.act.act` and submit the post-lift verdict with `assess`. After confirming `held`, use `continue` to transport in segments. Observe after each segment. The balance task uses `skills` from the same module for transport, release, and withdrawal after confirming the grasp. Allow at most two actual grasps per episode and use fresh images for a retry contact point.
