# LabUtopia Level-3 Open Door

The entry point uses LabUtopia's `config/level3_open.yaml`, the Lab_001 scene, and a Franka Panda. The original deadline is 1,000 physics steps, or 16.67 simulation seconds at 60 Hz. The native `OpenTaskController._check_success()` requires the handle to move more than 12 cm and the gripper to be more than 4 cm from the handle for 60 consecutive steps.

The policy localizes the handle in current RGB-D and estimates door rotation from the panel depth. It checks panel displacement after a short pull to verify the grasp. It then opens the door along the hinge arc, releases, withdraws, and holds. The final `self_reviewed` verdict compares initial and final images and checks withdrawal distance. The native evaluator reads simulation state separately. Joint-speed utilization uses measured position differences between physics steps. `joint_speed_trace.csv` includes both finite-difference and PhysX velocities.

The [preregistered plan](experiment.plan.json) declares the development scene, six held-out layouts, deadline, retry limit, and reference scope. The test layouts cover three doors at two positions each. Each valid layout is scored once. In each episode, `door_decisions.jsonl` links RGB-D measurement IDs to targets, `events.jsonl` records actions and stop reasons, and `episode.json` records native evaluation and final visual review.

## Run the task

Run from the Coding Agent root. Isaac Sim Python defaults to `/root/isaacsim/python.sh` and LabUtopia to `/root/LabUtopia`. Override them with `ISAAC_SIM_PYTHON` and `LABUTOPIA_REPO`.

~~~bash
run=results/my_open_door
mkdir -p "$run"
bash tasks/open_door/run.sh calibrate --output "$run/calibration"
bash tasks/open_door/run.sh development \
  --experiment "$run/experiment" --calibration "$run/calibration" \
  --layout dev_00 --output "$run/development_01"
bash tasks/open_door/run.sh test \
  --experiment "$run/experiment" --calibration "$run/calibration" \
  --output "$run/formal_batch"
~~~

After a development failure, use a fresh `--output` with the same experiment directory. The first complete success produces `freeze.json` and freezes the execution code and calibration. The test entry point verifies the success record, executes the declared layouts, and updates `summary.json` and `REPORT.md`.
