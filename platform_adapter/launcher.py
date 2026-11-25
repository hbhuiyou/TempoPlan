"""Launch the unchanged Pipette simulator backends in an Isaac Python process."""

import json
import os
import signal
import subprocess
import time

from platform_adapter.cap.equipment import ROOT
from robot_base.io import write_json

ISAAC_PYTHON = os.environ.get('ISAAC_SIM_PYTHON', '/isaac-sim/python.sh')
TOOL_CONFIG = ROOT / 'platform_adapter/config/cross_robot_tools/franka_panda.json'


def gpu_preflight(directory):
    program = ('import json,torch; '
               'print(json.dumps({"cuda":torch.cuda.is_available(),"count":torch.cuda.device_count(),'
               '"gpu":torch.cuda.get_device_name(0) if torch.cuda.is_available() else None}))')
    process = subprocess.run([ISAAC_PYTHON, '-c', program], capture_output=True, text=True, timeout=60)
    lines = [line for line in process.stdout.splitlines() if line.startswith('{')]
    if process.returncode or not lines:
        raise RuntimeError('CUDA preflight could not execute: ' + process.stderr[-1000:])
    result = json.loads(lines[-1])
    write_json(directory / 'preflight' / f'{time.time_ns()}.json', result)
    if not result['cuda'] or result['count'] < 1:
        raise RuntimeError('CUDA/GPU unavailable; no task episode started or counted')
    return result


def launch(folder, layouts, condition, layout, deadline, qualification=None, on_running=None):
    from platform_adapter.cap.client import RobotAPI

    env = dict(os.environ, PYTHONPATH=str(ROOT), PYTHONDONTWRITEBYTECODE='1',
               PYTHONHASHSEED='0', OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    command = [ISAAC_PYTHON, '-u', '-m', 'platform_adapter.bridge', '--headless',
               '--run', str(folder), '--task', condition['task'], '--layout', layout,
               '--layouts', str(layouts), '--budget', str(deadline),
               '--backend', condition['backend'], '--seed', str(condition['seed']),
               '--robot', condition['robot'], '--solver', condition['solver'],
               '--motion-policy', condition['tcp_motion_policy'],
               '--tool', str(TOOL_CONFIG)]
    if qualification:
        command += ['--qualification', qualification]

    with (folder / 'simulator.log').open('w', encoding='utf-8') as log:
        process = subprocess.Popen(command, cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        try:
            write_json(folder / 'process.json', {'pid': process.pid, 'command': command})
            deadline_wall = time.monotonic() + 240
            while not (folder / 'ready.json').exists():
                if process.poll() is not None:
                    raise RuntimeError('Simulator startup failed; inspect simulator.log')
                if time.monotonic() >= deadline_wall:
                    raise TimeoutError('Simulator startup exceeded 240 s')
                time.sleep(.2)
            if on_running is not None:
                RobotAPI(folder).call('start_evaluation')
                on_running()
            print(json.dumps({'ready': str(folder), 'backend': condition['backend'],
                              'deadline_sim_s': deadline}), flush=True)
            while not (folder / 'private/evaluation.json').exists():
                if process.poll() is not None:
                    if on_running is None and process.returncode == 0:
                        break
                    raise RuntimeError('Simulator terminated before finish')
                time.sleep(.2)
        finally:
            if process.poll() is None:
                if not (folder / 'private/evaluation.json').exists():
                    os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
