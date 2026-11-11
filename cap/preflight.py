import importlib.metadata
import json
from pathlib import Path
import platform
import subprocess
import sys
from cap.equipment import ROOT, PIPETTE, add_pipette, write_json


def main():
    import torch
    add_pipette()
    from Data.task_registry import get_task_preset
    task = get_task_preset('pick_up_the_tube')
    versions = {}
    for package in ['isaacsim', 'isaaclab', 'torch', 'numpy', 'opencv-python', 'Pillow']:
        try:
            versions[package] = importlib.metadata.version(package)
        except importlib.metadata.PackageNotFoundError:
            versions[package] = 'distribution metadata unavailable'
    gpu = subprocess.run(['nvidia-smi', '--query-gpu=name,driver_version,memory.total', '--format=csv,noheader'],
                         text=True, capture_output=True)
    data = {'python': sys.version, 'platform': platform.platform(), 'versions': versions,
            'cuda_available': torch.cuda.is_available(), 'gpu': gpu.stdout.strip(),
            'gpu_error': gpu.stderr.strip(), 'scene': str(PIPETTE / task.usd_path),
            'scene_exists': (PIPETTE / task.usd_path).is_file(), 'robot': task.robot_id,
            'task': task.task_id, 'success_height_delta_m': task.tube_eval.success_height_delta,
            'success_hold_s': task.tube_eval.success_hold_seconds, 'tilt_failure_deg': task.tube_eval.tilt_fail_deg,
            'timeout_sim_s': task.tube_eval.timeout_seconds,
            'scope': 'Isaac simulation only; no physical robot driver is connected'}
    write_json(ROOT / 'results/preflight.json', data)
    print(json.dumps(data, indent=2))
    if not data['cuda_available'] or not data['scene_exists']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
