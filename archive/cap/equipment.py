"""Read-only inventory and reproducible development/held-out placement generation."""
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
PIPETTE = Path('/root/Pipette')


def inside(path):
    path = Path(path).resolve()
    if not path.is_relative_to(ROOT):
        raise ValueError('Output must stay under Coding Agent')
    return path


def add_pipette():
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(PIPETTE / 'Scripts'))


def inventory():
    return {str(p.relative_to(PIPETTE)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(PIPETTE.rglob('*')) if p.is_file() and p.suffix in {'.py', '.sh', '.md', '.usd', '.usda'}}


def write_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + '\n')


def prepare():
    import numpy as np
    add_pipette()
    from Data.DomainRandomization.task_configs import TASK_DOMAIN_RANDOMIZATION_CONFIGS
    from Data.DomainRandomization.sampling import sample_group_offsets
    cfg = TASK_DOMAIN_RANDOMIZATION_CONFIGS['pick_up_the_tube']
    rng = np.random.default_rng(20261105)
    placements = []
    for split, count in [('dev', 3), ('test', 10)]:
        for i in range(count):
            placements.append({'id': f'{split}_{i:02}', 'split': split,
                               'group_offsets': sample_group_offsets(cfg, rng)})
    target = ROOT / 'platform_adapter/config/layouts.json'
    if target.exists():
        raise FileExistsError('Refusing to replace existing placements')
    write_json(target, {'seed': 20261105, 'task': 'pick_up_the_tube', 'placements': placements})
    write_json(ROOT / 'results/pipette_before.json', inventory())


if __name__ == '__main__':
    prepare()
