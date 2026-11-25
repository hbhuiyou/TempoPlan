"""Create an empty, independent study for the model active after the latest switch."""
import json
from pathlib import Path
import shutil
import sys

PROJECT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT))
from ablation.io import sha256, write_json
from agent_benchmark import study

STUDY_DIR = PROJECT / 'results/agent_benchmark/model_segment_after_switch_20261115'
RUNNER = PROJECT / 'experiments/model_segment_after_switch_20261115/runner.py'


def main():
    if STUDY_DIR.exists():
        raise FileExistsError(f'Inspect existing study before retry: {STUDY_DIR}')
    study.STUDY = STUDY_DIR
    study.prepare()
    protocol = json.loads((STUDY_DIR / 'protocol.json').read_text())
    protocol['agent'] = 'current interactive model session after latest system-reported switch'
    protocol['exact_model_deployment_id'] = None
    protocol['model_switch'] = {
        'boundary': 'After completion and archival of the prior model segment episode; before any episode in this study.',
        'evidence': 'System reported a model switch. User then requested continuation with the current model.',
        'user_requested_model': 'GPT-6.1 Terra, medium reasoning; the exact active deployment label is not exposed to this session.',
        'previous_study': str(PROJECT / 'results/agent_benchmark/model_segment_20261115'),
        'selection': 'Fresh segment; no previous model episodes imported.',
        'context_limitation': 'Current model inherits conversation and prior experiment context.'}
    write_json(STUDY_DIR / 'protocol.json', protocol)
    frozen = json.loads((STUDY_DIR / 'freeze.json').read_text())
    rel = RUNNER.relative_to(PROJECT)
    frozen['protocol_sha256'] = sha256(STUDY_DIR / 'protocol.json')
    frozen['files'][str(rel)] = sha256(RUNNER)
    snapshot = STUDY_DIR / 'source_snapshot' / rel
    snapshot.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(RUNNER, snapshot)
    write_json(STUDY_DIR / 'freeze.json', frozen)
    study.verify_freeze()
    print(json.dumps(study.status(), ensure_ascii=False))


if __name__ == '__main__':
    main()
