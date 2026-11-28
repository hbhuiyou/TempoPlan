"""Create a separate study for the model segment after the reported switch.

Import every post-switch completed episode, with its original result and image
evidence, only after verifying the original layout, policy and final score.
No original experiment or task-controller source is modified.
"""
from copy import deepcopy
from datetime import datetime, timezone
import json
from pathlib import Path
import shutil
import sys

PROJECT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT))
from ablation.io import sha256, write_json
from agent_benchmark import study

OLD = PROJECT / 'results/agent_benchmark/current_model_seed0_100_20261115'
NEW = PROJECT / 'results/agent_benchmark/model_segment_20261115'
RUNNER = PROJECT / 'experiments/model_segment_20261115/runner.py'


def main():
    if NEW.exists():
        raise FileExistsError(f'Inspect existing study before retry: {NEW}')
    study.STUDY = OLD
    old_freeze = study.verify_freeze()
    old_protocol = json.loads((OLD / 'protocol.json').read_text())
    old_ledger = json.loads((OLD / 'ledger.json').read_text())
    entries = [(task, e) for task, data in old_ledger['tasks'].items()
               for e in data['episodes'] if e.get('counted')]
    if any(e['status'] != 'completed' for _, e in entries):
        raise ValueError('Reconcile counted episodes before segmenting')
    entries.sort(key=lambda item: item[1]['evaluation_started_at'])
    if len(entries) != 32:
        raise ValueError('Expected 28 before switch and four after it; inspect boundary')
    expected = [('pick_up_the_tube', 'test_004'),
                ('pick_up_the_pipette', 'test_003'),
                ('close_the_centrifuge_lid', 'test_003'),
                ('take_out_the_petri_dish', 'test_003')]
    post = entries[28:]
    if [(task, e['layout']) for task, e in post] != expected:
        raise ValueError('Chronological post-switch boundary does not match evidence')

    specs = {s['task']: s for s in old_protocol['task_catalog']}
    checked = []
    for task, episode in post:
        run = PROJECT / episode['run']
        if not run.is_symlink() or not (run / 'depth_archive.json').exists():
            raise ValueError(f'Archive original episode before importing: {run}')
        result = json.loads((run / 'result.json').read_text())
        native = json.loads((run / 'private/evaluation.json').read_text())
        review = json.loads((run / 'final_review.json').read_text())
        manifest = json.loads((run / 'source_manifest.json').read_text())
        if (manifest['task'], manifest['layout'], manifest['seed'], manifest['split']) != (task, episode['layout'], 0, 'test'):
            raise ValueError(f'Manifest task/layout/seed mismatch: {run}')
        if manifest['files'] != old_freeze['files'] or manifest['layouts_sha256'] != old_freeze['layouts_sha256']:
            raise ValueError(f'Frozen policy or layout manifest mismatch: {run}')
        if not review.get('image_evidence'):
            raise ValueError(f'Missing final image evidence: {run}')
        for evidence in review['image_evidence'].values():
            if sha256(Path(evidence['path'])) != evidence['sha256']:
                raise ValueError(f'Final image checksum mismatch: {run}')
        score = study.evaluate_result(native, review, task, specs[task]['deadline_sim_s'])
        if (run / 'controller_error.json').exists():
            score['success'] = False
        if bool(score['success']) != bool(result['success']) or bool(result['success']) != bool(episode['success']):
            raise ValueError(f'Native/visual/ledger score mismatch: {run}')
        checked.append({'task': task, 'layout': episode['layout'], 'source_run': episode['run'],
                        'result_sha256': sha256(run / 'result.json'),
                        'native_evaluation_sha256': sha256(run / 'private/evaluation.json'),
                        'final_review_sha256': sha256(run / 'final_review.json'),
                        'source_manifest_sha256': sha256(run / 'source_manifest.json')})

    study.STUDY = NEW
    study.prepare()
    new_freeze = json.loads((NEW / 'freeze.json').read_text())
    if new_freeze['files'] != old_freeze['files'] or new_freeze['layouts_sha256'] != old_freeze['layouts_sha256']:
        raise ValueError('New study does not reproduce original frozen files and seed-0 layouts')

    protocol = json.loads((NEW / 'protocol.json').read_text())
    protocol['agent'] = 'current interactive session after system-reported model switch'
    protocol['exact_model_deployment_id'] = None
    protocol['model_segment'] = {
        'boundary': 'After the first 28 completed episodes; before the next episode started.',
        'basis': 'System reported the model switch after a rejected launch; that launch did not execute.',
        'source_study': str(OLD), 'source_ledger_sha256_at_import': sha256(OLD / 'ledger.json'),
        'earlier_segment_completed': 28, 'post_switch_imported': len(post),
        'selection': 'All chronologically subsequent completed episodes, including failures; no outcome filtering.',
        'exact_model_names_unavailable': True,
        'context_limitation': 'The current model inherited conversation history and previous experiment results.',
        'interpretation': 'Post-hoc segmentation of a previously declared test; imported episodes retain original evidence and old source-manifest identity.'}
    write_json(NEW / 'protocol.json', protocol)
    new_freeze['protocol_sha256'] = sha256(NEW / 'protocol.json')
    new_freeze['segment_preparation'] = 'Protocol records reported model switch before this separate ledger is populated.'
    rel = RUNNER.relative_to(PROJECT)
    new_freeze['files'][str(rel)] = sha256(RUNNER)
    snapshot = NEW / 'source_snapshot' / rel
    snapshot.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(RUNNER, snapshot)
    write_json(NEW / 'freeze.json', new_freeze)

    ledger = json.loads((NEW / 'ledger.json').read_text())
    for (task, episode), proof in zip(post, checked):
        copied = deepcopy(episode)
        copied['agent_segment'] = 'post_system_reported_model_switch'
        copied['import_provenance'] = proof
        ledger['tasks'][task]['episodes'].append(copied)
    ledger['imported_from'] = str(OLD)
    write_json(NEW / 'ledger.json', ledger)
    write_json(NEW / 'import_manifest.json', {'created_at': datetime.now(timezone.utc).isoformat(),
        'source_study': str(OLD), 'source_freeze_sha256': sha256(OLD / 'freeze.json'),
        'source_layouts_sha256': old_freeze['layouts_sha256'], 'episodes': checked,
        'evidence_storage': 'Original losslessly archived run paths, referenced without copying or modification.'})
    study.verify_freeze()
    summary = study.status()
    if (summary['completed'] != len(post) or
            sum(t['successes'] for t in summary['tasks']) != sum(bool(episode['success']) for _, episode in post)):
        raise AssertionError('Imported counts differ from checked source records')

    notice = ('# 模型切换说明\n\n系统在第28回合完成后提示模型切换。此目录原有汇总混合了切换前后的回合，'
              '不应用于单一模型的成功率。切换后所有回合及其成败已经逐项核验并引用到独立目录：\n\n'
              f'`{NEW}`\n\n两段的精确模型部署 ID 不可用；当前模型继承了之前的对话和实验历史。\n')
    (OLD / 'MODEL_SEGMENT_NOTICE.md').write_text(notice)
    print(json.dumps({'study': str(NEW), 'imported': summary['completed'],
                      'successes': sum(t['successes'] for t in summary['tasks']),
                      'source_layouts_sha256': old_freeze['layouts_sha256']}, ensure_ascii=False))


if __name__ == '__main__':
    main()
