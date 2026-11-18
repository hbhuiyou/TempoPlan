"""Post-batch audit only; this module is not an online policy/control module."""
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import subprocess


ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / 'results/thermal_open'
RUN = RESULTS / 'run_v1'
GOAL_CREATED_EPOCH = 1794883037  # Authoritative goal metadata, saved alongside audit.


def read(path):
    return json.loads(path.read_text())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def utc(value):
    return datetime.fromtimestamp(value, timezone.utc).isoformat()


def filesystem_time(path, field):
    value = subprocess.check_output(['stat', '-c', field, str(path)], text=True).strip()
    return datetime.fromisoformat(value).timestamp()


def audit():
    frozen = read(RUN / 'freeze.json')
    assert digest(RUN / 'experiment.json') == frozen['definition_sha256']
    for name, expected in frozen['sources'].items():
        assert digest(ROOT / name) == expected, name
        assert digest(RUN / 'source_snapshot' / name) == expected, name
    external = read(ROOT / 'tasks/autobio_assets.json')
    for name, expected in external.items():
        assert digest(Path('/root/AutoBio/autobio') / name) == expected, name

    rows = [read(p) for p in sorted((RUN / 'episodes').glob('*/*/attempt_*/episode.json'))]
    development = [r for r in rows if r['phase'] == 'development']
    tests = [r for r in rows if r['phase'] == 'test']
    first = next(r for r in development if r['run'] == frozen['first_success'])
    assert first['score']['success_within_development_budget']
    assert first['evaluator']['passed'] and first['score']['visual_passed']
    assert not first['score']['success_within_original_deadline']
    assert len(tests) == 5 and len({r['layout_id'] for r in tests}) == 5

    for row in [first, *tests]:
        assert row['source_hashes'] == frozen['sources']
        assert row['definition_sha256'] == frozen['definition_sha256']
        assert row['policy'] == frozen['policy']
    for row in rows:
        for name, expected in row.get('visual_evidence_sha256', {}).items():
            assert digest(RUN / row['run'] / name) == expected
    for row in tests:
        if row.get('score'):
            assert row['score']['elapsed_sim_s'] <= 22.5 + 1e-8

    native_scored = [r for r in tests if 'score' in r and 'evaluator' in r]
    interrupted = [r for r in tests if 'score' not in r]
    successes = sum(r['score']['success_within_original_deadline'] for r in native_scored)
    test_start, test_end = min(r['started_epoch'] for r in tests), max(r['finished_epoch'] for r in tests)
    batch_start = filesystem_time(RESULTS / 'channel_test_100', '%w')
    batch_end = filesystem_time(RESULTS / 'channel_test_104', '%z')
    qualifications = {}
    for path in sorted(RESULTS.glob('calibration_v*/qualification.json')):
        record, probes = read(path), read(path.parent / 'probes.json')
        assert digest(path.parent / 'probes.json') == record['probe_sha256']
        qualifications[path.parent.name] = {
            'motion_passed': record['motion_passed'], 'gripper_passed': record['gripper_passed'],
            'physics_s': sum(r.get('elapsed_sim_s', 0) for r in probes['reports']),
            'wall_s': '未测',
        }
    per_test = []
    for row in tests:
        events = [json.loads(line) for line in (RUN / row['run'] / 'events.jsonl').read_text().splitlines()]
        errors = [e.get('stop_reason') for e in events if e.get('event') == 'action' and not e['success']]
        per_test.append({
            'layout_id': row['layout_id'], 'status': row['status'],
            'success': bool(row.get('score', {}).get('success_within_original_deadline')),
            'elapsed_sim_s': row.get('score', {}).get('elapsed_sim_s', '未测'),
            'last_observed_sim_s': max(e.get('sim_time_s', 0) for e in events),
            'native_angles_rad': row.get('evaluator', {}).get('private_angles_rad', '未测'),
            'native_passed': row.get('evaluator', {}).get('passed', '未测'),
            'action_errors': errors, 'interruption': row.get('reason'),
        })
    result = {
        'audit_passed': True,
        'audit_scope': 'Historical record/hash consistency; not a task-success or protocol-compliance verdict.',
        'original_deadline_success_cases': sum(bool(r.get('score', {}).get('success_within_original_deadline')) for r in rows),
        'valid_first_success': '未取得',
        'first_success_rounds_and_time': '未取得；已执行11个开发回合，28.62秒回合为超时失败',
        'formal_first_success_prerequisite_met': False,
        'historical_first_success_field_note': 'Legacy Base development-budget label only; not original-deadline task success.',
        'frozen_file_count': len(frozen['sources']),
        'external_python_xml_plugin_hashes_verified': len(external),
        'development_rounds_including_interruptions_and_diagnostics': len(development),
        'development_completed_with_native_score': sum('score' in r for r in development),
        'first_success': first['run'], 'first_success_at': utc(first['finished_epoch']),
        'goal_created_at': utc(GOAL_CREATED_EPOCH),
        'goal_to_first_success_wall_s': first['finished_epoch'] - GOAL_CREATED_EPOCH,
        'runner_to_first_success_wall_s': read(RUN / 'summary.json')['first_success_wall_s'],
        'first_success_physics_s': first['score']['elapsed_sim_s'],
        'first_success_within_original_deadline': False,
        'test_successes': successes, 'test_attempts': len(tests),
        'tests_with_native_final_score': len(native_scored), 'interrupted_tests': len(interrupted),
        'unattempted_tests': 0, 'test_start': utc(test_start), 'test_end': utc(test_end),
        'test_episode_span_wall_s': test_end - test_start,
        'test_batch_start': utc(batch_start), 'test_batch_end': utc(batch_end),
        'test_end_to_end_wall_s': batch_end - batch_start,
        'batch_clock_provenance': 'First test channel directory birth time (before simulator initialization) '
                                  'through last channel archive ctime (after process exit).',
        'test_recorded_episode_wall_s': sum(r.get('wall_s', 0) for r in tests),
        'note_on_base_summary': 'Base counts post-start execution_error as a failed denominator entry. '
                                'That does not supply a native final evaluation for the interrupted episode.',
        'visual_review_source': 'self_reviewed',
        'layout_scope': 'Original AutoBio fixed instrument layout; independent held-out robot reset seeds100–104.',
        'qualifications': qualifications, 'per_test': per_test,
    }
    (RESULTS / 'audited_summary.json').write_text(json.dumps(result, indent=2, ensure_ascii=False))
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return result


if __name__ == '__main__':
    audit()
