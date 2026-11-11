"""Post-experiment coverage audit and concise Chinese report; no control input."""
import argparse
from collections import Counter
import json
from pathlib import Path
from cap.equipment import ROOT, write_json
from cap.experiment import digest, verify_release


def report(tag, first, second):
    directory = ROOT / 'results' / tag
    versions = [first, second]
    layouts = [p['id'] for p in json.loads((ROOT / 'config/layouts.json').read_text())['placements'] if p['split'] == 'test']
    rows = json.loads((directory / 'paired_results.json').read_text())
    expected = {(v, p) for v in versions for p in layouts}
    actual = [(r['release'], r['layout']) for r in rows]
    assert set(actual) == expected and len(actual) == len(expected) == 20, 'Incomplete or duplicated pair coverage'
    models = []
    failures = []
    for version in versions:
        folder, manifest = verify_release(version)
        models.append(manifest['model'])
        for layout in layouts:
            row = next(r for r in rows if r['release'] == version and r['layout'] == layout)
            assert row['manifest_sha256'] == digest(folder / 'manifest.json')
            run = directory / version / layout
            evaluator = json.loads((run / 'private/evaluation.json').read_text())
            trace = [json.loads(line) for line in (run / 'trace.jsonl').read_text().splitlines()]
            obs = set()
            for event in trace:
                if event['op'] == 'observe' and 'result' in event:
                    observation = event['result']
                    mid = observation['measurement_id']
                    saved = run / 'observations' / mid / 'observation.json'
                    assert json.loads(saved.read_text()) == observation
                    assert set(observation['cameras']) == {'main', 'top', 'wrist'}
                    for camera in observation['cameras'].values():
                        assert Path(camera['rgb']).is_file() and Path(camera['depth_m']).is_file()
                    obs.add(mid)
                elif event['op'] not in ['observe', 'start_evaluation', 'finish']:
                    assert event['args']['measurement_id'] in obs, 'Action referenced a future/missing observation'
            actions = [r for r in trace if r['op'] not in ['observe', 'start_evaluation', 'finish']]
            assert all(r['args']['measurement_id'] in obs for r in actions)
            assert row['elapsed_sim_s'] <= 7.0 + 1e-6 and row['retries'] == 0
            if not row['success']:
                errors = [r for r in trace if 'error' in r]
                detail = errors[-1]['error'] if errors else row['reason']
                stage = errors[-1]['op'] if errors else 'final_evaluation'
                if row['policy_returncode'] and not errors:
                    messages = [line for line in (run / 'policy.log').read_text().splitlines()
                                if line.startswith(('ValueError:', 'RuntimeError:', 'TimeoutError:'))]
                    detail = messages[-1] if messages else detail
                    stage = 'perception_or_policy'
                failures.append({'release': version, 'layout': layout, 'reason': row['reason'],
                                 'stage': stage, 'detail': detail, 'elapsed_sim_s': row['elapsed_sim_s']})
            if row['success']:
                assert evaluator['success'] and not evaluator['action_error'] and row['policy_returncode'] == 0
                m = evaluator['metrics']
                assert m['above_hold_s'] >= .5 and m['max_tilt_deg'] <= 35
                assert m['height_delta'] > .02
    assert len(set(models)) == 1
    lines = ['# 首轮实验结果', '', '相同 10 个未参与调试位置，每版一次，抓取重试均为 0。', '',
             '| 版本 | 成功 | 失败 | 平均仿真秒数 | 平均程序墙钟秒数 |', '|---|---:|---:|---:|---:|']
    for version in versions:
        subset = [r for r in rows if r['release'] == version]
        successes = sum(r['success'] for r in subset)
        lines.append(f"| {version} | {successes}/10 | {10-successes}/10 | {sum(r['elapsed_sim_s'] for r in subset)/10:.2f} | {sum(r['policy_wall_seconds'] for r in subset)/10:.2f} |")
    lines.extend(['', '| 位置 | 初版 | 改进版 |', '|---|---|---|'])
    for layout in layouts:
        pair = [next(r for r in rows if r['release'] == v and r['layout'] == layout) for v in versions]
        cells = ['成功' if r['success'] else next(f['detail'] for f in failures
                  if f['release'] == r['release'] and f['layout'] == layout) for r in pair]
        lines.append(f'| {layout} | {cells[0]} | {cells[1]} |')
    lines.extend(['', '程序墙钟时间不包含仿真启动。完整墙钟时间、动作、原始观测和评估指标保存在每个 episode 目录。', '',
                  '判据保持为抬高超过 2 cm、保持至少 0.5 秒、倾斜不超过 35°、总仿真时间不超过 7 秒。', '',
                  '该结果仅反映本次场景和这 10 个位置，未进行显著性检验，不可外推到其他物体或场景。没有更新模型权重；精确模型部署 ID 未由平台暴露。', ''])
    successful = [r for r in rows if r['release'] == second and r['success']]
    if successful:
        example = successful[0]
        run = directory / second / example['layout']
        observations = sorted((run / 'observations').glob('*/observation.json'))
        first_image = observations[0].parent / 'main.png'
        last_image = observations[-1].parent / 'main.png'
        lines.extend([f"成功样例：{example['layout']}。下图分别是初始观测和抬升保持后的原始主相机图像。", '',
                      f'![初始观测]({first_image.relative_to(directory).as_posix()})', '',
                      f'![抬升保持后]({last_image.relative_to(directory).as_posix()})', ''])
    (directory / 'REPORT.md').write_text('\n'.join(lines))
    audit = {'paired_coverage': 20, 'positions_per_version': 10,
             'same_model_label': True, 'frozen_code_verified': True,
             'successful_runs_verified_against_original_evaluator': True,
             'all_actions_reference_saved_observations': True,
             'failure_reasons': {v: dict(Counter(r['reason'] for r in rows if r['release'] == v and not r['success'])) for v in versions}}
    write_json(directory / 'completion_audit.json', audit)
    write_json(directory / 'failure_analysis.json', failures)
    print('\n'.join(lines))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('tag')
    parser.add_argument('first')
    parser.add_argument('second')
    args = parser.parse_args()
    report(args.tag, args.first, args.second)
