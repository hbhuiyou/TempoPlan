"""Audit completed episodes before pruning raw observations; rebuild from records."""
import argparse
import ast
from collections import Counter
from datetime import datetime, timezone
import gzip
import hashlib
import json
import math
from pathlib import Path
import runpy

import numpy as np
from PIL import Image
from ablation.io import sha256, write_json
from cap.equipment import ROOT, inventory
from modular.perception import point_from_pixel, point_from_region
CONFIG=ROOT/'config/modular_five_task_layouts.json'
TASKS=['pick_up_the_tube','pick_up_the_pipette','close_the_centrifuge_lid',
       'place_the_centrifuge_tube_on_the_balance','take_out_the_petri_dish']

OUT = ROOT / 'results/modular_summary'
NAMES = dict(zip(TASKS, ['取试管', '移液器转移至培养皿', '关闭离心机', '离心管放至电子天平', '从培养箱取出培养皿']))
TIMEOUTS = dict(zip(TASKS, [7, 12, 10, 10, 10]))


def read(path):
    return json.loads(Path(path).read_text())


def release_manifest(name):
    path=ROOT/'releases'/name/'manifest.json'
    if path.exists():return read(path)
    if name=='modular_skills_v1':return read(OUT/'retired_modular_skills_v1_manifest.json')
    raise FileNotFoundError(path)


def jsonl(path):
    path = Path(path)
    if path.exists():
        return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
    if Path(str(path) + '.gz').exists():
        with gzip.open(str(path) + '.gz', 'rt') as stream:
            return [json.loads(line) for line in stream if line.strip()]
    return []


def wilson(k, n):
    z = 1.959963984540054
    denominator = 1 + z*z/n
    center = (k/n + z*z/(2*n))/denominator
    half = z*math.sqrt(k/n*(1-k/n)/n + z*z/(4*n*n))/denominator
    return [max(0., center-half), min(1., center+half)]


def check_success(result):
    if not result['success']:
        return
    m = result['metrics']; task = result['task']
    assert not result['action_error']
    if task == TASKS[0]:
        assert m['height_delta'] > .02 and m['above_hold_s'] >= .5
        assert m['max_tilt_deg'] <= 35
    elif task == TASKS[1]:
        assert m['distance_xy'] < m['success_xy_distance']
        assert m['min_z'] - m['petri_z'] >= m['minimum_z_above_petri']
    elif task == TASKS[2]:
        assert m['final_x_deg'] > m['success_x_threshold_deg'] and m['above_hold_s'] >= .25
    elif task == TASKS[3]:
        assert m['final_distance_xy'] < m['success_radius'] and m['tube_z_in_range']
        assert m['inside_hold_s'] >= m['required_hold_s']
    elif task == TASKS[4]:
        assert m['final_relative_x'] < m['relative_x_max'] and m['min_z'] > m['z_threshold']
        assert m['above_hold_s'] >= m['required_hold_s']


def audit_episode(folder, formal=False):
    result = read(folder/'result.json') if (folder/'result.json').exists() else None
    paused = (folder/'paused_by_user.json').exists()
    infra = (folder/'infrastructure_error.json').exists()
    assert result or paused or infra, f'Active or unclassified episode: {folder}'
    decisions = [read(p) for p in sorted((folder/'decisions').glob('*.json'))]
    skills = jsonl(folder/'skills.jsonl')
    audit_path = folder/'audit.json'
    if (folder/'raw_pruned.json').exists():
        saved = read(audit_path)
        assert saved['decisions_sha256'] == {p.name: sha256(p) for p in sorted((folder/'decisions').glob('*.json'))}
        assert saved['skills_sha256'] == (sha256(folder/'skills.jsonl') if (folder/'skills.jsonl').exists() else None)
        if result:
            assert saved['result_sha256'] == sha256(folder/'result.json')
        if formal:
            source = read(folder/'source_manifest.json')
            frozen = release_manifest(result['release'])
            assert source['files'] == frozen['files']
            assert source['layouts_sha256'] == frozen['layouts_sha256'] == sha256(CONFIG)
            assert read(folder/'private/layout.json') in read(CONFIG)['placements']
            official = read(folder/'private/evaluation.json')
            assert result['metrics'] == official['metrics']
            assert result['success'] == (official['success'] and not (folder/'controller_error.json').exists())
            assert saved['formal'] and saved['recipe_matches_frozen_program']
        return saved
    observations = {p.parent.name: read(p) for p in sorted((folder/'observations').glob('*/observation.json'))}
    raw_files = {}
    for p in sorted((folder/'observations').glob('*/*')):
        if p.suffix in {'.png', '.npy', '.gz'}:
            raw_files[str(p.relative_to(folder))] = {'bytes': p.stat().st_size, 'sha256': sha256(p)}
            if p.suffix == '.png':
                with Image.open(p) as im:
                    im.verify()
    for entry in read(folder/'depth_archive.json').values() if (folder/'depth_archive.json').exists() else []:
        with gzip.open(folder/entry['archive'], 'rb') as stream:
            assert hashlib.sha256(stream.read()).hexdigest() == entry['sha256_raw']
    seen = set(); image_checks = ground_checks = 0; review_exceptions = []
    for index, d in enumerate(decisions):
        mid = d['measurement_id']; assert mid not in seen; seen.add(mid)
        o = observations[mid]
        assert set(o) == {'measurement_id', 'robot', 'cameras'}
        assert d['inspected_views'] == list(o['cameras']) and d['visual_reason'].strip()
        assert math.isclose(d['sim_s_before'], o['robot']['elapsed_sim_s'], abs_tol=1e-9)
        if d.get('actual_intermediate_image_review') is False or d['origin'] != 'current Codex session, actual image review':
            review_exceptions.append(index)
        for name, evidence in d['image_evidence'].items():
            assert evidence['path'] == o['cameras'][name]['rgb']
            assert sha256(evidence['path']) == evidence['sha256']; image_checks += 1
        # Multiple landmarks may be grounded in one decision; preserve execution order.
        requested = [s for s in d['steps'] if s['skill'] == 'ground']
        completed = [s for s in d['executed_steps'] if s['skill'] == 'ground']
        # Development intentionally changed perception contracts; only frozen
        # formal episodes share the current grounding implementation.
        if not formal:
            continue
        for request, executed in zip(requested, completed):
            a = request['args']
            if 'box' in a:
                measured = point_from_region(o, a['view'], a['pixel'], a['box'], a.get('band_m', .008))
            else:
                measured = point_from_pixel(o, a['view'], a['pixel'], a.get('radius', 2),
                    a.get('quantile', .5), a.get('depth_pixel'), a.get('max_spread_m', .03))
            assert measured == executed['result']; ground_checks += 1
    if formal:
        assert result and not paused and not infra and not review_exceptions
        assert result['split'] == 'test' and result['release'] in {'modular_skills_v1', 'modular_skills_v2'}
        source = read(folder/'source_manifest.json')
        frozen = release_manifest(result['release'])
        assert source['files'] == frozen['files']
        assert source['layouts_sha256'] == frozen['layouts_sha256'] == sha256(CONFIG)
        assert source['physics_pauses_for_model'] is True
        assert read(folder/'private/layout.json') in read(CONFIG)['placements']
        official = read(folder/'private/evaluation.json')
        assert result['metrics'] == official['metrics']
        assert result['success'] == (official['success'] and not (folder/'controller_error.json').exists())
        assert result['elapsed_sim_s'] <= TIMEOUTS[result['task']] + 1e-6
        assert len(decisions[-1]['steps']) == 1 and decisions[-1]['steps'][0]['skill'] == 'finish'
        assert decisions[-1]['steps'][0].get('args', {}) == {}
        assert set(o['cameras']) == {'top', 'main'}
        compile_recipe = runpy.run_path(str(ROOT/'releases'/result['release']/'modular/programs.py'))['program_steps']
        stages = {TASKS[0]: ['pickup'], TASKS[1]: ['pickup', 'retreat', 'transfer'],
                  TASKS[2]: ['ground', 'approach', 'press', 'settle'],
                  TASKS[3]: ['pickup', 'place'], TASKS[4]: ['orient', 'grasp', 'withdraw', 'tilt', 'extract']}
        landmarks = {}
        for index, d in enumerate(decisions[:-1]):
            targets = {s['args']['label']: {k: v for k, v in s['args'].items() if k != 'label'}
                       for s in d['steps'] if s['skill'] == 'ground'}
            expected = compile_recipe(result['task'], stages[result['task']][index], targets,
                                      landmarks, observations[d['measurement_id']]['robot'])
            assert d['steps'] == expected, f'Recipe changed: {folder}, decision {index}'
            labels = [s['args']['label'] for s in d['steps'] if s['skill'] == 'ground']
            for label, executed in zip(labels, [s for s in d['executed_steps'] if s['skill'] == 'ground']):
                landmarks[label] = executed['result']
        check_success(result)
        if result['task'] == TASKS[3] and result['success']:
            final = observations[decisions[-1]['measurement_id']]['robot']
            assert min(final['finger_position_m']) > .035
            assert any(s['skill'] == 'open' and 'error' not in s for s in skills)
            center = np.array(result['metrics']['plate_center_xy'])
            assert np.linalg.norm(np.array(final['hand_position_world_m'][:2]) - center) > .08
    data = {'audited_utc': datetime.now(timezone.utc).isoformat(), 'formal': formal,
        'status': 'completed' if result else 'paused_by_user' if paused else 'infrastructure_interrupted',
        'image_hash_checks': image_checks, 'grounding_recomputations': ground_checks,
        'decision_count': len(decisions), 'review_exceptions': review_exceptions,
        'observation_count': len(observations), 'raw_files': raw_files,
        'grounding_recompute_scope': 'formal only; historical development used evolving contracts',
        'recipe_matches_frozen_program': True if formal else None,
        'nested_skill_calls': dict(Counter(s['skill'] for s in skills)),
        'skill_errors': [{'skill': s['skill'], 'error': s['error']} for s in skills if 'error' in s],
        'decisions_sha256': {p.name: sha256(p) for p in sorted((folder/'decisions').glob('*.json'))},
        'skills_sha256': sha256(folder/'skills.jsonl') if (folder/'skills.jsonl').exists() else None,
        'result_sha256': sha256(folder/'result.json') if result else None,
        'raw_available_at_audit': True, 'hashes_do_not_replace_future_visual_reinspection': True}
    write_json(audit_path, data)
    return data


def versions():
    if not (ROOT/'releases/modular_skills_v1').exists():
        from recovery.run import verify_base
        verify_base()
        cached=read(OUT/'analysis.json')['versions']
        assert sha256(OUT/'retired_modular_skills_v1_manifest.json')==cached['release_manifest_sha256']['modular_skills_v1']
        cached.update(v1_source_removed_by_user=True,current_active_base='modular_skills_v2',historical_version_comparison_only=True)
        return cached
    manifests = {v: release_manifest(v) for v in ['modular_skills_v1', 'modular_skills_v2']}
    for v, manifest in manifests.items():
        assert all(sha256(ROOT/'releases'/v/p) == digest for p, digest in manifest['files'].items())
    assert {p: sha256(ROOT/p) for p in manifests['modular_skills_v2']['files']} == manifests['modular_skills_v2']['files']
    methods = []
    for v in manifests:
        tree = ast.parse((ROOT/'releases'/v/'modular/skills.py').read_text())
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'MotionSkills')
        methods.append({n.name: ast.dump(n, include_attributes=False) for n in cls.body if isinstance(n, ast.FunctionDef)})
    a, b = methods
    return {'release_manifest_sha256': {v: sha256(ROOT/'releases'/v/'manifest.json') for v in manifests},
        'same_skill_method_ast': [k for k in a if k in b and a[k] == b[k]],
        'changed_skill_method_ast': [k for k in a if k in b and a[k] != b[k]],
        'added_skill_methods': [k for k in b if k not in a],
        'changed_files': [k for k in sorted(set(manifests['modular_skills_v1']['files']) | set(manifests['modular_skills_v2']['files']))
                          if manifests['modular_skills_v1']['files'].get(k) != manifests['modular_skills_v2']['files'].get(k)]}


def layout_audit():
    layouts = read(CONFIG); rows = layouts['placements']; separation = {}
    for task in TASKS:
        r = [x for x in rows if x['task'] == task]
        assert Counter(x['split'] for x in r) == {'dev': 1, 'test': 3}
        p = [np.array(next(iter(x['group_offsets'].values()))) for x in r]
        separation[task] = min(float(np.linalg.norm(a-b)) for i, a in enumerate(p) for b in p[i+1:])
        assert separation[task] >= layouts['within_task_minimum_separation_m']
    assert rows[:12] == read(ROOT/'config/modular_transfer_layouts.json')['placements']
    # Reproduce sampling in memory without rewriting layouts or platform files.
    from cap.equipment import add_pipette
    add_pipette()
    from Data.DomainRandomization.sampling import sample_group_offsets
    from Data.DomainRandomization.task_configs import TASK_DOMAIN_RANDOMIZATION_CONFIGS
    rng = np.random.default_rng(2026110603); reproduced = []
    for task in TASKS:
        if task == TASKS[2]: rng = np.random.default_rng(2026110604)
        if task == TASKS[3]: rng = np.random.default_rng(2026110605)
        previous = []
        for split, count in [('dev', 1), ('test', 3)]:
            for i in range(count):
                while True:
                    offsets = sample_group_offsets(TASK_DOMAIN_RANDOMIZATION_CONFIGS[task], rng)
                    point = np.array(next(iter(offsets.values())))
                    if not previous or min(np.linalg.norm(point-p) for p in previous) >= .025: break
                previous.append(point)
                reproduced.append(dict(task=task, id=f'{split}_{i:02}', split=split, group_offsets=offsets))
    assert json.loads(json.dumps(reproduced)) == rows
    return {'seed_reproduction': True, 'original_twelve_preserved': True, 'minimum_separation_m': separation}


def prune(folder):
    if (folder/'raw_pruned.json').exists(): return read(folder/'raw_pruned.json')
    assert (folder/'audit.json').exists()
    deleted = []
    candidates = list((folder/'observations').glob('*/*'))
    candidates += list((folder/'requests').glob('*')) + list((folder/'replies').glob('*'))
    for p in candidates:
        if p.is_file() and (p.parent.parent.name != 'observations' or p.suffix in {'.png', '.npy', '.gz'}):
            deleted.append({'path': str(p.relative_to(folder)), 'bytes': p.stat().st_size})
            p.unlink()
    trace = folder/'trace.jsonl'
    if trace.exists():
        original = trace.read_bytes(); archived = gzip.compress(original, compresslevel=6)
        assert gzip.decompress(archived) == original
        Path(str(trace)+'.gz').write_bytes(archived); trace.unlink()
    data = {'utc': datetime.now(timezone.utc).isoformat(), 'files_removed': len(deleted),
        'physical_bytes_removed': sum(p['bytes'] for p in deleted),
        'raw_images_and_depth_deleted': True, 'audit_before_prune': sha256(folder/'audit.json'),
        'kept': 'result, original evaluator metrics, decisions, skills, source manifest, observation metadata, compressed trace',
        'cannot_reinspect_deleted_images_or_recompute_depth': True}
    write_json(folder/'raw_pruned.json', data)
    return data


def main(do_prune=False):
    OUT.mkdir(exist_ok=True)
    before = read(ROOT/'results/modular_pipette_before.json'); after = inventory()
    assert before == after, 'Pipette source/asset inventory changed'
    version = versions(); layouts = layout_audit()
    folders = sorted(p for pattern in ['modular_dev_*/*/*', 'modular_test_v*/*/*']
                     for p in (ROOT/'results').glob(pattern) if (p/'source_manifest.json').exists())
    assert len(set(folders)) == len(folders)
    episodes = []; formal = []
    for folder in folders:
        is_test = folder.parts[-3].startswith('modular_test_')
        audit = audit_episode(folder, is_test)
        r = read(folder/'result.json') if (folder/'result.json').exists() else None
        source = read(folder/'source_manifest.json')
        item = {'run': str(folder.relative_to(ROOT)), 'task': source['task'], 'layout': source['layout'],
                'split': source['split'], 'status': audit['status'], 'result': r,
                'sensor_only': bool(r is not None and r['actions'] == 0),
                'review_exceptions': audit['review_exceptions'], 'nested_skill_calls': audit['nested_skill_calls']}
        episodes.append(item)
        if is_test: formal.append(item)
    assert len(formal) == 15 and Counter(e['task'] for e in formal) == {task: 3 for task in TASKS}
    totals = {}
    for task in TASKS:
        rows = [e for e in formal if e['task'] == task]; k = sum(e['result']['success'] for e in rows)
        totals[task] = {'successes': k, 'completed': len(rows), 'wilson_95': wilson(k, len(rows)),
            'release': rows[0]['result']['release'],
            'skills_invoked': dict(sum((Counter(e['nested_skill_calls']) for e in rows), Counter())),
            'mean_sim_s_all_outcomes': sum(e['result']['elapsed_sim_s'] for e in rows)/len(rows)}
    write_json(OUT/'episodes.json', episodes)
    write_json(OUT/'analysis.json', {'formal_by_task': totals, 'versions': version, 'layouts': layouts,
        'pipette_inventory_unchanged': True, 'inventory_files': len(after),
        'formal_ground_recomputations': sum(read(ROOT/e['run']/'audit.json')['grounding_recomputations'] for e in formal),
        'formal_image_hash_checks': sum(read(ROOT/e['run']/'audit.json')['image_hash_checks'] for e in formal),
        'formal_actual_review_exceptions': 0,
        'formal_recipes_match_own_frozen_program': True,
        'freeze_scope': 'Files listed in each CORE manifest and layouts; no model weights or full transitive runtime environment lock. ablation/run.py is an unfrozen harness dependency.',
        'cameras': 'top + main RGB-D; no wrist enabled in these 15 episodes',
        'limitations': ['two frozen releases, not one identical implementation across five tasks',
            'task-adapted recipes, not zero-shot planning', 'Franka simulation only',
            'three new positions per task; development is excluded from formal success rates',
            'current model session shares context across trials; freeze covers code, not model reasoning',
            'physics pauses for image review; simulation seconds are not end-to-end latency']})
    import csv
    with (OUT/'episodes.csv').open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=['task', 'layout', 'release', 'success', 'reason', 'sim_s', 'actions', 'action_error', 'run'])
        writer.writeheader()
        for e in formal:
            r = e['result']; writer.writerow({k: r[k] for k in ['task','layout','release','success','reason','actions','action_error']} |
                {'sim_s': r['elapsed_sim_s'], 'run': e['run']})
    lines = ['# 共享操作模块：五任务新位置验证', '',
        '历史实验记录。当前关盖任务已移出活动范围，v1 源码已按用户要求删除；其哈希清单与既有评估结论保留。本命令对历史保留记录进行核对，不重新运行已删除的 v1。当前四任务恢复实验见 ../recovery_round1/REPORT.md。', '',
        '每任务三个预采样新位置，零覆盖、零重跑替换；原始评估器与时限保持不变。开发回合不并入下表。', '',
        '| 任务 | 成功 | Wilson 95% 区间 | 冻结版本 |', '|---|---:|---|---|']
    for task in TASKS:
        t = totals[task]; lo, hi = t['wilson_95']
        lines.append(f"| {NAMES[task]} | {t['successes']}/{t['completed']} | {lo:.1%}–{hi:.1%} | {t['release']} |")
    lines += ['', '这组结果支持共享低层模块被不同任务调用；不支持稳定的新位置泛化。五项任务各有成功开发回合，但移液器、天平与培养皿对姿态、可达性和接触保持仍敏感。', '',
        '关闭任务保留 v1，其他四任务使用 v2。v2 增加连续轨迹与关节速度前馈，扩展侧向接近和放置退离参数。移动、旋转、夹爪、限幅力交互等方法的 AST 相同比较见 analysis.json；不能宣称五项使用完全相同的整套冻结源码。', '',
        '逐次结果见 episodes.csv；所有开发、探测、暂停和基础设施中断记录见 episodes.json；来源核验和方法复用计数见 analysis.json 与各回合 audit.json。具体失败、原评估判据和适用边界见 CONCLUSIONS.md。', '',
        '核验先于清理。删除后保留图像哈希、原始指标、语义判断、锚点来源和操作记录，但哈希不能恢复图片；不得声称清理后仍能从原始图像独立复查。']
    (OUT/'REPORT.md').write_text('\n'.join(lines)+'\n')
    if do_prune:
        removed = [prune(folder) for folder in folders]
        debug = []
        for name in ['modular_surface_crop.png', 'modular_petri_crop.png']:
            p = ROOT/'results'/name
            if p.exists(): debug.append({'path': name, 'bytes': p.stat().st_size}); p.unlink()
        previous = read(OUT/'space_cleanup.json') if (OUT/'space_cleanup.json').exists() else {}
        write_json(OUT/'space_cleanup.json', {'episodes': len(removed),
            'files_removed': sum(r['files_removed'] for r in removed),
            'physical_bytes_removed': sum(r['physical_bytes_removed'] for r in removed),
            'debug_images_removed': previous.get('debug_images_removed', []) + debug,
            'raw_pruning_complete': True, 'retained_releases': [p.name for p in sorted((ROOT/'releases').iterdir()) if p.is_dir()]})
    print(json.dumps({'formal_by_task': {NAMES[k]: f"{v['successes']}/{v['completed']}" for k, v in totals.items()},
                      'episodes_retained': len(episodes), 'pruned': do_prune, 'pipette_unchanged': before == after}, ensure_ascii=False))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(); parser.add_argument('--prune', action='store_true')
    main(parser.parse_args().prune)
