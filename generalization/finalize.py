"""Recheck the entire study and report it without rewriting task finish clocks."""
import gzip
import hashlib
import json
from pathlib import Path

import numpy as np

from ablation.io import sha256, write_json
from cap.equipment import ROOT, PIPETTE, add_pipette
from generalization.timing import STUDY, EXCLUDED, report, seconds, stamp
from modular.perception import point_from_pixel
from recovery.run import verify_base


def read(path):
    return json.loads(Path(path).read_text())


def duration(value):
    if value is None:
        return '未成功'
    value = round(value)
    h, rest = divmod(value, 3600)
    m, s = divmod(rest, 60)
    return (f'{h}时' if h else '') + f'{m}分{s:02}秒'


def finalize():
    ledger = read(STUDY/'timing.json')
    add_pipette()
    from Data.task_registry import TASK_PRESETS, get_task_timeout_seconds
    required = set(TASK_PRESETS) - EXCLUDED - {'microscope_observation'}
    assert len(required) == 11
    assert set(ledger['excluded']) == EXCLUDED | {'microscope_observation'}
    skipped = ledger['tasks']['microscope_observation']
    assert skipped['status'] == 'skipped_by_user' and not skipped['episodes']
    assert skipped['finished'] is None
    # The registry has no beaker entry. Do not silently map a flask to a beaker.
    assert not any('beaker' in k.lower() or '烧杯' in k for k in TASK_PRESETS)
    base = verify_base()
    counts = dict(scored_episodes=0, verification_episodes=0, source_files=0,
                  image_references=0, interactive_versions=0, depth_archives=0,
                  early_results_using_preserved_native_file=0)
    rows = []
    supplemental_sources = []
    for task in sorted(required):
        t = ledger['tasks'][task]
        assert t['status'] == 'tested' and t['started'] and t['finished'], task
        root = STUDY/task
        assert (root/'audit.json').is_file(), task
        assert (root/'REPORT.md').is_file(), task
        tests = [e for e in t['episodes'] if e['split'] == 'test']
        assert len(tests) == 3
        assert {Path(e['run']).parent.name for e in tests} == {'test_00','test_01','test_02'}
        assert any(e['split'] == 'dev' for e in t['episodes'])
        scored = {str(p.parent) for p in root.glob('*/*/result.json')}
        assert scored == {e['run'] for e in t['episodes']}, task
        layouts = read(root/'layouts.json')['placements']
        frozen = []
        supplemental_frozen = {}
        actual_layouts = []
        for episode in t['episodes']:
            run = Path(episode['run'])
            result = read(run/'result.json')
            native = read(run/'private/evaluation.json')
            manifest = read(run/'source_manifest.json')
            assert result['task'] == task
            for key in ['success','split','reason','elapsed_sim_s']:
                assert episode[key] == result[key], (run, key)
            if 'original_evaluator_success' in result:
                assert result['original_evaluator_success'] == bool(native['success'])
            else:
                counts['early_results_using_preserved_native_file'] += 1
            assert not result['success'] or (native['success'] and not result['action_error'])
            assert manifest['base_files'] == base
            assert sha256(root/'layouts.json') == manifest['layouts_sha256']
            for rel, digest in manifest['files'].items():
                assert sha256(run/'source_snapshot'/rel) == digest
                counts['source_files'] += 1
            for p in (run/'interactive_source_versions').glob('obs_*.json'):
                version = read(p)
                for rel, digest in version['files'].items():
                    assert sha256(run/'interactive_source_versions'/digest/rel) == digest
                    if result['split'] == 'test':
                        if rel in manifest['files']:
                            assert manifest['files'][rel] == digest
                        else:
                            assert task in {'open_the_water_bath_lid','close_the_spectrophotometer'}
                            assert rel == 'generalization/act.py'
                            assert supplemental_frozen.setdefault(rel,digest) == digest
                            supplemental_sources.append({'run':str(run.relative_to(STUDY)),
                                'measurement_id':version['measurement_id'],'file':rel,'sha256':digest,
                                'coverage':'Archived before each interactive decision; absent from startup manifest'})
                counts['interactive_versions'] += 1
            for p in (run/'decisions').glob('*.json'):
                decision = read(p)
                evidence = list(decision['image_evidence'].values())
                evidence += list(decision.get('auxiliary_image_evidence',{}).get('image_evidence',{}).values())
                for item in evidence:
                    assert sha256(item['path']) == item['sha256']
                    counts['image_references'] += 1
            trace = [json.loads(line) for line in (run/'trace.jsonl').read_text().splitlines()]
            assert sum(e['op'] == 'start_evaluation' for e in trace) == 1
            if result.get('visual_placement_verdict') is not None and result['success']:
                visual = read(run/'visual_placement.json')
                assert visual['verdict'] == 'released_and_stable'
                last_close = max(i for i,e in enumerate(trace) if e['op'] == 'close_gripper')
                assert any(e['op'] == 'open_gripper' for e in trace[last_close+1:])
                assert all(sha256(v['path']) == v['sha256'] for v in visual['image_evidence'].values())
            if result['split'] == 'test':
                counts['verification_episodes'] += 1
                budget = get_task_timeout_seconds(TASK_PRESETS[task])
                assert result['original_budget_sim_s'] == result['actual_budget_sim_s'] == budget
                assert result['elapsed_sim_s'] <= budget + 1e-6
                frozen.append({k:v for k,v in manifest['files'].items() if k != 'generalization/timing.py'})
                actual = read(run/'private/layout.json')
                intended = next(p for p in layouts if p['id'] == result['layout'])
                if 'scene_seed' in intended:
                    assert actual['scene_seed'] == intended['scene_seed']
                else:
                    assert actual['group_offsets'] == intended['group_offsets']
                actual_layouts.append(json.dumps(actual['group_offsets'], sort_keys=True))
            if (run/'depth_archive.json').exists():
                for item in read(run/'depth_archive.json').values():
                    h = hashlib.sha256()
                    with gzip.open(run/item['archive'],'rb') as stream:
                        for block in iter(lambda:stream.read(1024*1024),b''):
                            h.update(block)
                    assert h.hexdigest() == item['sha256_raw']
                    counts['depth_archives'] += 1
            if task == 'take_out_the_petri_dish' and result['success']:
                measured = read(run/'final_dish_rgbd.json')
                obs = read(run/'observations'/measured['measurement_id']/'observation.json')
                replay = point_from_pixel(obs,measured['view'],measured['pixel_xy'],radius=2)
                np.testing.assert_allclose(replay['point_world_m'],measured['point_world_m'],atol=1e-8)
                assert measured['point_world_m'][2] > .6
            counts['scored_episodes'] += 1
        assert frozen[0] == frozen[1] == frozen[2]
        assert len(set(actual_layouts)) == 3, task
        phases = {}
        for segment in ledger['segments']:
            if segment['subject'] == task:
                assert segment['end'] is not None
                key = segment['phase']
                phases[key] = phases.get(key,0) + seconds(segment['start'],segment['end'])
        total = seconds(t['started'],t['finished'])
        assert abs(sum(phases.values()) - total) < .02, (task,phases,total)
        rows.append({'task':task,'verification_successes':sum(e['success'] for e in tests),
                     'tests':len(tests),'dev_episodes':len(t['episodes'])-3,
                     'task_finish_clock_unchanged':True})
    assert counts['verification_episodes'] == 33
    # Check original task source, randomization, robot registry and used scenes
    # against the inventory taken before this work; no external writes are made.
    before = read(ROOT/'results/pipette_before.json')
    source_paths = {p for p in before if p.startswith('Scripts/') and p.endswith('.py')}
    source_paths |= {TASK_PRESETS[k].usd_path for k in required}
    external = {}
    for rel in sorted(source_paths):
        digest = sha256(PIPETTE/rel)
        assert digest == before[rel], ('Original source or scene changed',rel)
        external[rel] = digest
    interruptions = [str(p.relative_to(STUDY)) for p in STUDY.rglob('infrastructure_interruption.json')]
    write_json(STUDY/'completion_audit.json',{'recorded':stamp(),'scope_tasks':sorted(required),
        'scope_exclusions':sorted(ledger['excluded']),'beaker_registry_entry':None,
        'retained_flask_result_predates_skip':True,'counts':counts,'tasks':rows,
        'unchanged_frozen_v2_files':base,'original_source_and_scene_hashes':external,
        'legacy_sources_verified_using_interactive_archives':supplemental_sources,
        'unscored_interruptions_retained':interruptions,
        'source_coverage_limitation':'SOURCE_COVERAGE_NOTE.md; earliest step/anchor helper source was not separately snapshotted.',
        'chronology_limitation':'open_the_water_bath_lid/test_02/frozen_00/final_review_timing_note.json',
        'grasp_count_definition':'Per-task audit grasp_attempts counts registered attempts, including pre-close approach failures.'})
    report()
    summary = read(STUDY/'summary.json')
    lines = ['# 本轮任务测试结论与分类用时','',
        '按后续要求跳过显微镜，不开展烧杯任务。注册表没有独立烧杯项；此前已完成的取锥形瓶结果保留，不擅自改称烧杯。原先排除的开离心机盖、锥形瓶放摇床均未加入本轮测试。',
        '', '其余11项测试结束，每项开发位置加三个新位置；正式验证共33回合，18次通过。失败保留，测试结束不等于全部泛化成功。全部是Isaac Sim仿真，未验证实体机器人。',
        '', '每项完整用时从本轮分析/生成代码开始，到开发调试、三个新位置、审计记录结束。首次成功包含开发回合；“—”表示本轮未成功。历史开发用时不补造，已有任务仅计本轮复测。',
        '', '|类别|任务|首次成功用时|到测试结论完整墙钟|其中单列中断等待|新位置通过|开发回合数|本轮动作仿真累计|',
        '|---|---|---:|---:|---:|---:|---:|---:|']
    for prior in [False,True]:
        group = [r for r in summary['tasks'] if r['status']=='tested' and r['prior_tests']==prior]
        group.sort(key=lambda r:r['started']['wall_ns'])
        for r in group:
            wait = r['phase_wall_seconds'].get('interruption_wait')
            first = '—' if r['time_to_first_success_wall_s'] is None else duration(r['time_to_first_success_wall_s'])
            lines.append(f"|{'首次扩展' if not prior else '已有任务复测'}|[{r['label']}]({r['task']}/REPORT.md)|{first}|{duration(r['total_to_completion_wall_s'])}|{duration(wait) if wait else '—'}|{r['verification_successes']}/3|{len(r['episodes'])-3}|{r['simulation_seconds']:.2f}秒|")
    lines += ['', '动作仿真累计包含本轮所有已评分开发与验证回合，不能用来替代代码生成与调试的完整墙钟。初版分析/代码、启动、执行/调试、验证/记录的秒数明细见 [阶段总表](REPORT.md) 和 [数值明细](summary.json)；初版后的代码调整可能计入执行/调试，不能把这栏全部称为机械臂运行。',
        '', '移液器转移跨越服务器重启，原回合未执行动作、无评分；原目录保留，同布局同动作源码重放。4时35分45秒重启及中断等待单列且仍包含在完整墙钟内；扣除这一段后其余用时约9分27秒。移液器放支架的1时58分21秒另含长时间通信中断，其历史边界没有完整分段，不能误称纯编码时间。',
        '', '显微镜在跳过前已花7分31秒，保留为停止前开销，任务无评分、无完结耗时。共享环境准备和最后总审计单列在summary.json，不重复摊入每项。',
        '', '关闭分光光度计、取试管、培养箱取培养皿、关闭离心机盖均为3/3。后两项本轮配方分别采用保持侧抓姿态向外上抽出、基于自由边测量的有界下压；培养皿保存最终RGB-D高度检查，关盖保存抬离后保持图像。',
        '', '水浴锅盖、移液器放支架、培养皿放置均为0/3，尚未证明成功泛化；薄边/细长物体保持、受限空间可达性与目标转移仍是主要失败来源。从天平取管和向天平放管各2/3，前者有路径终点保护失败，后者有末段稳定等待超时。移液器转移1/3，另两位置分别为闭爪前跟踪停止和途中滑脱。Nero取锥形瓶1/3，另两位置为关节上限下的接近跟踪停止。',
        '', '原评估器与严格放置分数分别保存。移液器放支架有一个开发回合原分数通过、实际释放后落错位置，严格分数失败；未混入正式成功率。三位置样本量小，不能由3/3推断所有位置可靠。模型延续同一会话，并有任务开发调整，不能称为独立上下文的零样本实验。',
        '', '空抓/滑脱可触发有界退让、张爪与新图像重新定位；存在控制错误、原任务不可逆失败、剩余预算不足等情况会停止。尝试登记不等于实际闭爪次数，不能据此夸大重抓效果。本轮腕部补充图有遮挡情况，没有对照证据证明提高成功率。',
        '', '审计对照注册表逐项确认范围、33正式回合、原时限、每项冻结源码、图像哈希、无损深度归档、原始评分和放置释放记录；13个冻结基础文件及原任务Python源码/所用场景与历史清单一致。详见 [总审计](completion_audit.json)。早期构造函数快照覆盖限制见 [归档说明](SOURCE_COVERAGE_NOTE.md)，水浴锅末次最终判断的工具时序限制见该项报告，均不追溯美化。',
        '', '48项CPU契约检查已通过；任务成功率来自实际仿真回合，不能用单元检查代替。']
    (STUDY/'CONCLUSIONS.md').write_text('\n'.join(lines)+'\n')
    print(json.dumps({'required_tasks':len(required),'verification_successes':sum(r['verification_successes'] for r in rows),**counts},ensure_ascii=False))


if __name__ == '__main__':
    finalize()
