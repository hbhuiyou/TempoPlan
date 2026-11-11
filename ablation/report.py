"""Post-hoc evaluation/audit only. Never imported by the control program."""
import argparse
import csv
import gzip
import hashlib
import json
import math
from collections import Counter
from pathlib import Path
from cap.equipment import ROOT, inventory
from ablation.io import sha256, write_json
from ablation.run import verify, MODES, LAYOUTS


def wilson(k, n):
    z = 1.95996398454
    p = k/n
    center = (p + z*z/(2*n))/(1 + z*z/n)
    radius = z*math.sqrt(p*(1-p)/n + z*z/(4*n*n))/(1 + z*z/n)
    return [center-radius, center+radius]


def paired(rows, first, second):
    a = {r['layout']: bool(r['success']) for r in rows if r['mode'] == first}
    b = {r['layout']: bool(r['success']) for r in rows if r['mode'] == second}
    assert a.keys() == b.keys()
    wins = sum(b[k] and not a[k] for k in a)
    losses = sum(a[k] and not b[k] for k in a)
    n = wins+losses
    pvalue = min(1., 2*sum(math.comb(n, i) for i in range(min(wins, losses)+1))/2**n) if n else 1.
    return {'first': first, 'second': second, 'second_only_success': wins, 'first_only_success': losses,
            'both_success': sum(a[k] and b[k] for k in a), 'both_failure': sum(not a[k] and not b[k] for k in a),
            'success_rate_difference': (wins-losses)/len(a), 'exact_mcnemar_two_sided_p': pvalue}


def failure_detail(run, result, trace):
    if result['success']:
        return 'success', ''
    errors = [r for r in trace if 'error' in r]
    if errors:
        text = errors[-1]['error']
        if 'tracking error' in text:
            return 'tracking_error', text
        if 'time limit' in text:
            return 'timeout', text
        return 'execution_error', text
    if (run/'perception_error.json').exists():
        return 'perception_reject', json.loads((run/'perception_error.json').read_text())['error']
    return result['reason'], result['reason']


def report(release, tag):
    frozen, manifest = verify(release)
    folder = ROOT/'results'/tag
    layouts = [p['id'] for p in json.loads(LAYOUTS.read_text())['placements'] if p['split'] == 'test']
    rows = json.loads((folder/'paired_results.json').read_text())
    expected = {(m, p) for m in MODES for p in layouts}
    assert len(rows) == len(expected) == 80
    assert {(r['mode'], r['layout']) for r in rows} == expected
    expected_views = {'legacy_top': ['top'], 'top': ['top'], 'main': ['main'], 'top_main': ['top', 'main']}
    flat = []
    depth_files = 0
    environments = []
    for result in rows:
        run = folder/result['mode']/result['layout']
        assert json.loads((run/'result.json').read_text()) == result
        environments.append(json.loads((run/'environment.json').read_text()))
        assert result['manifest_sha256'] == sha256(frozen/'manifest.json')
        assert result['retries'] == 0 and result['elapsed_sim_s'] <= 7+1e-6
        truth = json.loads((run/'private/evaluation.json').read_text())
        trace = [json.loads(s) for s in (run/'trace.jsonl').read_text().splitlines()]
        observed = set()
        for event in trace:
            if event['op'] == 'observe' and 'result' in event:
                obs = event['result']
                observed.add(obs['measurement_id'])
                saved = run/'observations'/obs['measurement_id']/'observation.json'
                assert json.loads(saved.read_text()) == obs
                for c in obs['cameras'].values():
                    assert Path(c['rgb']).exists()
                    assert Path(c['depth_m']).exists() or Path(c['depth_m']+'.gz').exists()
            elif event['op'] not in ['observe', 'start_evaluation', 'finish']:
                assert event['args']['measurement_id'] in observed
        if result['success']:
            assert truth['success'] and not truth['action_error'] and result['policy_returncode'] == 0
            metrics = truth['metrics']
            assert metrics['height_delta'] > .02 and metrics['above_hold_s'] >= .5 and metrics['max_tilt_deg'] <= 35
        perception_file = run/'policy_measurement.json'
        if not perception_file.exists():
            perception_file = run/'perception_error.json'
        measurement = json.loads(perception_file.read_text())
        assert measurement['cameras_used'] == expected_views[result['mode']]
        assert measurement['measurement_id'] in observed
        if result['mode'] == 'top_main' and result['success']:
            assert measurement['cross_view_distance_m'] <= .04 and measurement['cross_view_height_difference_m'] <= .02
        archive = json.loads((run/'depth_archive.json').read_text())
        for entry in archive.values():
            h = hashlib.sha256()
            with gzip.open(run/entry['archive'], 'rb') as stream:
                for block in iter(lambda: stream.read(1024*1024), b''):
                    h.update(block)
            assert h.hexdigest() == entry['sha256_raw']
            depth_files += 1
        cause, detail = failure_detail(run, result, trace)
        flat.append({'mode': result['mode'], 'layout': result['layout'], 'success': result['success'],
                     'failure_category': cause, 'failure_detail': detail, 'retries': 0,
                     'estimated_rim_z_m': measurement.get('rim_point_world_m', [None, None, None])[2],
                     'cross_view_distance_m': measurement.get('cross_view_distance_m'),
                     'cross_view_height_difference_m': measurement.get('cross_view_height_difference_m'),
                     'simulation_seconds': result['elapsed_sim_s'], 'policy_wall_seconds': result['policy_wall_seconds'],
                     'total_wall_seconds': result['wall_seconds']})
    summary = {}
    for mode in MODES:
        subset = [r for r in flat if r['mode'] == mode]
        k, n = sum(r['success'] for r in subset), len(subset)
        summary[mode] = {'successes': k, 'episodes': n, 'success_rate': k/n, 'wilson_95_interval': wilson(k,n),
                         'mean_policy_wall_seconds': sum(r['policy_wall_seconds'] for r in subset)/n,
                         'mean_simulation_seconds': sum(r['simulation_seconds'] for r in subset)/n,
                         'failure_categories': dict(Counter(r['failure_category'] for r in subset if not r['success']))}
    comparisons = [paired(flat, a, b) for a,b in manifest['secondary_contrasts']]
    primary = paired(flat, *manifest['primary_contrast'])
    if primary['second_only_success'] == primary['first_only_success'] == 0:
        interpretation = '本轮增强顶视与双视角在全部位置上的成败一致，没有观察到增加第二视角带来的成功率收益。这不证明两者普遍等效；20 个位置不足以排除较小差异，且本轮未加入遮挡或传感器扰动。'
        if summary['top']['successes'] == len(layouts):
            interpretation += '增强顶视已达到本组样本 100% 的成功率上限，当前条件难以检验第二视角在更困难场景中的潜在收益。'
    elif primary['exact_mcnemar_two_sided_p'] >= .05:
        interpretation = '本轮观察到的配对差异未达到双侧 0.05 水平，尚不足以支持增加第二视角能提高成功率的结论；也不能据此证明两者等效。'
    elif primary['success_rate_difference'] > 0:
        interpretation = '在本轮固定场景与位置分布内，增加第二视角的成功率提升达到配对双侧 0.05 水平。该结论限于本次预先确定的主要比较；仍需在遮挡、标定扰动和更多位置上验证。'
    else:
        interpretation = '在本轮固定场景与位置分布内，双视角成功率低于增强顶视，差异达到配对双侧 0.05 水平。增加相机没有在本轮带来成功率收益。'
    write_json(folder/'analysis.json', {'summary': summary, 'primary_comparison': primary, 'secondary_comparisons': comparisons})
    with (folder/'episodes.csv').open('w') as output:
        writer = csv.DictWriter(output, fieldnames=list(flat[0]))
        writer.writeheader(); writer.writerows(flat)
    assert inventory() == json.loads((ROOT/'results/multiview_pipette_before.json').read_text())
    assert all(environment == environments[0] for environment in environments)
    assert environments[0]['cuda_available'] and environments[0]['cuda_device_count'] > 0
    audit = {'paired_episodes': len(rows), 'unseen_positions_per_condition': len(layouts),
             'camera_subsets_verified': True, 'observation_action_provenance_verified': True,
             'original_success_criteria_verified': True, 'frozen_artifacts_verified': True,
             'lossless_depth_files_verified': depth_files, 'pipette_unchanged': True,
             'same_execution_environment_verified': True, 'environment': environments[0]}
    write_json(folder/'completion_audit.json', audit)
    lines = ['# 单视角与多视角配对消融结果', '',
             '同一批 20 个未参与调试位置，四组各运行一次，共 80 次。动作代码、控制器、判据与重试次数相同。', '',
             '| 条件 | 成功数 | 成功率 | Wilson 95% 区间 | 平均程序墙钟秒数 |', '|---|---:|---:|---:|---:|']
    for mode in MODES:
        s = summary[mode]; lo, hi = s['wilson_95_interval']
        lines.append(f"| {mode} | {s['successes']}/20 | {s['success_rate']:.0%} | {lo:.1%}–{hi:.1%} | {s['mean_policy_wall_seconds']:.2f} |")
    lines += ['', f"主对照 top → top_main：成功率差 {primary['success_rate_difference']:+.0%}；仅多视角成功 {primary['second_only_success']} 个位置，仅增强顶视成功 {primary['first_only_success']} 个位置；配对精确 McNemar 双侧 p={primary['exact_mcnemar_two_sided_p']:.4g}。", '',
              interpretation, '',
              '成功数是实际执行与原评估器验证的结果；拒绝错误估计不会自动记为成功。没有更新模型权重，没有逐次调用模型重新生成程序。', '',
              '| 位置 | legacy_top | top | main | top_main |', '|---|---|---|---|---|']
    for layout in layouts:
        cells = []
        for mode in MODES:
            row = next(r for r in flat if r['layout']==layout and r['mode']==mode)
            cells.append('成功' if row['success'] else row['failure_category'])
        lines.append('| '+layout+' | '+' | '.join(cells)+' |')
    shared_timeouts = [layout for layout in layouts
                       if all(next(r for r in flat if r['layout'] == layout and r['mode'] == mode)['failure_category'] == 'timeout'
                              for mode in MODES)]
    if shared_timeouts:
        lines += ['', '四组共同超时位置：'+', '.join(shared_timeouts)+'。这些位置体现共用动作程序与 7 秒预算的限制。即使物体曾经达到抬升和保持阈值，只要程序出现执行异常，仍按预先确定的规则计失败；本轮没有延长时限或补跑替换。']
    lines += ['', '本轮只测试同一场景内的位置变化，识别仍使用蓝色支架、浅色试管及突出支架的先验。未测试换物体、相机扰动或强遮挡；不能把本轮差异外推为多视角普遍优于单视角。', '',
              'legacy_top → top 的差异体现识别改进；top → top_main 才是增加第二视角的主要消融。main 单视角用于检查第二视角是否单独已足够。', '',
              '程序墙钟耗时包括观测、通信与仿真推进，且所有组都渲染并记录三路相机以保持负载一致；它不能代表实际部署中增加相机的纯计算开销。次要比较是探索性结果，未做多重比较校正。', '',
              '完整失败原因与耗时见 episodes.csv；冻结代码和布局哈希见 release manifest。深度文件以 .npy.gz 无损保存，并已按原始 SHA-256 核验。', '']
    (folder/'REPORT.md').write_text('\n'.join(lines))
    print('\n'.join(lines))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('release'); parser.add_argument('tag')
    args = parser.parse_args()
    report(args.release,args.tag)
