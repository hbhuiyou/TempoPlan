"""Refresh pooled and current-model benchmark summaries from the audited ledger."""
import json
from pathlib import Path
import sys

PROJECT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT))
from ablation.io import write_json
from agent_benchmark.study import TASKS, wilson

STUDY = PROJECT / 'results/agent_benchmark/model_segment_after_switch_20261115'


def main():
    ledger = json.loads((STUDY / 'ledger.json').read_text())
    rows = []
    for task, label, _ in TASKS:
        entries = ledger['tasks'][task]['episodes']
        completed = [e for e in entries if e['status'] == 'completed']
        current = [e for e in completed if e.get('cohort') is None]
        pooled_successes = sum(bool(e.get('success')) for e in completed)
        current_successes = sum(bool(e.get('success')) for e in current)
        rows.append({
            'task': task, 'label': label, 'planned': 100,
            'pooled_completed': len(completed), 'pooled_successes': pooled_successes,
            'pooled_success_rate': pooled_successes / len(completed) if completed else None,
            'pooled_wilson_95': wilson(pooled_successes, len(completed)),
            'current_model_completed': len(current), 'current_model_successes': current_successes,
            'current_model_success_rate': current_successes / len(current) if current else None,
            'unique_layouts_used': len({e['layout'] for e in entries if e.get('counted')}),
            'interrupted_after_evaluation': sum(e['status'] == 'interrupted_after_evaluation' for e in entries),
        })
    data = {
        'seed': 0, 'planned_per_task': 100,
        'aggregation': 'Pooled actual completed episodes across prior model sessions and current session; model cohorts remain tagged in ledger.',
        'current_model_segment': 'after_latest_system_reported_switch',
        'review_status': 'self_reviewed_provisional', 'tasks': rows,
        'pooled_completed': sum(r['pooled_completed'] for r in rows),
        'pooled_successes': sum(r['pooled_successes'] for r in rows),
        'current_model_completed': sum(r['current_model_completed'] for r in rows),
        'current_model_successes': sum(r['current_model_successes'] for r in rows),
    }
    write_json(STUDY / 'cumulative_summary.json', data)
    lines = [
        '# 累计成功率：跨模型已完成回合合并统计', '',
        '沿用所有历史真实完成回合，模型来源保存在 ledger.json。已完成的任务布局不再重跑；当前模型从每项任务下一个未使用布局继续。模型自评，结果为 provisional。', '',
        '| 任务 | 累计成功/回合 | 累计成功率 | 当前模型成功/回合 | 已用布局数 |',
        '|---|---:|---:|---:|---:|',
    ]
    for r in rows:
        pooled = '未测' if r['pooled_success_rate'] is None else f"{r['pooled_success_rate']:.1%}"
        current = '未测' if not r['current_model_completed'] else f"{r['current_model_successes']}/{r['current_model_completed']}"
        lines.append(f"| {r['label']} | {r['pooled_successes']}/{r['pooled_completed']} | {pooled} | {current} | {r['unique_layouts_used']} |")
    lines.extend([
        '',
        f"累计：{data['pooled_successes']}/{data['pooled_completed']} 次成功；当前模型：{data['current_model_successes']}/{data['current_model_completed']}。",
        '各任务目标仍为100个成功计分回合。曾在不同模型间重复的历史布局按实际完成回合纳入累计成功率；未来调度器会跳过所有曾用布局。',
        '启动后但未完成的回合只在中断字段中记录，不进入成功率分母。', ''
    ])
    (STUDY / 'REPORT.md').write_text('\n'.join(lines))
    print(json.dumps(data, ensure_ascii=False))


if __name__ == '__main__':
    main()
