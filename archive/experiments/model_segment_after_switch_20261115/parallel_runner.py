"""Concurrent-task launcher with a locked, merge-safe shared ledger."""
import fcntl
import json
import os
from pathlib import Path
import sys

PROJECT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT))
from ablation.io import write_json as atomic_write_json
from agent_benchmark import study

study.STUDY = PROJECT / 'results/agent_benchmark/model_segment_after_switch_20261115'
LEDGER = (study.STUDY / 'ledger.json').resolve()
LOCK = study.STUDY / '.ledger.lock'


def merge_write_json(path, data):
    path = Path(path)
    if path.resolve() != LEDGER:
        atomic_write_json(path, data)
        return
    LOCK.parent.mkdir(parents=True, exist_ok=True)
    with LOCK.open('a+') as lock:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX)
        current = json.loads(path.read_text()) if path.exists() else {}
        merged = dict(data)
        merged_tasks = {}
        for task, requested in data['tasks'].items():
            prior = current.get('tasks', {}).get(task, {})
            entries = list(prior.get('episodes', []))
            locations = {e.get('run'): i for i, e in enumerate(entries)}
            for entry in requested.get('episodes', []):
                key = entry.get('run')
                if key in locations:
                    index = locations[key]
                    prior_entry = entries[index]
                    rank = {'launching': 0, 'running': 1, 'completed': 2,
                            'startup_failed': 2, 'interrupted_after_evaluation': 2}
                    # A stale process snapshot may never roll a run back from
                    # a more advanced state. Terminal states are immutable.
                    if rank.get(entry.get('status'), 0) >= rank.get(prior_entry.get('status'), 0):
                        entries[index] = entry
                else:
                    locations[key] = len(entries)
                    entries.append(entry)
            merged_tasks[task] = {**prior, **requested, 'episodes': entries}
        for key, value in current.items():
            if key != 'tasks' and key not in merged:
                merged[key] = value
        merged['tasks'] = merged_tasks
        atomic_write_json(path, merged)
        fcntl.flock(lock.fileno(), fcntl.LOCK_UN)


study.write_json = merge_write_json

if __name__ == '__main__':
    study.main()
