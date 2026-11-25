"""Checksum-verified relocation of closed trials to the shared data disk.

No evidence is discarded. Original paths remain usable through symlinks.
This is storage maintenance, not a change to any task or scoring policy.
"""
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import shutil

PROJECT = Path('/root/Coding Agent')
STUDY = PROJECT/'results/agent_benchmark/current_model_seed0_100_20261115'
DESTINATION = Path('/root/gpufree-share/CodingAgentEvaluations/current_model_seed0_100_20261115')


def tree_hashes(path):
    return {str(f.relative_to(path)): hashlib.sha256(f.read_bytes()).hexdigest()
            for f in sorted(path.rglob('*')) if f.is_file()}


def main():
    data = json.loads((STUDY/'ledger.json').read_text())
    manifest_path = STUDY/'storage_archive.json'
    record = json.loads(manifest_path.read_text()) if manifest_path.exists() else {'archives': []}
    for task in data['tasks'].values():
        for episode in task['episodes']:
            if episode['status'] != 'completed': continue
            source = PROJECT/episode['run']
            if source.is_symlink(): continue
            process = json.loads((source/'process.json').read_text())
            proc = Path(f"/proc/{process['pid']}/cmdline")
            if proc.exists() and b'agent_benchmark.bridge' in proc.read_bytes():
                continue
            # The launcher archives depth only after bridge exit. Require it.
            if not (source/'depth_archive.json').exists(): continue
            target = DESTINATION/source.relative_to(STUDY)
            target.parent.mkdir(parents=True, exist_ok=True)
            if target.exists(): raise FileExistsError(str(target))
            before = tree_hashes(source)
            shutil.copytree(source, target)
            if tree_hashes(target) != before:
                raise RuntimeError('Archive checksum mismatch; original retained: '+str(source))
            staging = source.with_name(source.name+'.verified_local_copy')
            source.rename(staging)
            try: source.symlink_to(target, target_is_directory=True)
            except Exception:
                staging.rename(source)
                raise
            shutil.rmtree(staging)  # Only the fully verified duplicate copy.
            record['archives'].append({'original': str(source), 'archive': str(target),
                'archived_at': datetime.now(timezone.utc).isoformat(),
                'files': before, 'verified_lossless': True})
            manifest_path.write_text(json.dumps(record, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps({'archived_trials': len(record['archives']), 'destination': str(DESTINATION)}))


if __name__ == '__main__': main()
