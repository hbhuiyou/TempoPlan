import gzip
import hashlib
import json
from pathlib import Path
import shutil

import numpy as np


def json_default(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, Path):
        return str(value)
    raise TypeError(f"Cannot serialize {type(value).__name__}")


def write_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False,
                                    default=json_default) + '\n', encoding='utf-8')
    temporary.replace(path)


def sha256(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            h.update(block)
    return h.hexdigest()


def load_depth(path):
    path = Path(path)
    if path.suffix == '.gz':
        compressed = path
    elif path.exists():
        return np.load(path, allow_pickle=False)
    else:
        compressed = Path(str(path) + '.gz')
    with gzip.open(compressed, 'rb') as stream:
        return np.load(stream, allow_pickle=False)


def archive_depths(run):
    """Losslessly archive completed-run depth files, preserving logical paths."""
    run = Path(run)
    manifest_path = run / 'depth_archive.json'
    entries = json.loads(manifest_path.read_text()) if manifest_path.exists() else {}
    for path in sorted((run / 'observations').glob('*/*_depth.npy')):
        logical = str(path.relative_to(run))
        digest = sha256(path)
        archive = Path(str(path) + '.gz')
        temporary = Path(str(archive) + '.tmp')
        with path.open('rb') as source, gzip.open(temporary, 'wb', compresslevel=1) as target:
            shutil.copyfileobj(source, target)
        check = hashlib.sha256()
        with gzip.open(temporary, 'rb') as stream:
            for block in iter(lambda: stream.read(1024*1024), b''):
                check.update(block)
        if check.hexdigest() != digest:
            raise ValueError('Lossless depth archive verification failed')
        temporary.replace(archive)
        entries[logical] = {'archive': str(archive.relative_to(run)), 'sha256_raw': digest,
                            'raw_bytes': path.stat().st_size, 'archive_bytes': archive.stat().st_size}
        write_json(manifest_path, entries)
        path.unlink()
    return entries
