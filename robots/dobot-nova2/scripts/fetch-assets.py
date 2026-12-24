#!/usr/bin/env python3
"""Download deployment runtime assets from the immutable Hub catalogue."""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile
from urllib.request import urlopen
import zipfile


def digest(path):
    with path.open('rb') as source:
        digest = hashlib.sha256()
        for block in iter(lambda: source.read(1024 * 1024), b''):
            digest.update(block)
        return digest.hexdigest()


def main():
    root = Path(__file__).resolve().parents[1]
    cache = Path(os.environ.get('ROBONIX_ASSETS_CACHE', Path.home() / '.cache/robonix/assets'))
    cache.mkdir(parents=True, exist_ok=True)
    for asset in json.loads((root / 'assets.lock.json').read_text())['assets']:
        archive = cache / (asset['sha256'] + '.zip')
        if not archive.is_file() or digest(archive) != asset['sha256']:
            fd, name = tempfile.mkstemp(prefix='download-', suffix='.part', dir=cache)
            try:
                with os.fdopen(fd, 'wb') as target, urlopen(asset['url'], timeout=600) as source:
                    shutil.copyfileobj(source, target)
                if digest(Path(name)) != asset['sha256']:
                    raise RuntimeError('Asset SHA-256 mismatch: ' + asset['asset_id'])
                os.replace(name, archive)
            finally:
                Path(name).unlink(missing_ok=True)
        with zipfile.ZipFile(archive) as bundle:
            for name in asset['files']:
                relative = Path(name)
                if relative.is_absolute() or '..' in relative.parts:
                    raise ValueError('Invalid asset path: ' + name)
                target = root / relative
                target.parent.mkdir(parents=True, exist_ok=True)
                fd, temporary = tempfile.mkstemp(prefix=target.name + '.', dir=target.parent)
                try:
                    with os.fdopen(fd, 'wb') as output, bundle.open(name) as source:
                        shutil.copyfileobj(source, output)
                    os.replace(temporary, target)
                finally:
                    Path(temporary).unlink(missing_ok=True)
        print('Verified and installed ' + asset['asset_id'])


if __name__ == '__main__':
    main()
