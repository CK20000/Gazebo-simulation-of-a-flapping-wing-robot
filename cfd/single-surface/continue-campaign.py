#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""One public Linux or Windows/WSL entry point. No solution on import."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time

ROOT = Path(__file__).resolve().parent
WORK = ROOT / 'work'
STOP = WORK / 'STOP'
MANIFEST = ROOT / 'SHA256SUMS'


def digest(path):
    with path.open('rb') as src:
        return hashlib.file_digest(src, 'sha256').hexdigest()


def verify():
    files = {}
    for line in MANIFEST.read_text().splitlines():
        expected, name = line.split('  ', 1)
        path = ROOT / name
        if not path.resolve().is_relative_to(ROOT) or name in files or digest(path) != expected:
            raise SystemExit('Unexpected or modified package file: ' + name)
        files[name] = expected
    checks = json.loads((ROOT / 'mesh-check.json').read_bytes())
    cases = {f's{station}-{level}' for station in ('05','09','11') for level in ('coarse','medium')}
    if set(checks) != cases:
        raise SystemExit('Expected six initial mesh checks')
    for case, entry in checks.items():
        meta = json.loads((ROOT / 'cases' / case / 'section.json').read_bytes())
        if (not entry['passed'] or entry['regions'] != 1 or entry['min_volume_m3'] <= 0
                or meta['snapshot_sha256'] != files['bird3.json']):
            raise SystemExit('Invalid geometry record: ' + case)
        for name, expected in entry['files'].items():
            if files[f'cases/{case}/{name}'] != expected:
                raise SystemExit('Changed mesh input: ' + case + '/' + name)
    print(f'Verified {len(files)} public files and six initial mesh records.', flush=True)
    return files


def initialise(files):
    identity = digest(MANIFEST)
    if not WORK.exists():
        stage = Path(tempfile.mkdtemp(prefix='.staging-', dir=ROOT))
        for name in files:
            if (name in ('bird3.json', 'mesh-check.json', 'continuation/continuation.json')
                    or name.startswith(('cases/', 'continuation/meshes/'))):
                out = stage / name
                out.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(ROOT / name, out)
                if digest(out) != files[name]:
                    raise SystemExit('Work copy did not verify: ' + name)
        (stage / 'release.sha256').write_text(identity)
        stage.rename(WORK)
    if WORK.is_symlink() or (WORK / 'release.sha256').read_text() != identity:
        raise SystemExit('Work belongs to another release. Keep it separate.')
    for name in files:
        if name in ('bird3.json','mesh-check.json','continuation/continuation.json') or name.startswith('continuation/meshes/'):
            if digest(WORK / name) != files[name]:
                raise SystemExit('Work input changed: ' + name)


def verified_build(files):
    library = ROOT / '.local/libsingleSail.so'
    receipt = ROOT / '.local/build-id'
    if not library.is_file() or not receipt.is_file():
        raise SystemExit('Build singleSail first: bash foam.sh bash build.sh')
    signed = {}
    for line in receipt.read_text().splitlines():
        sha, name = line.split(maxsplit=1)
        signed[name] = sha
    if any(files[name] != signed.get(name) for name in ['singleSail.C','sdk.py','build.sh']):
        raise SystemExit('Stale extension. Run bash foam.sh bash build.sh')


def stop_id():
    try:
        item = STOP.stat()
    except FileNotFoundError:
        return ''
    return f'{item.st_ino}:{item.st_mtime_ns}:{item.st_size}'


def ready(resume):
    if (WORK / 'active.lock').exists():
        raise SystemExit('Controller locked. Inspect before restarting.')
    report = WORK / 'progress.json'
    status = json.loads(report.read_bytes()) if report.exists() else {}
    stage = status.get('stage')
    if stage == 'complete':
        print('This campaign has finished; no work was repeated.')
        return False
    if stage not in (None, 'stopped'):
        raise SystemExit('Last exit was not a verified stop. Inspect the work directory.')
    marker = stop_id()
    if os.environ.get('BIRD3_BACKGROUND') == '1':
        if marker != os.environ.get('BIRD3_STOP_ID', ''):
            raise SystemExit('Unrecognized STOP; automatic resume refused.')
        if stage == 'stopped' and not marker:
            raise SystemExit('No watcher authorization for a stopped controller.')
        resume = bool(marker)
    if marker:
        if not resume or stage != 'stopped' or stop_id() != marker:
            raise SystemExit('STOP retained. Read progress and use --resume after a clean pause.')
        STOP.rename(WORK / f'STOP.used-{time.time_ns()}')
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_mutually_exclusive_group()
    actions.add_argument('--verify', action='store_true', help='Check files only; no work created')
    actions.add_argument('--prepare', action='store_true', help='Create an isolated work copy only')
    actions.add_argument('--resume', action='store_true', help='Acknowledge a manual stop')
    args = parser.parse_args()
    files = verify()
    if args.verify:
        return 0
    verified_build(files)
    initialise(files)
    if args.prepare or not ready(args.resume):
        return 0
    command = ['bash','./foam.sh','python3','-B','-u','continuation/controller.py']
    if os.name == 'nt':
        command = ['wsl.exe','--cd',str(ROOT),'--exec',*command]
    return subprocess.run(command, cwd=ROOT, check=False).returncode


if __name__ == '__main__':
    raise SystemExit(main())
