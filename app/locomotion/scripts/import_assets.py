#!/usr/bin/env python3
"""Download, import, or verify locked locomotion resources."""
import argparse
from contextlib import ExitStack
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SONIC_ROOT = ROOT.parents[1]
sys.path.insert(0, str(SONIC_ROOT / 'bin'))
from assets import checked_archive, fetch_https, load_assets, payload_lock, resource_download, unpack_archive


def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(4*1024*1024), b''):
            h.update(block)
    return h.hexdigest()


CUDA_GRAPH_MODEL = 'policies/x2_sonic_v16ft8_45000_g1_cuda.onnx'


def entries(profile, *, bundle=None, planner_only=False):
    # The CUDA Graph weight is optional; standard CUDA uses the common Tracker.
    return [item for item in json.loads((ROOT/'resources.lock.json').read_text())['files']
            if profile in item['profiles']
            and (not planner_only or item.get('component') != 'tracker')
            and (item['path'] != CUDA_GRAPH_MODEL or (ROOT / CUDA_GRAPH_MODEL).exists()
                 or (bundle is not None and (bundle / CUDA_GRAPH_MODEL).exists()))]


def target_path(item):
    if item.get('install_path'):
        return SONIC_ROOT / item['install_path']
    return ROOT / item['path']


def verify(profile, planner_only=False):
    failures = []
    selected = entries(profile, planner_only=planner_only)
    for item in selected:
        path = target_path(item)
        if not path.is_file() or path.stat().st_size != item['bytes'] or sha(path) != item['sha256']:
            failures.append(item['path'])
    print(json.dumps(dict(profile=profile, checked=len(selected), passed=not failures,
                          missing_or_mismatched=failures), indent=2))
    return int(bool(failures))


def download(profile, planner_only=False):
    lock = json.loads((ROOT / 'resources.lock.json').read_text())
    bundle = SONIC_ROOT / 'offline-bundle'
    unresolved = []
    with payload_lock('locomotion-assets', SONIC_ROOT), ExitStack() as cleanup:
        spec = lock.get('bundled_resources', {})
        bundled_paths = set(spec.get('paths', ()))
        packaged_files = {'app/locomotion/' + x['path']: dict(mode=0o644, size=x['bytes'], sha256=x['sha256'])
                          for x in lock['files'] if x['path'] in bundled_paths}
        stage = operator_stage = None
        app_lock, app_manifests = load_assets(SONIC_ROOT)
        operator_spec = app_lock['assets']['operator-resources']
        operator_manifest = app_manifests['operator-resources']
        for item in entries(profile, bundle=bundle, planner_only=planner_only):
            relative = item['path']
            target = target_path(item)
            if not target.resolve().is_relative_to(SONIC_ROOT):
                raise ValueError(f'Resource path escapes the project: {relative}')
            if target.exists():
                if target.is_file() and target.stat().st_size == item['bytes'] and sha(target) == item['sha256']:
                    continue
                hint = '; run git lfs pull' if item.get('install_path') else ''
                raise ValueError(f'Existing resource differs: {target.relative_to(SONIC_ROOT)}{hint}')
            candidates = [bundle / relative, ROOT.parent / relative]
            if item.get('legacy_path'):
                candidates.extend((ROOT / item['legacy_path'], SONIC_ROOT.parent / 'x2-locomotion' / item['legacy_path']))
            extra = SONIC_ROOT.parent
            candidates.append(extra / 'x2-locomotion' / relative)
            if relative.startswith('x2_urdf/'):
                candidates.append(extra / 'mc-rl' / relative)
            elif relative.startswith('gear_sonic/data/assets/robot_description/urdf/x2_ultra/meshes/'):
                candidates.append(extra / 'mc-rl/x2_urdf/X2_URDF-v1.3.0/meshes' / target.name)
            source = next((p for p in candidates if p.is_file() and p.stat().st_size == item['bytes']
                           and sha(p) == item['sha256']), None)
            operator_entry = operator_manifest['files'].get('app/' + relative, {})
            if source is None and (operator_entry.get('size'), operator_entry.get('sha256')) == (item['bytes'], item['sha256']):
                if operator_stage is None:
                    archive = resource_download('operator-resources', operator_spec, app_lock, SONIC_ROOT)
                    operator_stage = Path(cleanup.enter_context(tempfile.TemporaryDirectory()))
                    print(f'复用操作端资源包：{archive.name}', flush=True)
                    unpack_archive(archive, operator_manifest, operator_stage)
                source = operator_stage / 'app' / relative
            if source is None and relative in bundled_paths:
                if stage is None:
                    name = spec['archive_name']
                    if Path(name).name != name:
                        raise ValueError('Invalid bundled locomotion archive name')
                    archive = checked_archive(SONIC_ROOT / 'assets' / name, spec)
                    stage = Path(cleanup.enter_context(tempfile.TemporaryDirectory()))
                    print(f'校验通过，开始解压步态资源包：{archive.name}', flush=True)
                    unpack_archive(archive, dict(architecture='app', files=packaged_files, symlinks={}), stage)
                source = stage / 'app/locomotion' / relative
            if source is None and item.get('install_path'):
                raise ValueError(f'Missing LFS model: {item["install_path"]}; run git lfs pull in the SONIC checkout')
            if source is None:
                url = lock['download_urls'].get(relative)
                for prefix, base in lock['download_prefixes'].items():
                    if relative.startswith(prefix):
                        url = base + relative.removeprefix(prefix)
                        break
                if url is None:
                    unresolved.append(relative)
                    continue
                source = fetch_https('locomotion', {
                    'url': url,
                    'archive_name': item['sha256'] + '-' + target.name,
                    'archive_size': item['bytes'],
                    'archive_sha256': item['sha256'],
                }, False, SONIC_ROOT)
            target.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.NamedTemporaryFile(dir=target.parent, delete=False) as stream:
                temporary = Path(stream.name)
            try:
                shutil.copyfile(source, temporary)
                if temporary.stat().st_size != item['bytes'] or sha(temporary) != item['sha256']:
                    raise ValueError(f'Resource changed while copying: {relative}')
                os.link(temporary, target)
            finally:
                temporary.unlink(missing_ok=True)
    if unresolved:
        raise ValueError('Place matching files under offline-bundle/ in the SONIC root:\n  ' + '\n  '.join(unresolved))
    return verify(profile, planner_only)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    for name in ('download', 'import', 'verify'):
        p = sub.add_parser(name)
        p.add_argument('--profile', choices=('cpu', 'cuda'), default='cpu')
        p.add_argument('--planner-only', action='store_true')
        if name == 'import':
            p.add_argument('bundle', type=Path, help='Unpacked approved bundle, same relative layout as the lock file')
    args = parser.parse_args()
    if args.command == 'verify':
        return verify(args.profile, args.planner_only)
    if args.command == 'download':
        try:
            return download(args.profile, args.planner_only)
        except (OSError, ValueError, subprocess.CalledProcessError) as exc:
            parser.exit(1, f'{exc}\n')
    source_root = args.bundle.resolve(strict=True)
    plan = []
    for item in entries(args.profile, bundle=source_root, planner_only=args.planner_only):
        source = (source_root/item['path']).resolve(strict=True)
        target = target_path(item)
        if not source.is_relative_to(source_root) or not target.resolve().is_relative_to(SONIC_ROOT):
            raise ValueError('Resource path escapes the bundle or repository')
        if source.stat().st_size != item['bytes'] or sha(source) != item['sha256']:
            raise ValueError('Resource checksum differs: '+item['path'])
        if target.exists() and sha(target) != item['sha256']:
            raise ValueError('Existing resource differs; no files imported: '+item['path'])
        plan.append((source, target, item['sha256']))
    # Validate the whole bundle before writing. Existing differing files are never replaced.
    for source, target, expected in plan:
        if target.exists():
            continue
        target.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=target.parent, delete=False) as stream:
            temporary = Path(stream.name)
        try:
            shutil.copyfile(source, temporary)
            if sha(temporary) != expected:
                raise ValueError('Resource changed while copying: '+target.name)
            # An exclusive hard link prevents overwriting a concurrent installation.
            os.link(temporary, target)
        finally:
            temporary.unlink(missing_ok=True)
    return verify(args.profile, args.planner_only)


if __name__ == '__main__':
    raise SystemExit(main())
