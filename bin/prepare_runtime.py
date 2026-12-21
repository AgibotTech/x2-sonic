"""Install verified, compressed ONNX Runtime dependencies without compiling ORT."""
import argparse
import json
import lzma
import os
from pathlib import Path
import shutil
import tarfile
import tempfile
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))

from assets import checked_archive, payload_lock, sha, unpack_archive

ROOT = Path(__file__).resolve().parents[1]
GPU = ROOT / 'assets/pc2/onnxruntime-gpu'
GPU_ARCHIVE = 'sonic-x2-runtime-pc2-1.0.1.tar.xz'
GPU_SHA = '743b70245892fb820661153348e3fb082dc0dfe5ca01752d479e114439fdef0c'
MANIFEST_SHA = '421bb6edce392f18e13e90aa780c25a65d9ad0c2a0d4ebed534af1ba6a15203c'
HEADER_ARCHIVE = 'onnxruntime-linux-x64-1.23.0-headers-source.tgz'
HEADER_SHA = 'b6deea7f2e22c10c043019f294a0ea4d2a6c0ae52a009c34847640db75ec5580'
OPERATOR = ROOT / 'assets/operator/onnxruntime-cpu/onnxruntime-linux-x64-1.23.2.tgz'
OPERATOR_SHA = '1fa4dcaef22f6f7d5cd81b28c2800414350c10116f5fdd46a2160082551c5f9b'


def require_hash(path, digest):
    if not path.is_file() or sha(path) != digest:
        raise ValueError(f'预编译资源缺失或校验失败: {path}')


def gpu_ready(path, manifest):
    # Keep cache verification explicit; don't accept a stale or partially
    # extracted directory as a GPU runtime. All file hashes are locked.
    for name, entry in manifest['files'].items():
        p = path / name
        if p.is_symlink() or not p.is_file() or p.stat().st_size != entry['size'] or sha(p) != entry['sha256']:
            return False
    for name, link in manifest['symlinks'].items():
        p = path / name
        if not p.is_symlink() or os.readlink(p) != link:
            return False
    return (path / 'aarch64/onnxruntime/include/onnxruntime_cxx_api.h').is_file()


def headers_only(archive, target):
    # These are architecture-independent C/C++ headers. Never extract/link
    # the x86_64 library to an ARM64 binary.
    with tarfile.open(archive, 'r:gz') as tar:
        for member in tar:
            parts = Path(member.name).parts
            if len(parts) < 3 or parts[0] != 'onnxruntime-linux-x64-1.23.0' or parts[1] != 'include':
                continue
            if not member.isfile() or '..' in parts:
                continue
            dest = target.joinpath(*parts[2:])
            dest.parent.mkdir(parents=True, exist_ok=True)
            with tar.extractfile(member) as src, dest.open('xb') as dst:
                shutil.copyfileobj(src, dst)
    if not (target / 'onnxruntime_cxx_api.h').is_file():
        raise ValueError('Missing ORT C++ API headers')


def prepare_gpu():
    archive = checked_archive(GPU / GPU_ARCHIVE, dict(archive_size=536865724, archive_sha256=GPU_SHA))
    mf = GPU / 'pc2-1.0.1.json.xz'
    require_hash(mf, MANIFEST_SHA)
    require_hash(GPU / HEADER_ARCHIVE, HEADER_SHA)
    manifest = json.loads(lzma.decompress(mf.read_bytes()))
    destination = ROOT / '.deps/pc2-gpu-runtime-1.0.1'
    destination.parent.mkdir(parents=True, exist_ok=True)
    with payload_lock('pc2-gpu-runtime', ROOT):
        if destination.exists():
            if not gpu_ready(destination, manifest):
                raise ValueError(f'GPU runtime cache 不完整，请移走后重试: {destination}')
            print(f'预编译 GPU Runtime 校验通过，复用: {destination}')
        else:
            with tempfile.TemporaryDirectory(prefix='.gpu-stage-', dir=destination.parent) as tmp:
                stage = Path(tmp) / 'payload'
                stage.mkdir()
                unpack_archive(archive, manifest, stage)
                headers_only(GPU / HEADER_ARCHIVE, stage / 'aarch64/onnxruntime/include')
                if not gpu_ready(stage, manifest):
                    raise ValueError('解压后的 GPU runtime 文件校验失败')
                stage.rename(destination)
            print(f'预编译 GPU Runtime 解压并校验通过: {destination}')


def prepare_operator():
    require_hash(OPERATOR, OPERATOR_SHA)
    destination = ROOT / '.deps/onnxruntime'
    destination.parent.mkdir(parents=True, exist_ok=True)
    with payload_lock('operator-ort', ROOT):
        if destination.exists():
            if not (destination / 'include/onnxruntime_cxx_api.h').is_file() or not (destination / 'lib/libonnxruntime.so.1.23.2').is_file():
                raise ValueError(f'桌面 ORT 目录不完整或版本不同: {destination}')
            print(f'预编译桌面 CPU ORT 复用: {destination}')
            return
        with tempfile.TemporaryDirectory(prefix='.ort-stage-', dir=destination.parent) as tmp:
            # Archive is a pinned official release, checked above before extraction.
            import subprocess
            subprocess.run(['tar', '-xzf', str(OPERATOR), '--no-same-owner', '-C', tmp], check=True)
            stage = Path(tmp) / 'onnxruntime-linux-x64-1.23.2'
            if not (stage / 'include/onnxruntime_cxx_api.h').is_file():
                raise ValueError('Missing desktop ORT headers')
            stage.rename(destination)
        print(f'预编译桌面 CPU ORT 已解压: {destination}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('role', choices=('pc2', 'operator'))
    args = parser.parse_args()
    (prepare_gpu if args.role == 'pc2' else prepare_operator)()
