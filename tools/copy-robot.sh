#!/usr/bin/env bash
set -euo pipefail

usage() {
    printf '%s\n' '用法：./tools/copy-robot.sh [--pico-only | --locomotion]（运行后输入 PC2 IP）'
    printf '%s\n' '同步 GPU/CPU 压缩运行包及所选模型。可设置 SONIC_PC2_BACKEND=cpu 仅同步 CPU 依赖。'
}

route=all
case "${1:-}" in
    -h|--help) usage; exit 0 ;;
    --pico-only|--locomotion) route=$1; shift ;;
esac
if (( $# != 0 )); then
    usage >&2
    exit 2
fi

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
if [[ ! -r config/robot.env ]]; then
    printf '%s\n' '请先填写 config/robot.env。' >&2
    exit 2
fi

(cd assets/pc2/onnxruntime-cpu && sha256sum --check --strict SHA256SUMS) || {
    printf '%s\n' 'PC2 CPU 依赖缺失或校验失败，未传输。' >&2
    exit 1
}

runtime_assets=(assets/pc2/onnxruntime-cpu)
backend=${SONIC_PC2_BACKEND:-gpu}
case "$backend" in
    gpu)
        (cd assets/pc2/onnxruntime-gpu && sha256sum --check --strict SHA256SUMS)
        runtime_assets+=(assets/pc2/onnxruntime-gpu)
        ;;
    cpu) ;;
    *) printf '%s\n' 'SONIC_PC2_BACKEND 必须为 gpu 或 cpu。' >&2; exit 2 ;;
esac

model_filters=()
if [[ $route != --locomotion ]]; then
    # Verify the PC2 model payload and transfer only paths listed in its lock.
    pico_files=$(python3 -I - "$PWD" <<'PY'
from pathlib import Path
import sys

root = Path(sys.argv[1])
sys.path.insert(0, str(root / 'bin'))
from assets import selected_assets, verify_manifest

_, specs, manifests = selected_assets(root, 'pc2', models_only=True)
for name in specs:
    verify_manifest(root, manifests[name])
    for relative in manifests[name]['files']:
        print(relative)
PY
    ) || {
        printf '%s\n' 'Pico 模型缺失或校验失败，请先运行 git lfs pull。' >&2
        exit 1
    }
    while IFS= read -r relative; do
        model_filters+=(--include="/$relative")
    done <<< "$pico_files"
fi

profile=cpu
if [[ $backend == gpu ]]; then profile=cuda; fi
planner_args=()
if [[ $route == --pico-only ]]; then planner_args+=(--planner-only); fi
if ! python3 app/locomotion/scripts/import_assets.py verify --profile "$profile" "${planner_args[@]}"; then
    printf '%s\n' '步态资源校验失败；请先准备对应模式的资源。' >&2
    exit 1
fi
resource_files=$(python3 -c '
import sys
from pathlib import Path
sys.path.insert(0, str(Path("app/locomotion/scripts").resolve()))
from import_assets import entries
for item in entries(sys.argv[1], planner_only=sys.argv[2] == "--pico-only"):
    if "install_path" in item:
        print(item["install_path"])
' "$profile" "$route")
while IFS= read -r relative; do
    if [[ -n $relative ]]; then model_filters+=(--include="/$relative"); fi
done <<< "$resource_files"
resource_files=$(python3 -c '
import sys
from pathlib import Path
sys.path.insert(0, str(Path("app/locomotion/scripts").resolve()))
from import_assets import entries
for item in entries(sys.argv[1], planner_only=sys.argv[2] == "--pico-only"):
    if "install_path" not in item:
        print(item["path"])
' "$profile" "$route")

read -r -p '请输入 PC2 IP（将更新 agi 主目录下 sonic-x2/ 的同名文件）：' ip
if ! host=$(python3 -I -c 'import ipaddress, sys; ip = ipaddress.ip_address(sys.argv[1]); assert "%" not in sys.argv[1]; print(f"[{ip}]" if ip.version == 6 else ip)' "$ip" 2>/dev/null); then
    printf '%s\n' '请输入有效的 PC2 IP 地址。' >&2
    exit 2
fi

ssh_transport='ssh -o StrictHostKeyChecking=ask -o NumberOfPasswordPrompts=1 -o ConnectTimeout=10 -o ServerAliveInterval=8 -o ServerAliveCountMax=3'
destination="agi@$host:sonic-x2"

rsync -aR --safe-links -e "$ssh_transport" \
    --exclude='.git' --exclude='.venv/' --exclude='.build/' --exclude='.deps/' \
    --exclude='.downloads/' --exclude='__pycache__/' --exclude='*.pyc' \
    --exclude='*.stl' --exclude='*.STL' --exclude='*.wav' \
    "${model_filters[@]}" \
    --exclude='/app/log/' --exclude='/app/planner_stack/models/' \
    --exclude='/app/policies/*.onnx' --exclude='/app/models/*.onnx' \
    --exclude='/app/locomotion/logs/' --exclude='/app/locomotion/runtime/' --exclude='/app/locomotion/**.onnx' \
    --exclude='/app/locomotion/assets/' --exclude='/app/locomotion/x2_urdf/' \
    --exclude='/app/locomotion/gear_sonic/data/assets/' \
    --exclude='/app/locomotion/config/zero_speed_reference.npz' \
    --exclude='/app/locomotion/config/zombie_zero_source_frame.npz' \
    --exclude='/app/gear_sonic/install.sh' \
    "${runtime_assets[@]}" assets/sonic-x2-locomotion-resources-1.0.2.tar.xz app bin runtime baseline docs tools/install-python.sh tools/copy-robot.sh config/robot.env config/effective_env.json \
    .gitattributes .gitignore .pre-commit-config.yaml .ruff.toml ASSETS.lock.json MANIFEST.json LICENSE \
    README.md README-cn.md SOURCE_PROVENANCE.json THIRD_PARTY_NOTICES*.md \
    "$destination/"

if [[ -n $resource_files ]]; then
    rsync -aL --checksum --progress -e "$ssh_transport" --files-from=- \
        --rsync-path='mkdir -p ~/sonic-x2/offline-bundle && rsync' \
        ./app/locomotion/ "$destination/offline-bundle/" <<< "$resource_files"
fi
printf '%s\n' '传输完成。登录 PC2 后按入门页准备 Podman 容器。'
