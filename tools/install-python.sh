#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
index=https://pypi.org/simple
if [[ ${1:-} == -cn || ${1:-} == --cn ]]; then
    index=https://pypi.tuna.tsinghua.edu.cn/simple
    shift
fi
role=${1:-}
[[ $# == 1 && ( $role == operator || $role == pc2 ) ]] || { printf '%s\n' 'Usage: install-python.sh [-cn] operator|pc2' >&2; exit 2; }
venv="$ROOT/.venv"
if [[ $role == pc2 && ${SONIC_PC2_BACKEND:-gpu} == cpu ]]; then
    [[ $(uname -m) == aarch64 ]] || { printf '%s\n' 'PC2 CPU wheels require AArch64.' >&2; exit 2; }
    venv="$ROOT/.deps/venv-pc2-cpu"
fi
python="$venv/bin/python3"
[[ -x $python ]] || python3.10 -m venv --system-site-packages "$venv"
pip=( "$python" -m pip --isolated install --disable-pip-version-check --index-url "$index" )
if [[ $role == pc2 ]]; then
    pip+=(--cache-dir "$ROOT/.downloads/pip")
fi
"${pip[@]}" numpy==1.26.4 scipy==1.15.3 pyzmq==27.2.0 PyYAML==6.0.2 joblib==1.6.0 msgpack==1.2.3 empy==3.3.4
if [[ $role == operator ]]; then
    "${pip[@]}" mujoco==3.15.0 onnxruntime==1.23.2 xrobotoolkit-sdk==1.1.0
    # The Pico pose conversion imports PyTorch even when the planner uses ONNX.
    "${pip[@]}" --index-url https://download.pytorch.org/whl/cpu 'torch==2.5.1+cpu'
else
    "${pip[@]}" mujoco==3.15.0
fi
"${pip[@]}" threadpoolctl==3.6.0
if [[ $role == pc2 && ${SONIC_PC2_BACKEND:-gpu} == cpu ]]; then
    bundle="$ROOT/assets/pc2/onnxruntime-cpu"
    file=onnxruntime-1.23.2-cp310-cp310-manylinux_2_27_aarch64.manylinux_2_28_aarch64.whl
    digest=8f7d1fe034090a1e371b7f3ca9d3ccae2fabae8c1d8844fb7371d1ea38e8e8d2
    printf '%s  %s\n' "$digest" "$bundle/$file" | sha256sum --check --status || {
        printf '%s\n' 'Bundled CPU wheel missing or corrupt. Re-copy the deployment files.' >&2
        exit 1
    }
    "${pip[@]}" "$bundle/$file"
    "$python" -c 'import onnxruntime as o; p = o.get_available_providers(); assert o.__version__ == "1.23.2" and "CPUExecutionProvider" in p and "CUDAExecutionProvider" not in p'
elif [[ $role == pc2 ]]; then
    "$ROOT/bin/python" -c 'import onnxruntime as o; p=o.get_available_providers(); assert o.__version__=="1.23.0" and "CUDAExecutionProvider" in p; print("PC2 GPU ONNX Runtime", o.__version__, "available providers=",p)' || {
        printf '%s\n' '预编译 GPU ONNX Runtime 校验失败，请运行 PC2 build.sh。' >&2
        exit 1
    }
fi
