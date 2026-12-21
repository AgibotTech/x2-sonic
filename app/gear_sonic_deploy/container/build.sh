#!/usr/bin/env bash
set -euo pipefail

ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd -P)

fail() {
    printf 'SONIC PC2 build: %s\n' "$*" >&2
    exit 1
}

usage() {
    printf 'Usage: %s [--jobs N] [-cn|--cn] [--pico-only | --locomotion]\n' "$0"
    printf '%s\n' 'Run inside the PC2 container. Set SONIC_ORT_ROOT for a custom ONNX Runtime C/C++ prefix.'
    printf '%s\n' 'Default PC2 GPU build verifies/extracts the bundled ARM64 runtime; CPU is optional.'
    printf '%s\n' '-cn changes download sources, not the inference backend.'
    printf '%s\n' 'GPU uses the host CUDA toolkit mounted by run.sh.'
}

export SONIC_PC2_BACKEND=${SONIC_PC2_BACKEND:-gpu}
case "$SONIC_PC2_BACKEND" in cpu|gpu) ;; *) fail 'SONIC_PC2_BACKEND must be cpu or gpu.' ;; esac
build_args=()
install_args=()
route=all
while (($#)); do
    case "$1" in
        --jobs)
            [[ ${2:-} =~ ^[1-9][0-9]*$ ]] || fail '--jobs requires a positive integer.'
            build_args+=(--jobs "$2")
            shift 2
            ;;
        -cn|--cn)
            install_args=(-cn)
            export SONIC_HF_MIRROR=${SONIC_HF_MIRROR:-https://hf-mirror.com}
            shift
            ;;
        --pico-only|--locomotion)
            [[ $route == all || $route == "$1" ]] || { printf "%s\n" "--pico-only and --locomotion are mutually exclusive." >&2; exit 2; }
            route=$1; shift ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; fail "Unknown option: $1" ;;
    esac
done

[[ $(uname -m) == aarch64 && -f /run/.containerenv ]] || fail 'Run this entry point inside the ARM64 PC2 Podman container.'
[[ -r /opt/ros/humble/setup.bash ]] || fail 'Missing /opt/ros/humble/setup.bash. Create the container using run.sh to mount PC2 host ROS.'
cd -- "$ROOT"
if [[ $SONIC_PC2_BACKEND == cpu ]]; then
    cpu_ort=${SONIC_CPU_ORT_ROOT:-$ROOT/.deps/onnxruntime-cpu}
    [[ $cpu_ort == /* ]] || cpu_ort="$ROOT/$cpu_ort"
    if [[ -z ${SONIC_CPU_ORT_ROOT:-} ]]; then
        bundle="$ROOT/assets/pc2/onnxruntime-cpu"
        (cd -- "$bundle" && sha256sum --check --strict SHA256SUMS) || fail 'CPU runtime bundle missing or corrupt. Re-copy the deployment files.'
        archive=onnxruntime-linux-aarch64-1.16.3.tgz
        # Key the extracted prefix by archive content; retain other CPU/GPU installs.
        digest=784dbef93b40196aa668d29d78294a81c0d21361d36530b817bb24d87e8730e8
        printf '%s  %s\n' "$digest" "$bundle/$archive" | sha256sum --check --status || \
            fail 'Bundled CPU archive does not match the pinned version.'
        cpu_ort="$ROOT/.deps/onnxruntime-cpu/$digest"
        mkdir -p "$ROOT/.deps/onnxruntime-cpu"
        (
            flock 9
            if [[ ! -d $cpu_ort ]]; then
                stage=$(mktemp -d "$ROOT/.deps/onnxruntime-cpu/stage.XXXXXX")
                trap 'rm -rf -- "$stage"' EXIT
                tar -xzf "$bundle/$archive" -C "$stage" --strip-components=1 --no-same-owner
                mv -T -- "$stage" "$cpu_ort"
            fi
        ) 9>"$ROOT/.deps/onnxruntime-cpu.lock"
    fi
    [[ -r $cpu_ort/lib/libonnxruntime.so ]] || fail "Missing ARM64 CPU ONNX Runtime at $cpu_ort; see the PC2 CPU build instructions."
    cpu_ort=$(cd -- "$cpu_ort" && pwd -P)
    elf=$(LC_ALL=C readelf -h "$cpu_ort/lib/libonnxruntime.so") || fail 'Cannot inspect the CPU ONNX Runtime library.'
    [[ $elf == *AArch64* ]] || fail 'CPU ONNX Runtime library must be AArch64.'
    [[ ! -e $cpu_ort/lib/libonnxruntime_providers_cuda.so ]] || fail 'Use a CPU-only ONNX Runtime prefix for this build.'
    printf 'Using prebuilt CPU ONNX Runtime: %s (skipping the CUDA source build).\n' "$cpu_ort"
    export SONIC_CPU_ORT_ROOT=$cpu_ort
else
    build_args+=(--cuda-graph)
    [[ -x /usr/local/cuda/bin/nvcc && -r /usr/local/cuda/include/cuda_runtime_api.h ]] || \
        fail 'GPU Tracker needs the host CUDA toolkit mounted by run.sh.'
    export PATH="/usr/local/cuda/bin:$PATH"
    gpu_root="$ROOT/.deps/pc2-gpu-runtime-1.0.1/aarch64"
    python3 -I "$ROOT/bin/prepare_runtime.py" pc2
    export SONIC_ORT_ROOT=${SONIC_ORT_ROOT:-$gpu_root/onnxruntime}
    [[ -r $SONIC_ORT_ROOT/lib/libonnxruntime.so && -r $SONIC_ORT_ROOT/lib/libonnxruntime_providers_cuda.so ]] || \
        fail 'Missing precompiled CUDA ONNX Runtime.'
    export LD_LIBRARY_PATH="$SONIC_ORT_ROOT/lib:/usr/local/cuda/lib64:$gpu_root/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    provider_deps=$(ldd "$SONIC_ORT_ROOT/lib/libonnxruntime_providers_cuda.so") || fail 'Cannot inspect CUDA provider.'
    [[ $provider_deps != *'not found'* ]] || fail "Unresolved CUDA provider dependencies: $provider_deps"
    printf '%s\n' 'GPU build: using verified precompiled ARM64 ONNX Runtime 1.23.0; no ORT source build.'
fi

"$ROOT/tools/install-python.sh" "${install_args[@]}" pc2
if [[ $route != --locomotion ]]; then
    "$ROOT/bin/sonic" models
fi
if [[ $route != --pico-only ]]; then
    profile=cpu
    if [[ $SONIC_PC2_BACKEND == gpu ]]; then profile=cuda; fi
    "$ROOT/bin/sonic" locomotion assets download --profile "$profile"
    "$ROOT/bin/sonic" locomotion build-native
fi
"$ROOT/runtime/scripts/build.sh" "${build_args[@]}"
if [[ $route != --locomotion ]]; then
    "$ROOT/bin/sonic" preflight --role pc2 --full
fi
if [[ $route != --pico-only ]]; then
    "$ROOT/bin/sonic" locomotion preflight --tracker-provider "$profile"
fi
