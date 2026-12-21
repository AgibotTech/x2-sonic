#!/usr/bin/env bash
set -euo pipefail

ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)
ROS=/opt/ros/humble
arch=$(uname -m)
build_dir="$ROOT/.build/$arch"
aimdk_prefix="$build_dir/aimdk_msgs"
ws="$build_dir/ws"
python="$ROOT/.venv/bin/python3"
controller=agi_x2_deploy_onnx_ref
if [[ $arch == aarch64 && ${SONIC_PC2_BACKEND:-gpu} == cpu ]]; then
    build_dir="$ROOT/.build/$arch-cpu"
    aimdk_prefix="$build_dir/aimdk_msgs"
    ws="$build_dir/ws"
    python="$ROOT/.deps/venv-pc2-cpu/bin/python3"
fi

fail() {
    printf 'SONIC build: %s\n' "$*" >&2
    exit 1
}

usage() {
    printf 'Usage: %s [--cuda-graph] [--jobs N]\n' "$0"
}

cd -- "$ROOT"
jobs=
cuda_graph=OFF
while (($#)); do
    case "$1" in
        --cuda-graph) cuda_graph=ON; shift ;;
        --jobs)
            [[ ${2:-} =~ ^[1-9][0-9]*$ ]] || fail '--jobs requires a positive integer.'
            jobs=$2
            shift 2
            ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; fail "Unknown option: $1" ;;
    esac
done

if [[ $arch == aarch64 && ${SONIC_PC2_BACKEND:-gpu} == cpu && $cuda_graph == ON ]]; then
    fail 'CPU mode cannot enable CUDA Graph.'
fi

if [[ -z $jobs ]]; then
    jobs=$(nproc)
    # Leave approximately 2 GiB per compiler job. Respect cgroup v2 limits on PC2.
    memory_kib=$(awk '/^MemAvailable:/ {print $2}' /proc/meminfo)
    cgroup_path=$(awk -F: '$1 == "0" {print $3}' /proc/self/cgroup)
    if [[ -r /sys/fs/cgroup$cgroup_path/memory.max && -r /sys/fs/cgroup$cgroup_path/memory.current ]]; then
        read -r memory_max < "/sys/fs/cgroup$cgroup_path/memory.max"
        read -r memory_current < "/sys/fs/cgroup$cgroup_path/memory.current"
        if [[ $memory_max =~ ^[0-9]+$ && $memory_current =~ ^[0-9]+$ ]]; then
            remaining_kib=$(( (memory_max - memory_current) / 1024 ))
            if (( remaining_kib < memory_kib )); then
                memory_kib=$remaining_kib
            fi
        fi
    fi
    memory_jobs=$(( memory_kib / 2097152 ))
    if (( memory_jobs < 1 )); then memory_jobs=1; fi
    if (( jobs > memory_jobs )); then jobs=$memory_jobs; fi
fi

[[ -r $ROS/setup.bash ]] || fail "Missing $ROS/setup.bash. Install ROS 2 Humble development packages on the PC or mount host /opt/ros read-only in the PC2 container."
[[ -x $python ]] || fail "Missing $python. Run the operator installer on the PC or prepare Python dependencies with the PC2 container build entry point."
# ROS/colcon setup hooks can read unset shell variables.
set +u
source "$ROS/setup.bash"
set -u
for tool in cmake colcon c++; do
    command -v "$tool" >/dev/null || fail "Missing $tool. Install build-essential, cmake and python3-colcon-common-extensions in this build environment."
done
"$python" -c 'import sys; sys.exit(sys.version_info[:2] != (3, 10))' || fail "ROS Humble requires Python 3.10 here. Recreate its virtual environment with Python 3.10."
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
if ! "$python" -c 'import ament_package, catkin_pkg, em, numpy; assert hasattr(em, "BUFFERED_OPT"), "ROS Humble requires Empy 3.x"'; then
    fail "Python build modules are missing or incompatible in $python. Prepare the ROS-compatible venv with ament_package, catkin_pkg, Empy 3.x and NumPy."
fi

if [[ $arch == aarch64 && ${SONIC_PC2_BACKEND:-gpu} == cpu ]]; then
    ort_root=${SONIC_CPU_ORT_ROOT:-$ROOT/.deps/onnxruntime-cpu/784dbef93b40196aa668d29d78294a81c0d21361d36530b817bb24d87e8730e8}
elif [[ $arch == aarch64 ]]; then
    ort_root=${SONIC_ORT_ROOT:-$ROOT/.deps/pc2-gpu-runtime-1.0.1/aarch64/onnxruntime}
else
    ort_root=${SONIC_ORT_ROOT:-$ROOT/.deps/onnxruntime}
fi
[[ -d $ort_root ]] || fail "Missing ONNX Runtime C/C++ development prefix: $ort_root. Prepare a native $arch release with headers and lib/libonnxruntime.so, or set SONIC_ORT_ROOT. On PC2 use a build compatible with device JetPack/CUDA."
ort_root=$(cd -- "$ort_root" && pwd -P)
ort_include=
for candidate in "$ort_root/include" "$ort_root/include/onnxruntime" "$ort_root/include/onnxruntime/core/session"; do
    if [[ -r $candidate/onnxruntime_cxx_api.h ]]; then
        ort_include=$candidate
        break
    fi
done
ort_lib="$ort_root/lib/libonnxruntime.so"
[[ -n $ort_include && -r $ort_lib ]] || fail "Incomplete ONNX Runtime C/C++ prefix $ort_root. Expected include/**/onnxruntime_cxx_api.h and lib/libonnxruntime.so. A Python wheel alone does not supply this development prefix."

# Reuse the existing lock verifier before generating ROS interfaces.
"$python" -c 'import sys; sys.path.insert(0, sys.argv[1]); from aimdk import check_sources; check_sources()' "$ROOT/runtime/tools"

# Limit native compiler concurrency and keep colcon from replacing the Make limit.
export CMAKE_BUILD_PARALLEL_LEVEL="$jobs" MAKEFLAGS="-j$jobs"
cmake_args=(
    "-DCMAKE_BUILD_TYPE=Release" "-DBUILD_TESTING=OFF"
    "-DPython3_EXECUTABLE=$python" "-DPYTHON_EXECUTABLE=$python"
)
printf 'Building AimDK messages for %s (%s jobs)\n' "$arch" "$jobs"
colcon --log-base "$build_dir/log/aimdk_msgs" build \
    --paths "$ROOT/runtime/src/aimdk_msgs" --packages-select aimdk_msgs \
    --build-base "$build_dir/aimdk-build" --install-base "$aimdk_prefix" \
    --merge-install --executor sequential --cmake-args "${cmake_args[@]}"

set +u
source "$aimdk_prefix/setup.bash"
set -u
printf 'Building X2 controller for %s (%s jobs)\n' "$arch" "$jobs"
colcon --log-base "$build_dir/log/ws" build \
    --paths "$ROOT/app/gear_sonic_deploy/src/x2/$controller" --packages-select "$controller" \
    --build-base "$ws/build" --install-base "$ws/install" \
    --merge-install --executor sequential --cmake-args "${cmake_args[@]}" \
    "-Daimdk_msgs_DIR=$aimdk_prefix/share/aimdk_msgs/cmake" \
    "-DONNXRUNTIME_ROOT=$ort_root" "-DONNXRUNTIME_INCLUDE_DIR=$ort_include" "-DONNXRUNTIME_LIBRARY=$ort_lib" \
    "-DAGI_X2_OFFLINE_SYNTAX_CHECK=OFF" "-DAGI_X2_ENABLE_CUDA_GRAPH=$cuda_graph"

[[ -r $ws/install/setup.bash && -x $ws/install/lib/$controller/x2_deploy_onnx_ref ]] || \
    fail "Controller build completed without producing the expected setup file and executable in $ws/install. Check $build_dir/log/ws."
printf 'AimDK messages: %s\nX2 controller:   %s\n' "$aimdk_prefix" "$ws/install"
