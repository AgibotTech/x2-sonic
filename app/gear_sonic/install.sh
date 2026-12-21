#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
args=()
route=all
while (($#)); do
    case "$1" in
        -h|--help) printf '%s\n' '用法：./app/gear_sonic/install.sh [-cn] [--pico-only | --locomotion]'; exit 0 ;;
        -cn|--cn)
            apt_mirror=https://mirrors.tuna.tsinghua.edu.cn/ubuntu
            export SONIC_HF_MIRROR=${SONIC_HF_MIRROR:-https://hf-mirror.com}
            args=(-cn) ;;
        --pico-only|--locomotion)
            [[ $route == all || $route == "$1" ]] || { printf "%s\n" "--pico-only and --locomotion are mutually exclusive." >&2; exit 2; }
            route=$1 ;;
        *) printf '%s\n' '未知参数，见 --help。' >&2; exit 2 ;;
    esac
    shift
done

source /etc/os-release
if [[ $ID != ubuntu || $VERSION_ID != 22.04 || $(uname -m) != x86_64 ]]; then
    printf '%s\n' '操作端需要 Ubuntu 22.04 x86_64。' >&2
    exit 1
fi
# Jammy's libzmq3-dev includes zmq.hpp. Colcon comes from ROS 2 ros-dev-tools.
# Let the ROS source resolve catkin_pkg with ros-dev-tools to avoid file conflicts.
packages=(python3.10 python3.10-venv python3-dev python3-empy
    build-essential cmake libzmq3-dev nlohmann-json3-dev ca-certificates curl openssh-client rsync
    libgl1 libgl1-mesa-dri libegl1 libegl-mesa0 libglfw3 libosmesa6 alsa-utils iproute2 psmisc)
fail() { printf '安装失败：%s\n' "$*" >&2; exit 1; }
installed() { [[ $(dpkg-query -W -f='${Status}' "$1" 2>/dev/null) == 'install ok installed' ]]; }

# Keep temporary APT inputs outside the repository and readable by _apt.
apt_tmp=$(mktemp -d)
chmod 755 "$apt_tmp"
stage=
trap 'rm -rf -- "$apt_tmp"; if [[ -n $stage ]]; then rm -rf -- "$stage"; fi' EXIT
admin=()
if (( EUID != 0 )); then admin=(sudo); fi
apt=("${admin[@]}" apt-get)
if [[ -n ${apt_mirror:-} ]]; then
    mkdir "$apt_tmp/sources.d"
    for suite in jammy jammy-updates jammy-security; do
        printf 'deb %s %s main universe restricted multiverse\n' "$apt_mirror" "$suite"
    done > "$apt_tmp/ubuntu.list"
    apt+=(-o "Dir::Etc::sourcelist=$apt_tmp/ubuntu.list" -o "Dir::Etc::sourceparts=$apt_tmp/sources.d" -o 'APT::Get::List-Cleanup=0')
fi

apt_install() {
    local pkg
    local missing=()
    for pkg in "$@"; do
        if ! installed "$pkg"; then missing+=("$pkg"); fi
    done
    if (( ${#missing[@]} )); then
        printf '安装缺少的软件包：%s\n' "${missing[*]}"
        "${apt[@]}" update || fail 'APT 索引更新失败，请检查上方软件源报错。'
        "${apt[@]}" install -y --no-install-recommends "${missing[@]}" || fail 'APT 软件包安装失败。'
    fi
}

download() {
    local url=$1 sha=$2 dest=$3
    printf '下载 %s\n' "${url##*/}"
    curl --fail --location --retry 3 --connect-timeout 15 --max-time 600 \
        --proto '=https' --proto-redir '=https' --output "$dest" "$url" || fail "无法下载 $url"
    printf '%s  %s\n' "$sha" "$dest" | sha256sum --check --status || fail "SHA-256 校验失败：${url##*/}"
}

apt_install "${packages[@]}"
if ! { installed ros-humble-ros-base && installed ros-humble-rosidl-default-generators && installed ros-dev-tools; }; then
    ros_source=/etc/apt/sources.list.d/ros2.sources
    if [[ ! -r $ros_source ]]; then
        download https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.jammy_all.deb \
            110b9a462d55252decb8b7c816f61c2ba0d9890ce5fb93ac504e97cae5860d76 "$apt_tmp/ros2-apt-source.deb"
        "${admin[@]}" dpkg -i "$apt_tmp/ros2-apt-source.deb" || fail '无法配置 ROS 2 官方软件源。'
    fi
    if [[ -n ${apt_mirror:-} ]]; then
        cp -- "$ros_source" "$apt_tmp/sources.d/ros2.sources"
    fi
    apt_install ros-humble-ros-base ros-humble-rosidl-default-generators ros-dev-tools
fi
[[ -r /opt/ros/humble/setup.bash ]] && command -v colcon >/dev/null || fail '缺少 ROS 2 Humble 或 colcon。'

# Stage downloads on the same filesystem as their final destinations.
mkdir -p "$ROOT/.deps"
stage=$(mktemp -d "$ROOT/.deps/.install.XXXXXXXX")
ort_root=${SONIC_ORT_ROOT:-$ROOT/.deps/onnxruntime}
ort_ready() {
    [[ -r $1/lib/libonnxruntime.so ]] &&
        [[ -r $1/include/onnxruntime_cxx_api.h || -r $1/include/onnxruntime/onnxruntime_cxx_api.h ||
            -r $1/include/onnxruntime/core/session/onnxruntime_cxx_api.h ]]
}
if ! ort_ready "$ort_root"; then
    [[ -z ${SONIC_ORT_ROOT:-} ]] || fail "ONNX Runtime C++ 开发目录不完整：$ort_root"
    [[ ! -e $ort_root && ! -L $ort_root ]] || fail "ONNX Runtime 目录不完整：$ort_root。请移走后重试。"
    python3 -I "$ROOT/bin/prepare_runtime.py" operator
fi

pico_dir=$ROOT/.deps/pc_service
pico_service=${SONIC_PICO_SERVICE:-$pico_dir/RoboticsServiceProcess}
if [[ $route != --locomotion ]] && [[ ! -f $pico_service || ! -x $pico_service ]]; then
    [[ -z ${SONIC_PICO_SERVICE:-} ]] || fail "Pico 接收服务不可执行：$pico_service"
    [[ ! -e $pico_dir && ! -L $pico_dir ]] || fail "Pico 接收服务目录不完整：$pico_dir。请移走后重试。"
    download https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases/download/v1.0.0/XRoboToolkit_PC_Service_1.0.0_ubuntu_22.04_amd64.deb \
        61961067eb4b41f81ed7cae35f4690dbb0ddfefb329a12b24e0b90ebc46ada91 "$stage/pico.deb"
    dpkg-deb -x "$stage/pico.deb" "$stage/pico"
    pico_payload=$stage/pico/opt/apps/roboticsservice
    [[ -f $pico_payload/RoboticsServiceProcess && -x $pico_payload/RoboticsServiceProcess ]] || fail 'Pico 官方安装包缺少接收服务。'
    mv -T -- "$pico_payload" "$pico_dir"
fi

"$ROOT/tools/install-python.sh" "${args[@]}" operator
if [[ $route != --locomotion ]]; then
    "$ROOT/bin/sonic" prepare-assets
fi
if [[ $route != --pico-only ]]; then
    "$ROOT/bin/sonic" locomotion assets download --profile cpu
fi
next_build=(./tools/build-pc.sh)
if [[ $route != all ]]; then
    next_build+=("$route")
fi
printf '安装与资源准备完成。下一步：%s。\n' "${next_build[*]}"
