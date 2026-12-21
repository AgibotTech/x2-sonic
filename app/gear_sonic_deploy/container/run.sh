#!/usr/bin/env bash
set -euo pipefail

ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd -P)
workspace=/workspace/sonic-x2
IMAGE=${IMAGE:-localhost/sonic-x2:pc2}
NAME=${NAME:-sonic-pc2}

fail() {
    printf 'SONIC PC2 container: %s\n' "$*" >&2
    exit 1
}

if (( $# > 1 )); then fail 'Expected at most one argument. Use --help.'; fi
recreate=false
case ${1:-} in
    -h|--help)
        printf 'Usage: [IMAGE=local-image] [NAME=sonic-pc2] [SONIC_ORT_ROOT=host-prefix] %s [--recreate]\n' "$0"
        printf '%s\n' 'Enter the container. --recreate replaces a stopped container using the local image.'
        printf '%s\n' 'Optionally set SONIC_DDS_PROFILE to a host Fast DDS XML file.'
        exit 0
        ;;
    --recreate) recreate=true ;;
    '') ;;
    *) fail "Unexpected argument: $1. Use --help." ;;
esac

[[ $(uname -m) == aarch64 ]] || fail 'Run this script on the ARM64 PC2 host.'
command -v podman >/dev/null || fail 'Podman is required on the PC2 host.'
image_info=$(podman image inspect --format '{{.Id}} {{.Architecture}}' "$IMAGE") || \
    fail "Cannot inspect local image $IMAGE. Run build_image.sh with the matching IMAGE value first."
read -r image_id arch <<< "$image_info"
image_id=${image_id#sha256:}
[[ $arch == arm64 ]] || fail "Image $IMAGE has architecture $arch, expected arm64."
[[ -r /opt/ros/humble/setup.bash ]] || fail 'The PC2 host is missing /opt/ros/humble/setup.bash.'

mounts=(
    --volume "$ROOT:$workspace:rw"
    --volume /opt/ros:/opt/ros:ro
)
expected_mounts=("$workspace=$ROOT" /opt/ros=/opt/ros)
backend=${SONIC_PC2_BACKEND:-gpu}
inside_ort="$workspace/.deps/onnxruntime"
if [[ $backend == gpu ]]; then
    inside_ort="$workspace/.deps/pc2-gpu-runtime-1.0.1/aarch64/onnxruntime"
fi
if [[ -n ${SONIC_ORT_ROOT:-} ]]; then
    # Resolve relative overrides against the repository root on both systems.
    host_ort=$SONIC_ORT_ROOT
    if [[ $host_ort != /* ]]; then host_ort="$ROOT/$host_ort"; fi
    host_ort=$(cd -- "$host_ort" && pwd -P) || fail "SONIC_ORT_ROOT does not name a host directory: $SONIC_ORT_ROOT"
    case "$host_ort" in
        "$ROOT"/*) inside_ort="$workspace/${host_ort#"$ROOT"/}" ;;
        *)
            inside_ort=/opt/sonic-onnxruntime
            mounts+=(--volume "$host_ort:$inside_ort:ro")
            expected_mounts+=("$inside_ort=$host_ort")
            ;;
    esac
fi

device_args=()
case "$backend" in
    cpu) ;;
    gpu)
        device_args=(--device nvidia.com/gpu=all --group-add keep-groups)
        # The PC2 Jetson CDI spec does not include the GPU channel/control
        # nodes. Expose both NVIDIA device layouts when present on the host.
        for node in /dev/nvhost-{gpu,ctrl-gpu,as-gpu,tsg-gpu} /dev/nvgpu/igpu0/{channel,ctrl,as,tsg}; do
            if [[ -c $node ]]; then
                [[ -r $node && -w $node ]] || fail "Host user cannot access GPU device $node. Check membership in the video group."
                device_args+=(--device "$node")
            fi
        done
        [[ -r /dev/nvmap && -w /dev/nvmap ]] || fail 'Host user cannot access /dev/nvmap. Check membership in the video group.'
        # CDI exposes GPU devices/driver libs, not the full CUDA toolkit.
        host_cuda=$(realpath /usr/local/cuda) || fail 'Host CUDA toolkit missing.'
        [[ -r $host_cuda/include/cuda_runtime_api.h && -x $host_cuda/bin/nvcc ]] || fail 'Host CUDA runtime development headers missing.'
        mounts+=(--volume "$host_cuda:/usr/local/cuda:ro")
        expected_mounts+=("/usr/local/cuda=$host_cuda")
        # cuDNN 9 loads these companion DSOs dynamically; the old bundle
        # contains the dispatcher only. Mount the matching host files.
        for lib in /usr/lib/aarch64-linux-gnu/libcudnn*.so.9; do
            [[ -r $lib ]] || fail 'Host cuDNN 9 runtime missing.'
            src=$(realpath "$lib")
            mounts+=(--volume "$src:$lib:ro")
            expected_mounts+=("$lib=$src")
        done
        ;;
    *) fail 'SONIC_PC2_BACKEND must be cpu or gpu.' ;;
esac
env_args=(
    --env "SONIC_PC2_BACKEND=$backend"
    --env "SONIC_ORT_ROOT=$inside_ort"
    --env "LD_LIBRARY_PATH=$inside_ort/lib:/usr/local/cuda/lib64:/usr/lib/aarch64-linux-gnu/tegra"
)
dds_profile=${SONIC_DDS_PROFILE:-$HOME/.aima/env/super_client.xml}
if [[ -r $dds_profile && -f $dds_profile ]]; then
    dds_profile=$(realpath -- "$dds_profile")
    mounts+=(--volume "$dds_profile:/etc/sonic-fastdds.xml:ro")
    expected_mounts+=("/etc/sonic-fastdds.xml=$dds_profile")
    env_args+=(--env FASTRTPS_DEFAULT_PROFILES_FILE=/etc/sonic-fastdds.xml)
elif [[ -n ${SONIC_DDS_PROFILE:-} ]]; then
    fail "Cannot read the Fast DDS profile: $SONIC_DDS_PROFILE"
fi

if podman container exists "$NAME"; then
    info=$(podman container inspect --format '{{.Id}} {{.Image}} {{.State.Status}}' "$NAME") || \
        fail "Cannot inspect container $NAME."
    read -r container_id container_image state <<< "$info"
    switch_hint="Exit the old shell, confirm no build or teleoperation is running, stop $NAME if needed, then run '$0 --recreate'."
    if $recreate; then
        case $state in
            configured|created|exited|stopped) ;;
            *) fail "Container $NAME is $state; refusing to replace it. $switch_hint" ;;
        esac
        # Do not force removal: Podman must refuse if the container was started in the meantime.
        podman rm "$container_id" || fail "Cannot remove stopped container $NAME."
    else
        [[ ${container_image#sha256:} == "$image_id" ]] || \
            fail "Container $NAME uses image $container_image, but $IMAGE points to $image_id. $switch_hint"
        actual_mounts=$(podman container inspect --format '{{range .Mounts}}{{printf "%s=%s\n" .Destination .Source}}{{end}}' "$container_id") || \
            fail "Cannot inspect mounts for $NAME."
        actual_env=$(podman container inspect --format '{{range .Config.Env}}{{println .}}{{end}}' "$container_id") || \
            fail "Cannot inspect environment for $NAME."
        if [[ $(sort <<< "$actual_mounts") != "$(printf '%s\n' "${expected_mounts[@]}" | sort)" ]] ||
            ! grep -Fxq -- "SONIC_ORT_ROOT=$inside_ort" <<< "$actual_env" ||
            ! grep -Fxq -- "SONIC_PC2_BACKEND=$backend" <<< "$actual_env"; then
            fail "Container $NAME has different mounts or backend configuration. $switch_hint"
        fi
        case $state in
            running) ;;
            configured|created|exited|stopped) podman start "$container_id" ;;
            *) fail "Container $NAME is $state; inspect it before retrying." ;;
        esac
        exec podman exec -it "$container_id" bash
    fi
else
    status=$?
    (( status == 1 )) || fail "Podman could not check container $NAME (exit $status). Check 'podman info'."
fi

# The base image may define its own entrypoint. Keep this development container
# idle until a user explicitly opens a shell or runs a command.
if ! container_id=$(podman run --detach --name "$NAME" --pull=never --arch arm64 \
    --network=host --ipc=host --cap-add=NET_RAW "${device_args[@]}" \
    "${mounts[@]}" "${env_args[@]}" \
    --workdir "$workspace" --entrypoint /usr/bin/sleep "$image_id" infinity); then
    fail "Podman could not start $NAME. Check the error above. For unresolved NVIDIA devices, verify the host CDI configuration with 'nvidia-ctk cdi list'; inspect any existing $NAME container before retrying."
fi
exec podman exec -it "$container_id" bash
