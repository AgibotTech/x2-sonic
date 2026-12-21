#!/usr/bin/env bash
set -euo pipefail

BASE_IMAGE=${BASE_IMAGE:-localhost/agi/aimdk-dev:dev}
IMAGE=${IMAGE:-localhost/sonic-x2:pc2}
HERE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)

fail() {
    printf 'SONIC image: %s\n' "$*" >&2
    exit 1
}

apt_mirror=
if (( $# > 1 )); then fail 'Expected at most one argument. Use --help.'; fi
case ${1:-} in
    -h|--help)
        printf 'Usage: [BASE_IMAGE=local-base] [IMAGE=local-output] %s [-cn|--cn]\n' "$0"
        exit 0
        ;;
    -cn|--cn) apt_mirror=https://mirrors.tuna.tsinghua.edu.cn/ubuntu-ports ;;
    '') ;;
    *) fail "Unexpected argument: $1. Use --help." ;;
esac

[[ $(uname -m) == aarch64 ]] || fail 'Build this image on the ARM64 PC2 host.'
command -v podman >/dev/null || fail 'Podman is required on the PC2 host.'
[[ $BASE_IMAGE != "$IMAGE" ]] || fail 'BASE_IMAGE and IMAGE must have different names.'
base_info=$(podman image inspect --format '{{.Id}} {{.Architecture}}' "$BASE_IMAGE") || \
    fail "Cannot inspect local base image $BASE_IMAGE. List local images with 'podman images' and set BASE_IMAGE to the installed ARM64 base tag."
read -r base_id arch <<< "$base_info"
base_id=${base_id#sha256:}
[[ $base_id =~ ^[a-f0-9]{64}$ ]] || fail "Invalid image ID for $BASE_IMAGE."
[[ $arch == arm64 ]] || fail "Local base image $BASE_IMAGE has architecture $arch, expected arm64."

containerfile=$HERE/Containerfile
label=org.agi.sonic.build-inputs
file_hash=$(sha256sum < "$containerfile")
fingerprint=$(printf '%s\0' v1 "$base_id" "${file_hash%% *}" "$apt_mirror" | sha256sum)
fingerprint=${fingerprint%% *}

# If future instructions consume build-context files, let Podman check those
# inputs rather than using the Containerfile-only shortcut.
context_free=true
if grep -Eiq '^[[:space:]]*(COPY|ADD|ONBUILD)[[:space:]]|--mount([[:space:]]|=)' "$containerfile"; then
    context_free=false
fi

if podman image exists "$IMAGE"; then
    image_info=$(podman image inspect --format \
        '{{.Id}} {{.Architecture}} {{index .Labels "org.agi.sonic.build-inputs"}}' "$IMAGE") || \
        fail "Cannot inspect existing image $IMAGE."
    read -r image_id image_arch image_fingerprint <<< "$image_info"
    if $context_free && [[ ${image_id#sha256:} != "$base_id" && $image_arch == arm64 && $image_fingerprint == "$fingerprint" ]]; then
        printf 'SONIC image: Reusing %s; build inputs are unchanged.\n' "$IMAGE"
        exit 0
    fi
    printf 'SONIC image: Checking layers for %s; build inputs differ, require context checks, or are unrecorded.\n' "$IMAGE"
else
    status=$?
    (( status == 1 )) || fail "Cannot check for image $IMAGE (Podman exit $status)."
    printf 'SONIC image: %s is missing; building with layer caching.\n' "$IMAGE"
fi

exec podman build --layers=true --pull=never --arch arm64 \
    --build-arg "BASE_IMAGE=$BASE_IMAGE" --build-arg "UBUNTU_PORTS_MIRROR=$apt_mirror" \
    --label "$label=$fingerprint" -t "$IMAGE" -f "$containerfile" "$HERE"
