#!/usr/bin/env bash
set -euo pipefail

ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)

usage() {
    printf 'Usage: %s [--jobs N] [--pico-only | --locomotion]\n' "$0"
}

route=all
build_args=()
while (($#)); do
    case "$1" in
        --pico-only|--locomotion)
            [[ $route == all || $route == "$1" ]] || { printf "%s\n" "--pico-only and --locomotion are mutually exclusive." >&2; exit 2; }
            route=$1; shift ;;
        --jobs)
            [[ ${2:-} =~ ^[1-9][0-9]*$ ]] || { usage >&2; exit 2; }
            build_args+=(--jobs "$2")
            shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done

if [[ $(uname -m) != x86_64 ]]; then
    printf '%s\n' 'This entry point is for the x86_64 operator PC. For PC2, use app/gear_sonic_deploy/container/build.sh.' >&2
    exit 1
fi

cd -- "$ROOT"
if [[ -z ${SONIC_ORT_ROOT:-} ]]; then
    python3 -I "$ROOT/bin/prepare_runtime.py" operator
fi
if [[ $route != --pico-only ]]; then
    "$ROOT/bin/sonic" locomotion assets download --profile cpu
else
    "$ROOT/bin/sonic" locomotion assets download --profile cpu --planner-only
fi
"$ROOT/bin/sonic" locomotion build-native
"$ROOT/runtime/scripts/build.sh" "${build_args[@]}"
if [[ $route != --locomotion ]]; then
    "$ROOT/bin/sonic" preflight --role operator --full
fi
if [[ $route != --pico-only ]]; then
    "$ROOT/bin/sonic" locomotion preflight
fi
