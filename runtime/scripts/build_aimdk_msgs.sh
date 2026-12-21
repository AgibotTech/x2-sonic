#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUTPUT=
JOBS=2
while (($#)); do
    case "$1" in
        --output)
            (($# >= 2)) || { echo "--output requires a path" >&2; exit 2; }
            OUTPUT="$2"; shift 2 ;;
        --jobs)
            (($# >= 2)) || { echo "--jobs requires a count" >&2; exit 2; }
            JOBS="$2"; shift 2 ;;
        -h|--help)
            echo "Usage: $0 --output /absolute/path/to/new-prefix [--jobs 2]"
            echo "Native Ubuntu 22.04 / ROS 2 Humble / Python 3.10 build. Run separately on each architecture."
            exit 0 ;;
        *) echo "Unknown argument: $1" >&2; exit 2 ;;
    esac
done
[[ "$OUTPUT" == /* ]] || { echo "--output must be an absolute path" >&2; exit 2; }
[[ ! -e "$OUTPUT" ]] || { echo "Output already exists; choose a new prefix: $OUTPUT" >&2; exit 2; }
[[ "$JOBS" =~ ^[1-9][0-9]*$ ]] || { echo "--jobs must be positive" >&2; exit 2; }
[[ -f /opt/ros/humble/setup.bash ]] || { echo "ROS 2 Humble development packages are required" >&2; exit 2; }
source /opt/ros/humble/setup.bash
CMAKE="$(command -v cmake)"
PY="${SONIC_BUILD_PYTHON:-/usr/bin/python3.10}"
"$PY" -c 'import sys; assert sys.version_info[:2] == (3, 10), "Python 3.10 required"'
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="/usr/lib/python3/dist-packages:${PYTHONPATH:-}"
"$PY" -c 'import sys; sys.path.insert(0, sys.argv[1]); from aimdk import check_sources; check_sources()' "$ROOT/tools"
BUILD="$(mktemp -d "${TMPDIR:-/tmp}/sonic-aimdk-build.XXXXXXXX")"
echo "Building locked AimDK interfaces in $BUILD"
"$CMAKE" -S "$ROOT/src/aimdk_msgs" -B "$BUILD" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$OUTPUT" \
    -DPython3_EXECUTABLE="$PY" -DPYTHON_EXECUTABLE="$PY" -DBUILD_TESTING=OFF
"$CMAKE" --build "$BUILD" --parallel "$JOBS"
"$CMAKE" --install "$BUILD"
echo "Built prefix: $OUTPUT"
echo "Build log directory: $BUILD"
echo "Use this prefix when regenerating the runtime release and its MANIFEST.json."
