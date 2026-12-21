#!/usr/bin/env python3
"""Explicit offline native IK build; no ROS, controller, model inference or JIT."""
from __future__ import annotations

import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--development", action="store_true",
                        help="Build from this source checkout instead of verifying a generated bundle manifest")
    parser.add_argument("--output-dir", type=Path, help="Native artifact cache (default: .cache/sonic_retarget_native)")
    args = parser.parse_args()
    sys.path.insert(0, str(ROOT / "tools"))
    from x2_retarget_native import build_native
    try:
        result = build_native(args.output_dir, development=args.development, root=ROOT)
    except (OSError, ValueError, RuntimeError) as exc:
        parser.exit(1, f"Native retarget build failed: {exc}\n")
    print("Native retarget library built and verified. No ROS or robot commands were issued.")
    print("Library: " + result["library_path"])
    print("Metadata: " + result["metadata_path"])


if __name__ == "__main__":
    main()
