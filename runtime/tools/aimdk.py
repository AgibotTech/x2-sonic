#!/usr/bin/env python3
"""Verify or restore the locked SONIC interfaces and Planner extensions."""

import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "src/aimdk_msgs"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_lock():
    lock = json.loads((ROOT / "AIMDK_MSGS.lock.json").read_text())
    if lock["schema_version"] != 2:
        raise ValueError("Unsupported interface lock schema")
    for entry in lock["interfaces"].values():
        if "source" in entry and entry["source"] not in lock["extensions"]:
            raise ValueError(f"Unknown interface source: {entry['source']}")
    return lock


def closure(index, roots):
    selected = set()
    external = set()

    def visit(key):
        if key in selected:
            return
        if key not in index:
            raise ValueError(f"Missing interface dependency: {key}")
        selected.add(key)
        for line in index[key].read_text().splitlines():
            line = line.split("#", 1)[0].strip()
            if not line or line == "---":
                continue
            field_type = line.split()[0].split("[", 1)[0]
            if "/" in field_type:
                package, field_type = field_type.split("/", 1)
                if package != "aimdk_msgs":
                    external.add(package)
                    continue
            if re.fullmatch(r"[A-Z][A-Za-z0-9_]*", field_type):
                visit("msg/" + field_type)

    for key in roots:
        visit(key)
    return selected, external


def check_sources():
    lock = load_lock()
    expected = {entry["path"] for entry in lock["interfaces"].values()}
    actual = {
        str(path.relative_to(SOURCE))
        for kind in ("msg", "srv")
        for path in (SOURCE / kind).glob("*.*")
        if path.suffix in (".msg", ".srv")
    }
    if actual != expected:
        raise ValueError(
            f"Interface subset differs: missing={expected - actual}, extra={actual - expected}"
        )
    index = {}
    for key, entry in lock["interfaces"].items():
        path = SOURCE / entry["path"]
        if digest(path) != entry["sha256"]:
            raise ValueError(f"Locked source hash mismatch: {path}")
        index[key] = path
    selected, external = closure(index, lock["roots"])
    if selected != set(index) or external != set(lock["external_dependencies"]):
        raise ValueError("Interface dependency closure differs from the lock")
    return lock


def git_commit(directory):
    return subprocess.check_output(
        ["git", "-C", str(directory), "rev-parse", "HEAD"], text=True
    ).strip()


def sync_sdk(sdk_root, write=False, locomotion_root=None):
    lock = load_lock()
    sdk_root = sdk_root.resolve()
    if git_commit(sdk_root) != lock["sdk"]["commit"]:
        raise ValueError("SDK checkout does not match the locked dev-v1.2.0 commit")
    interface = sdk_root / lock["sdk"]["interface_path"]
    if git_commit(interface) != lock["interface"]["commit"]:
        raise ValueError("SDK interface submodule does not match the locked commit")
    inputs = []
    for entry in lock["interfaces"].values():
        destination = SOURCE / entry["path"]
        origin = entry.get("source")
        if origin is None:
            source = sdk_root / "src/aimdk_msgs/interface" / entry["upstream_path"]
            hint = "run the SDK's distribute_proto.sh first"
        elif origin == "x2-locomotion":
            source = (
                destination if locomotion_root is None
                else locomotion_root / entry["upstream_path"]
            )
            hint = "provide the locked snapshot via --locomotion-root"
        else:
            raise ValueError(f"Unsupported interface source: {origin}")
        if not source.is_file() or digest(source) != entry["sha256"]:
            raise ValueError(f"Locked definition differs or is missing: {source}; {hint}")
        inputs.append((source, destination))
    if write:
        expected = {destination for _, destination in inputs}
        for kind in ("msg", "srv"):
            for path in (SOURCE / kind).glob("*.*"):
                if path.suffix in (".msg", ".srv") and path not in expected:
                    path.unlink()
        for source, destination in inputs:
            if source.resolve() != destination.resolve():
                destination.parent.mkdir(parents=True, exist_ok=True)
                destination.write_bytes(source.read_bytes())
    check_sources()
    print(
        f"{len(inputs)} locked interfaces OK "
        f"(AimDK {lock['sdk']['ref']} / {lock['interface']['commit'][:12]} and Planner extensions)"
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sdk-root", type=Path, required=True)
    parser.add_argument("--locomotion-root", type=Path, help="x2-locomotion source snapshot")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check", action="store_true")
    mode.add_argument("--write", action="store_true")
    args = parser.parse_args()
    try:
        sync_sdk(args.sdk_root, args.write, args.locomotion_root)
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"ERROR: {error}\n")


if __name__ == "__main__":
    main()
