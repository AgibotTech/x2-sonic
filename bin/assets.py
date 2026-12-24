"""Install locked application resources separately from the lightweight SDK packages."""

import json
from contextlib import contextmanager
import fcntl
import hashlib
import posixpath
import tarfile
import os
from pathlib import Path, PurePosixPath
import shutil
import subprocess
import tempfile

@contextmanager
def payload_lock(role, root):
    """Serialize a role's download, installation, and verification commands."""
    directory = root / ".downloads"
    directory.mkdir(parents=True, exist_ok=True)
    with (directory / (role + ".lock")).open("a") as stream:
        fcntl.flock(stream, fcntl.LOCK_EX)
        yield


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def checked_archive(path, spec):
    path = Path(path).expanduser().resolve()
    if not path.is_file() or path.stat().st_size != spec["archive_size"]:
        raise ValueError(f"Runtime archive is missing or has the wrong size: {path}")
    if sha(path) != spec["archive_sha256"]:
        raise ValueError(f"Runtime archive SHA-256 mismatch: {path}")
    return path


def safe_name(name, arch):
    path = PurePosixPath(name)
    if path.is_absolute() or ".." in path.parts or not path.parts or path.parts[0] != arch:
        raise ValueError(f"Unsafe path in runtime archive: {name}")
    if str(path) != name.rstrip("/"):
        raise ValueError(f"Noncanonical runtime archive path: {name}")
    return str(path)


def unpack_archive(archive, manifest, destination):
    """Extract only locked files, validating links, sizes and modes without extractall."""
    arch = manifest["architecture"]
    files = manifest["files"]
    links = manifest["symlinks"]
    seen = set()
    directories = {arch}
    for name in (*files, *links):
        safe_name(name, arch)
        directories.update(
            str(parent) for parent in PurePosixPath(name).parents if str(parent) != "."
        )
    if set(files).intersection(directories):
        raise ValueError("Runtime manifest uses a file as a directory")
    for name in links:
        if name in files or name in directories:
            raise ValueError(f"Conflicting runtime symlink: {name}")
        target = name
        visited = set()
        while target in links:
            if target in visited or links[target].startswith("/"):
                raise ValueError(f"Unsafe or cyclic runtime symlink: {name}")
            visited.add(target)
            target = posixpath.normpath(posixpath.join(posixpath.dirname(target), links[target]))
            safe_name(target, arch)
        if target not in files:
            raise ValueError(f"Runtime symlink target is not a locked file: {name}")
    with tarfile.open(archive, "r:xz") as stream:
        for member in stream:
            name = safe_name(member.name, arch)
            if name in seen:
                raise ValueError(f"Duplicate runtime archive member: {name}")
            seen.add(name)
            path = destination / name
            if member.isdir():
                if name not in directories:
                    raise ValueError(f"Unlisted runtime archive directory: {name}")
                path.mkdir(parents=True, exist_ok=True)
                continue
            path.parent.mkdir(parents=True, exist_ok=True)
            if member.issym():
                target = posixpath.normpath(
                    posixpath.join(posixpath.dirname(name), member.linkname)
                )
                if (
                    links.get(name) != member.linkname
                    or member.linkname.startswith("/")
                    or not target.startswith(arch + "/")
                    or target not in files
                    and target not in links
                ):
                    raise ValueError(f"Unsafe or unlisted runtime symlink: {name}")
                path.symlink_to(member.linkname)
            elif member.islnk():
                target = safe_name(member.linkname, arch)
                if name not in files or target not in files or target not in seen:
                    raise ValueError(f"Unlisted or forward runtime hardlink: {name}")
                source = destination / target
                if source.is_symlink() or not source.is_file() or files[name] != files[target]:
                    raise ValueError(f"Runtime hardlink content mismatch: {name}")
                os.link(source, path)
            elif member.isfile():
                if name not in files or member.size != files[name]["size"]:
                    raise ValueError(f"Unlisted runtime file or size mismatch: {name}")
                source = stream.extractfile(member)
                if source is None:
                    raise ValueError(f"Missing runtime archive content: {name}")
                with path.open("xb") as output:
                    shutil.copyfileobj(source, output, length=1024 * 1024)
                path.chmod(files[name]["mode"])
            else:
                raise ValueError(f"Unsupported runtime archive member: {name}")
    if not set(files).union(links).issubset(seen):
        raise ValueError("Runtime archive is missing locked files")


def load_assets(root):
    lock = json.loads((root / "ASSETS.lock.json").read_text())
    if lock["schema_version"] != 1:
        raise ValueError("Unsupported application resource lock version")
    manifests = {}
    all_names = set()
    for name, spec in lock["assets"].items():
        if not name or any(char not in "abcdefghijklmnopqrstuvwxyz0123456789-" for char in name):
            raise ValueError("Invalid resource identifier")
        if Path(spec["archive_name"]).name != spec["archive_name"]:
            raise ValueError("Invalid resource download filename")
        manifest = spec["manifest"]
        if manifest["architecture"] != "app" or manifest["symlinks"]:
            raise ValueError("Application resources must be regular files under app/")
        if manifest["version"] != lock["version"]:
            raise ValueError("Resource manifest version differs from the lock")
        for relative in manifest["files"]:
            safe_name(relative, "app")
            if relative in all_names:
                raise ValueError(f"Resource manifests overlap: {relative}")
            all_names.add(relative)
        if spec["kind"] == "file" and len(manifest["files"]) != 1:
            raise ValueError("A raw resource must contain exactly one locked file")
        if spec["kind"] not in ("archive", "file"):
            raise ValueError("Unsupported application resource format")
        manifests[name] = manifest
    return lock, manifests


def selected_assets(root, role, models_only=False):
    lock, manifests = load_assets(root)
    role = "pc2" if role == "soc1" else role
    if role not in ("operator", "pc2"):
        raise ValueError(f"Unknown application role: {role}")
    selected = {
        name: spec
        for name, spec in lock["assets"].items()
        if role in spec["roles"] and (not models_only or spec.get("model", False))
    }
    return lock, selected, manifests


def safe_target(root, relative):
    safe_name(relative, "app")
    path = root / relative
    if path.is_symlink():
        raise ValueError(f"Refusing a symlinked application resource: {relative}")
    for parent in path.parents:
        if parent == root:
            break
        if parent.is_symlink() or parent.exists() and not parent.is_dir():
            raise ValueError(f"Invalid application resource directory: {parent}")
    return path


def verify_manifest(root, manifest):
    for relative, entry in manifest["files"].items():
        path = safe_target(root, relative)
        if (
            not path.is_file()
            or path.stat().st_size != entry["size"]
            or sha(path) != entry["sha256"]
        ):
            raise ValueError(
                f"Application resource missing or hash mismatch: {relative}; rerun install.sh"
            )
    return len(manifest["files"])


def verify_assets(root, role, models_only=False):
    _, specs, manifests = selected_assets(root, role, models_only)
    with payload_lock("application-assets", root):
        count = sum(verify_manifest(root, manifests[name]) for name in specs)
    print(f"Application resources for {role}: {count} files verified", flush=True)
    return count


def fetch_https(name, spec, offline, root):
    cached = root / ".downloads" / name / spec["archive_name"]
    if cached.exists():
        try:
            return checked_archive(cached, spec)
        except ValueError:
            if offline:
                raise
            cached.unlink()
    if offline:
        raise ValueError(f"No cached {name}; run bin/sonic models with network access")
    url = spec["url"]
    mirror = os.environ.get("SONIC_HF_MIRROR")
    if mirror and url.startswith("https://huggingface.co/"):
        url = mirror.rstrip("/") + url.removeprefix("https://huggingface.co")
    if not url.startswith("https://"):
        raise ValueError("Resource URL must use HTTPS")
    curl = shutil.which("curl")
    if curl is None:
        raise ValueError("Downloading model resources requires curl")
    cached.parent.mkdir(parents=True, exist_ok=True)
    partial = cached.with_name(cached.name + ".part")
    if partial.exists() and partial.stat().st_size >= spec["archive_size"]:
        try:
            checked_archive(partial, spec)
        except ValueError:
            partial.unlink()
        else:
            partial.replace(cached)
            return cached
    print(f"Downloading {name}: {spec['archive_size'] / 1024**2:.1f} MiB", flush=True)
    print(f"Source: {url}", flush=True)
    subprocess.run(
        [
            curl,
            "--fail",
            "--location",
            "--proto",
            "=https",
            "--proto-redir",
            "=https",
            "--show-error",
            "--retry",
            "3",
            "--retry-all-errors",
            "--connect-timeout",
            "20",
            "--continue-at",
            "-",
            "--output",
            str(partial),
            url,
        ],
        check=True,
    )
    try:
        checked_archive(partial, spec)
    except ValueError:
        partial.unlink(missing_ok=True)
        raise
    partial.replace(cached)
    return cached


def resource_download(name, spec, lock, root, offline=False, archives=None):
    if spec["transport"] == "local":
        return checked_archive(root / safe_name(spec["path"], "assets"), spec)
    if spec["transport"] == "bundled":
        raise ValueError(f"Bundled resource missing or modified: {name}; restore repository files")
    if archives is not None:
        return checked_archive(archives / spec["archive_name"], spec)
    if spec["transport"] == "https":
        return fetch_https(name, spec, offline, root)
    raise ValueError(f"Unknown resource transport: {spec['transport']}")


def fetch_assets(root, role, output, offline=False, models_only=False):
    lock, specs, manifests = selected_assets(root, role, models_only)
    output.mkdir(parents=True, exist_ok=True)
    with payload_lock("application-assets", root):
        for name, spec in specs.items():
            destination = output / spec["archive_name"]
            if destination.exists():
                checked_archive(destination, spec)
                continue
            downloaded = None
            if spec["kind"] == "file":
                try:
                    verify_manifest(root, manifests[name])
                except ValueError:
                    pass
                else:
                    downloaded = root / next(iter(manifests[name]["files"]))
            if downloaded is None:
                downloaded = resource_download(name, spec, lock, root, offline)
            # A partial export is never presented as a complete offline resource.
            with tempfile.NamedTemporaryFile(dir=output, prefix=".export-", delete=False) as stream:
                temporary = Path(stream.name)
            try:
                shutil.copyfile(downloaded, temporary)
                checked_archive(temporary, spec)
                os.replace(temporary, destination)
            finally:
                temporary.unlink(missing_ok=True)
    print(f"Offline application resources for {role}: {output}", flush=True)


def install_assets(root, role, offline=False, archives=None, models_only=False):
    lock, specs, manifests = selected_assets(root, role, models_only)
    with payload_lock("application-assets", root):
        for name, spec in specs.items():
            manifest = manifests[name]
            try:
                verify_manifest(root, manifest)
            except ValueError:
                pass
            else:
                print(f"Resource {name}: already verified", flush=True)
                continue
            if spec.get('repository_model'):
                raise ValueError('Missing or invalid LFS model: '
                                 + next(iter(manifest['files'])) + '; run git lfs pull')
            downloaded = resource_download(name, spec, lock, root, offline, archives)
            with tempfile.TemporaryDirectory(prefix=".asset-stage-", dir=root) as temporary:
                stage = Path(temporary)
                if spec["kind"] == "archive":
                    unpack_archive(downloaded, manifest, stage)
                else:
                    (relative,) = manifest["files"]
                    destination = stage / relative
                    destination.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copyfile(downloaded, destination)
                    destination.chmod(manifest["files"][relative]["mode"])
                verify_manifest(stage, manifest)
                targets = {relative: safe_target(root, relative) for relative in manifest["files"]}
                saved = []
                replaced = []
                try:
                    for relative, destination in targets.items():
                        destination.parent.mkdir(parents=True, exist_ok=True)
                        if destination.exists():
                            if not destination.is_file():
                                raise ValueError(f"Resource path is not a file: {relative}")
                            backup = stage / "previous" / relative
                            backup.parent.mkdir(parents=True, exist_ok=True)
                            destination.rename(backup)
                            saved.append((destination, backup))
                        os.replace(stage / relative, destination)
                        replaced.append(destination)
                except BaseException:
                    for destination in reversed(replaced):
                        destination.unlink()
                    for destination, backup in reversed(saved):
                        backup.rename(destination)
                    raise
            print(f"Installed resource {name}", flush=True)
