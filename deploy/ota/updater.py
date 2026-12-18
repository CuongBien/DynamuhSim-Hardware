#!/usr/bin/env python3
"""Atomic OTA release manager for DynamuhSim Jetson and ESP32-S3 firmware."""

from __future__ import annotations

import argparse
import contextlib
import dataclasses
import fcntl
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import urllib.error
import urllib.parse
import urllib.request
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterator

DEFAULT_ROOT = Path(os.environ.get("DYNAMUHSIM_OTA_ROOT", "/opt/dynamuhsim"))
DEFAULT_GITHUB_REPO = os.environ.get(
    "DYNAMUHSIM_GITHUB_REPO", "CuongBien/DynamuhSim-Hardware"
)
DEFAULT_ESP_PORT = os.environ.get("DYNAMUHSIM_ESP_PORT", "/dev/dynamuhsim_base")
VERSION_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,63}$")


class OtaError(RuntimeError):
    """Raised when an OTA verification, flash, or activation step fails."""


@dataclasses.dataclass(frozen=True)
class OtaPaths:
    """Canonical /opt/dynamuhsim directory tree paths."""

    root: Path

    @property
    def current(self) -> Path:
        return self.root / "current"

    @property
    def releases(self) -> Path:
        return self.root / "releases"

    @property
    def state_dir(self) -> Path:
        return self.root / "state"

    @property
    def state_file(self) -> Path:
        return self.state_dir / "state.json"

    @property
    def blocked_file(self) -> Path:
        return self.state_dir / "blocked_versions.json"

    @property
    def config_file(self) -> Path:
        return self.state_dir / "updater_config.json"

    @property
    def lock_file(self) -> Path:
        return self.state_dir / "updater.lock"

    @property
    def tmp(self) -> Path:
        return self.root / "tmp"

    @property
    def bin_dir(self) -> Path:
        return self.root / "bin"


@dataclasses.dataclass(frozen=True)
class RemoteRelease:
    """Resolved release metadata from GitHub Releases or HTTP/local manifest."""

    version: str
    tarball_url: str
    sha256: str = ""
    sha256_url: str = ""
    source: str = ""


def utc_now_iso() -> str:
    return datetime.now(timezone.utc).replace(microsecond=0).isoformat()


def validate_version(version: str) -> str:
    if not version or not VERSION_RE.match(version) or version in (".", ".."):
        raise OtaError(f"Invalid release version identifier: {version!r}")
    return version


def ensure_layout(paths: OtaPaths) -> None:
    """Create standard /opt/dynamuhsim directories and default state files."""
    for directory in (paths.root, paths.releases, paths.state_dir, paths.tmp, paths.bin_dir):
        directory.mkdir(parents=True, exist_ok=True)
    if not paths.state_file.exists():
        write_json_atomic(
            paths.state_file,
            {
                "current_version": None,
                "previous_version": None,
                "firmware_sha256": None,
                "status": "uninitialized",
                "last_check_at": None,
                "last_update_at": None,
                "last_error": None,
            },
        )
    if not paths.blocked_file.exists():
        write_json_atomic(paths.blocked_file, {"blocked": {}})


@contextlib.contextmanager
def acquire_lock(lock_file: Path) -> Iterator[None]:
    """Serialize updater runs on the Jetson."""
    lock_file.parent.mkdir(parents=True, exist_ok=True)
    with open(lock_file, "w", encoding="utf-8") as handle:
        try:
            fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise OtaError("Another updater process is currently running") from exc
        try:
            yield
        finally:
            fcntl.flock(handle.fileno(), fcntl.LOCK_UN)


def read_json(path: Path, default: dict[str, Any] | None = None) -> dict[str, Any]:
    if not path.exists():
        return {} if default is None else dict(default)
    with open(path, "r", encoding="utf-8") as handle:
        data = json.load(handle)
    if not isinstance(data, dict):
        raise OtaError(f"Expected JSON object in {path}")
    return data


def write_json_atomic(path: Path, data: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=f".{path.name}.", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            json.dump(data, handle, indent=2, sort_keys=False)
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp_name, path)
    except BaseException:
        with contextlib.suppress(OSError):
            os.unlink(tmp_name)
        raise


def atomic_symlink_swap(link_path: Path, target: Path) -> None:
    """Atomically switch `link_path` symlink to point to `target`."""
    tmp_link = link_path.parent / f".{link_path.name}.next.{os.getpid()}"
    with contextlib.suppress(OSError):
        os.unlink(tmp_link)
    os.symlink(str(target), str(tmp_link))
    try:
        os.replace(tmp_link, link_path)
    except BaseException:
        with contextlib.suppress(OSError):
            os.unlink(tmp_link)
        raise


def compute_sha256(file_path: Path) -> str:
    digest = hashlib.sha256()
    with open(file_path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest().lower()


def parse_sha256_text(text: str) -> str:
    match = re.search(r"\b([a-fA-F0-9]{64})\b", text.strip())
    if not match:
        raise OtaError(f"Could not parse SHA-256 checksum from: {text!r}")
    return match.group(1).lower()


def _http_headers(token: str | None = None) -> dict[str, str]:
    headers = {
        "User-Agent": "dynamuhsim-ota-updater/1.0",
        "Accept": "application/vnd.github+json",
    }
    if token:
        headers["Authorization"] = f"Bearer {token}"
    return headers


def fetch_bytes(url: str, token: str | None = None, timeout_s: float = 30.0) -> bytes:
    parsed = urllib.parse.urlparse(url)
    if parsed.scheme in ("", "file"):
        local_path = Path(urllib.parse.unquote(parsed.path) if parsed.scheme == "file" else url)
        return local_path.read_bytes()
    req = urllib.request.Request(url, headers=_http_headers(token))
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            return resp.read()
    except urllib.error.URLError as exc:
        raise OtaError(f"Failed to fetch {url}: {exc}") from exc


def download_file(
    url: str, dest_path: Path, token: str | None = None, timeout_s: float = 300.0
) -> Path:
    dest_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = dest_path.with_name(f".{dest_path.name}.part.{os.getpid()}")
    parsed = urllib.parse.urlparse(url)
    try:
        if parsed.scheme in ("", "file"):
            src_path = Path(urllib.parse.unquote(parsed.path) if parsed.scheme == "file" else url)
            shutil.copyfile(src_path, tmp_path)
        else:
            req = urllib.request.Request(url, headers={"User-Agent": "dynamuhsim-ota-updater/1.0"})
            if token:
                req.add_header("Authorization", f"Bearer {token}")
            with urllib.request.urlopen(req, timeout=timeout_s) as resp, open(tmp_path, "wb") as out:
                shutil.copyfileobj(resp, out, length=1024 * 1024)
        os.replace(tmp_path, dest_path)
    except (OSError, urllib.error.URLError) as exc:
        with contextlib.suppress(OSError):
            os.unlink(tmp_path)
        raise OtaError(f"Download failed for {url}: {exc}") from exc
    return dest_path


def resolve_remote_release(
    manifest_url: str | None = None,
    github_repo: str = DEFAULT_GITHUB_REPO,
    token: str | None = None,
) -> RemoteRelease:
    """Resolve the latest available release from direct manifest URL or GitHub Releases."""
    if manifest_url:
        raw = json.loads(fetch_bytes(manifest_url, token=token).decode("utf-8"))
        version = validate_version(str(raw["version"]))
        tarball_url = str(raw["tarball_url"])
        sha256 = str(raw.get("sha256", "")).lower()
        sha256_url = str(raw.get("sha256_url", ""))
        if not sha256 and sha256_url:
            sha256 = parse_sha256_text(fetch_bytes(sha256_url, token=token).decode("utf-8"))
        if not sha256:
            raise OtaError(f"Remote manifest {manifest_url} missing sha256 / sha256_url")
        return RemoteRelease(
            version=version,
            tarball_url=tarball_url,
            sha256=sha256,
            sha256_url=sha256_url,
            source=manifest_url,
        )

    api_url = f"https://api.github.com/repos/{github_repo}/releases/latest"
    release_data = json.loads(fetch_bytes(api_url, token=token).decode("utf-8"))
    tag = validate_version(str(release_data["tag_name"]))
    assets = {asset["name"]: asset for asset in release_data.get("assets", [])}

    if "release-manifest.json" in assets:
        manifest_bytes = fetch_bytes(
            assets["release-manifest.json"]["browser_download_url"], token=token
        )
        manifest = json.loads(manifest_bytes.decode("utf-8"))
        version = validate_version(str(manifest.get("version", tag)))
        tarball_url = str(manifest["tarball_url"])
        sha256 = str(manifest.get("sha256", "")).lower()
        if not sha256 and manifest.get("sha256_url"):
            sha256 = parse_sha256_text(
                fetch_bytes(str(manifest["sha256_url"]), token=token).decode("utf-8")
            )
        if not sha256:
            raise OtaError("GitHub release-manifest.json missing sha256")
        return RemoteRelease(
            version=version, tarball_url=tarball_url, sha256=sha256, source=api_url
        )

    tar_asset = next(
        (asset for name, asset in assets.items() if name.endswith(".tar.gz")), None
    )
    if tar_asset is None:
        raise OtaError(f"No .tar.gz asset found in GitHub release {tag}")
    sha_asset = assets.get(f"{tar_asset['name']}.sha256") or assets.get("SHA256SUMS")
    if sha_asset is None:
        raise OtaError(f"No .sha256 asset found for {tar_asset['name']}")
    sha256 = parse_sha256_text(
        fetch_bytes(sha_asset["browser_download_url"], token=token).decode("utf-8")
    )
    return RemoteRelease(
        version=tag,
        tarball_url=str(tar_asset["browser_download_url"]),
        sha256=sha256,
        source=api_url,
    )


def _is_within(base: Path, target: Path) -> bool:
    try:
        target.resolve().relative_to(base.resolve())
        return True
    except ValueError:
        return False


def safe_extract_tar(tarball: Path, extract_dir: Path) -> Path:
    """Safely extract release archive and return the directory containing manifest.json."""
    if extract_dir.exists():
        shutil.rmtree(extract_dir)
    extract_dir.mkdir(parents=True, exist_ok=True)
    extract_resolved = extract_dir.resolve()

    with tarfile.open(tarball, "r:gz") as tf:
        members = tf.getmembers()
        for member in members:
            member_path = Path(member.name)
            if member_path.is_absolute() or ".." in member_path.parts:
                raise OtaError(f"Unsafe tar member path: {member.name}")
            if member.issym() or member.islnk():
                link_target = Path(member.linkname)
                if link_target.is_absolute():
                    raise OtaError(f"Unsafe absolute symlink in tar: {member.name} -> {member.linkname}")
                resolved_target = (extract_resolved / member_path.parent / link_target).resolve()
                if resolved_target != extract_resolved and not _is_within(extract_resolved, resolved_target):
                    raise OtaError(f"Tar symlink escapes extract dir: {member.name} -> {member.linkname}")
            elif not (member.isdir() or member.isreg()):
                raise OtaError(f"Unsupported tar entry type for {member.name}")

        for member in members:
            target_path = extract_dir / member.name
            if member.isdir():
                target_path.mkdir(parents=True, exist_ok=True)
            elif member.issym():
                target_path.parent.mkdir(parents=True, exist_ok=True)
                if target_path.exists() or target_path.is_symlink():
                    target_path.unlink()
                os.symlink(member.linkname, target_path)
            elif member.islnk():
                src = extract_dir / member.linkname
                target_path.parent.mkdir(parents=True, exist_ok=True)
                os.link(src, target_path)
            elif member.isreg():
                target_path.parent.mkdir(parents=True, exist_ok=True)
                extracted = tf.extractfile(member)
                if extracted is None:
                    raise OtaError(f"Failed to read regular tar member: {member.name}")
                with extracted, open(target_path, "wb") as out:
                    shutil.copyfileobj(extracted, out)
                os.chmod(target_path, member.mode & 0o777)

    if (extract_dir / "manifest.json").is_file():
        return extract_dir
    subdirs = [p for p in extract_dir.iterdir() if p.is_dir() and not p.name.startswith(".")]
    if len(subdirs) == 1 and (subdirs[0] / "manifest.json").is_file():
        return subdirs[0]
    raise OtaError("Release archive does not contain manifest.json at root or single subdirectory")


def validate_release_dir(release_dir: Path, expected_version: str | None = None) -> dict[str, Any]:
    """Verify release layout, manifest fields, and internal firmware SHA-256."""
    manifest_path = release_dir / "manifest.json"
    if not manifest_path.is_file():
        raise OtaError(f"Missing manifest.json in {release_dir}")
    manifest = read_json(manifest_path)
    version = validate_version(str(manifest.get("version", "")))
    if expected_version and version != expected_version:
        raise OtaError(f"Manifest version {version!r} does not match expected {expected_version!r}")

    required_files = [
        release_dir / "ros2_ws" / "install" / "local_setup.bash",
        release_dir / "scripts" / "start_robot.sh",
        release_dir / "scripts" / "healthcheck.sh",
    ]
    for req_file in required_files:
        if not req_file.is_file():
            raise OtaError(f"Incomplete release: missing {req_file.relative_to(release_dir)}")

    fw = manifest.get("firmware") or {}
    if fw:
        fw_dir = release_dir / "firmware"
        fw_bin = fw_dir / str(fw.get("binary", "firmware.bin"))
        if not fw_bin.is_file():
            raise OtaError(f"Missing firmware binary: {fw_bin}")
        expected_fw_sha = str(fw.get("sha256", "")).lower()
        if not expected_fw_sha:
            raise OtaError("Release manifest firmware entry is missing sha256")
        actual_fw_sha = compute_sha256(fw_bin)
        if actual_fw_sha != expected_fw_sha:
            raise OtaError(
                f"Firmware SHA-256 mismatch: expected {expected_fw_sha}, got {actual_fw_sha}"
            )
    return manifest


def _run_cmd(
    cmd: list[str] | str, *, shell: bool = False, timeout: float = 120.0, env: dict[str, str] | None = None
) -> subprocess.CompletedProcess[str]:
    merged_env = os.environ.copy()
    if env:
        merged_env.update(env)
    return subprocess.run(
        cmd,
        shell=shell,
        text=True,
        capture_output=True,
        timeout=timeout,
        env=merged_env,
        check=False,
    )


def _check_robot_idle(paths: OtaPaths, force: bool) -> None:
    if force:
        return
    if not paths.current.exists():
        return
    hc = paths.current / "scripts" / "healthcheck.sh"
    if not hc.is_file():
        return
    res = _run_cmd(["bash", str(hc), "--idle-only"], timeout=15.0)
    if res.returncode != 0:
        msg = (res.stderr or res.stdout or "").strip() or "robot is busy/moving"
        raise OtaError(f"Deferring OTA update because robot is not idle: {msg}")


def _stop_robot(paths: OtaPaths, stop_cmd: str | None) -> None:
    if stop_cmd:
        res = _run_cmd(stop_cmd, shell=True, timeout=30.0)
        if res.returncode != 0:
            raise OtaError(f"Stop command failed: {res.stderr.strip() or res.stdout.strip()}")
        return
    if paths.current.exists():
        stop_script = paths.current / "scripts" / "stop_robot.sh"
        if stop_script.is_file():
            res = _run_cmd(["bash", str(stop_script)], timeout=30.0)
            if res.returncode != 0:
                raise OtaError(f"stop_robot.sh failed: {res.stderr.strip()}")


def _start_robot(paths: OtaPaths, start_cmd: str | None) -> None:
    if not start_cmd:
        return
    res = _run_cmd(start_cmd, shell=True, timeout=45.0)
    if res.returncode != 0:
        raise OtaError(f"Start command failed: {res.stderr.strip() or res.stdout.strip()}")


def _run_healthcheck(release_dir: Path, healthcheck_cmd: str | None, quick: bool = False) -> None:
    if healthcheck_cmd:
        res = _run_cmd(
            healthcheck_cmd,
            shell=True,
            timeout=60.0,
            env={"DYNAMUHSIM_RELEASE_DIR": str(release_dir)},
        )
    else:
        hc = release_dir / "scripts" / "healthcheck.sh"
        cmd = ["bash", str(hc)] + (["--quick"] if quick else [])
        res = _run_cmd(cmd, timeout=60.0, env={"DYNAMUHSIM_RELEASE_DIR": str(release_dir)})
    if res.returncode != 0:
        detail = (res.stderr or res.stdout or "").strip()
        raise OtaError(f"Healthcheck failed for {release_dir.name}: {detail}")


def _flash_firmware_if_needed(
    release_dir: Path,
    manifest: dict[str, Any],
    state: dict[str, Any],
    *,
    skip_firmware: bool,
    firmware_port: str,
    flash_cmd: str | None,
) -> tuple[bool, str | None]:
    fw = manifest.get("firmware") or {}
    new_fw_sha = str(fw.get("sha256", "")).lower() or None
    if skip_firmware or not new_fw_sha:
        return False, state.get("firmware_sha256")
    if state.get("firmware_sha256") == new_fw_sha:
        return False, new_fw_sha

    if flash_cmd:
        res = _run_cmd(
            flash_cmd,
            shell=True,
            timeout=180.0,
            env={
                "DYNAMUHSIM_RELEASE_DIR": str(release_dir),
                "DYNAMUHSIM_FIRMWARE_DIR": str(release_dir / "firmware"),
                "DYNAMUHSIM_ESP_PORT": firmware_port,
            },
        )
    else:
        flash_script = release_dir / "scripts" / "flash_firmware.sh"
        if not flash_script.is_file():
            raise OtaError(f"Missing firmware flash script: {flash_script}")
        res = _run_cmd(
            ["bash", str(flash_script), "--firmware-dir", str(release_dir / "firmware"), "--port", firmware_port],
            timeout=180.0,
        )
    if res.returncode != 0:
        detail = (res.stderr or res.stdout or "").strip()
        raise OtaError(f"ESP32-S3 firmware flash failed: {detail}")
    return True, new_fw_sha


def block_version(paths: OtaPaths, version: str, reason: str) -> None:
    blocked_doc = read_json(paths.blocked_file, default={"blocked": {}})
    blocked = dict(blocked_doc.get("blocked", {}))
    blocked[version] = {"reason": reason, "blocked_at": utc_now_iso()}
    write_json_atomic(paths.blocked_file, {"blocked": blocked})


def unblock_version(paths: OtaPaths, version: str) -> bool:
    blocked_doc = read_json(paths.blocked_file, default={"blocked": {}})
    blocked = dict(blocked_doc.get("blocked", {}))
    existed = version in blocked
    blocked.pop(version, None)
    write_json_atomic(paths.blocked_file, {"blocked": blocked})
    return existed


def is_blocked(paths: OtaPaths, version: str) -> str | None:
    blocked = read_json(paths.blocked_file, default={"blocked": {}}).get("blocked", {})
    entry = blocked.get(version)
    if isinstance(entry, dict):
        return str(entry.get("reason", "blocked"))
    return None


def prune_releases(paths: OtaPaths, keep: int = 3) -> list[str]:
    """Remove old release directories while preserving current and previous_version."""
    if keep < 1 or not paths.releases.exists():
        return []
    state = read_json(paths.state_file)
    protected: set[str] = set()
    for key in ("current_version", "previous_version"):
        val = state.get(key)
        if isinstance(val, str) and val:
            protected.add(val)
    if paths.current.is_symlink():
        with contextlib.suppress(OSError):
            protected.add(paths.current.resolve().name)

    candidates = [p for p in paths.releases.iterdir() if p.is_dir() and not p.name.startswith(".")]
    candidates.sort(key=lambda p: p.stat().st_mtime, reverse=True)

    kept_count = 0
    removed: list[str] = []
    for rel_dir in candidates:
        if rel_dir.name in protected:
            kept_count += 1
            continue
        if kept_count < keep:
            kept_count += 1
            continue
        shutil.rmtree(rel_dir)
        removed.append(rel_dir.name)
    return removed


def apply_release_archive(
    paths: OtaPaths,
    *,
    tarball_path: Path,
    expected_sha256: str,
    version: str,
    force: bool = False,
    skip_firmware: bool = False,
    skip_healthcheck: bool = False,
    quick_healthcheck: bool = True,
    firmware_port: str = DEFAULT_ESP_PORT,
    stop_cmd: str | None = None,
    start_cmd: str | None = None,
    healthcheck_cmd: str | None = None,
    flash_cmd: str | None = None,
    keep_releases: int = 3,
) -> dict[str, Any]:
    """Verify, extract, flash firmware if changed, atomically swap, and rollback on failure."""
    ensure_layout(paths)
    validate_version(version)

    if not force:
        reason = is_blocked(paths, version)
        if reason is not None:
            raise OtaError(f"Version {version} is blocked ({reason}); refusing auto-update")

    state = read_json(paths.state_file)
    old_version = state.get("current_version")
    if old_version == version and not force:
        return {"status": "up_to_date", "current_version": version, "updated": False}

    actual_sha = compute_sha256(tarball_path)
    if actual_sha != expected_sha256.lower():
        raise OtaError(
            f"Tarball SHA-256 mismatch for {tarball_path.name}: expected {expected_sha256}, got {actual_sha}"
        )

    _check_robot_idle(paths, force=force)

    extract_root = paths.tmp / f"extract_{version}_{os.getpid()}"
    target_release = paths.releases / version
    if target_release.exists():
        if not force:
            raise OtaError(f"Release directory already exists: {target_release}")
        staging_old = paths.tmp / f"replace_{version}_{os.getpid()}"
        if staging_old.exists():
            shutil.rmtree(staging_old)
        shutil.move(str(target_release), str(staging_old))
        shutil.rmtree(staging_old, ignore_errors=True)

    try:
        unpacked_dir = safe_extract_tar(tarball_path, extract_root)
        manifest = validate_release_dir(unpacked_dir, expected_version=version)
        shutil.move(str(unpacked_dir), str(target_release))
    finally:
        if extract_root.exists():
            shutil.rmtree(extract_root, ignore_errors=True)

    old_release_dir = (paths.releases / old_version) if old_version else None
    state_updating = dict(state)
    state_updating.update({"status": "updating", "last_error": None, "last_check_at": utc_now_iso()})
    write_json_atomic(paths.state_file, state_updating)

    _stop_robot(paths, stop_cmd)
    swapped = False
    flashed = False
    new_fw_sha = state.get("firmware_sha256")
    try:
        flashed, new_fw_sha = _flash_firmware_if_needed(
            target_release,
            manifest,
            state,
            skip_firmware=skip_firmware,
            firmware_port=firmware_port,
            flash_cmd=flash_cmd,
        )
        atomic_symlink_swap(paths.current, target_release)
        swapped = True

        _start_robot(paths, start_cmd)
        if not skip_healthcheck:
            _run_healthcheck(target_release, healthcheck_cmd, quick=quick_healthcheck)
    except Exception as exc:
        err_msg = str(exc)
        if swapped and old_release_dir and old_release_dir.exists():
            _stop_robot(paths, stop_cmd)
            atomic_symlink_swap(paths.current, old_release_dir)
            with contextlib.suppress(OtaError):
                _start_robot(paths, start_cmd)
        elif not swapped and old_release_dir and old_release_dir.exists():
            with contextlib.suppress(OtaError):
                _start_robot(paths, start_cmd)

        block_version(paths, version, err_msg)
        if target_release.exists() and (not old_release_dir or target_release != old_release_dir):
            shutil.rmtree(target_release, ignore_errors=True)

        rolled_state = dict(state)
        rolled_state.update(
            {
                "status": "rolled_back" if swapped else "failed",
                "last_check_at": utc_now_iso(),
                "last_error": f"{version}: {err_msg}",
            }
        )
        write_json_atomic(paths.state_file, rolled_state)
        raise OtaError(f"Update to {version} failed and was rolled back/blocked: {err_msg}") from exc

    new_state = {
        "current_version": version,
        "previous_version": old_version if old_version != version else state.get("previous_version"),
        "firmware_sha256": new_fw_sha,
        "status": "healthy",
        "last_check_at": utc_now_iso(),
        "last_update_at": utc_now_iso(),
        "last_error": None,
    }
    write_json_atomic(paths.state_file, new_state)
    pruned = prune_releases(paths, keep=keep_releases)
    return {
        "status": "updated",
        "updated": True,
        "current_version": version,
        "previous_version": new_state["previous_version"],
        "firmware_flashed": flashed,
        "firmware_sha256": new_fw_sha,
        "pruned_releases": pruned,
    }


def perform_rollback(
    paths: OtaPaths,
    *,
    reason: str = "manual rollback",
    stop_cmd: str | None = None,
    start_cmd: str | None = None,
) -> dict[str, Any]:
    """Rollback `current` symlink to `previous_version` and block the failed current version."""
    ensure_layout(paths)
    state = read_json(paths.state_file)
    cur = state.get("current_version")
    prev = state.get("previous_version")
    if not prev:
        raise OtaError("No previous_version recorded in state.json for rollback")
    prev_dir = paths.releases / prev
    if not prev_dir.is_dir():
        raise OtaError(f"Previous release directory missing: {prev_dir}")

    _stop_robot(paths, stop_cmd)
    atomic_symlink_swap(paths.current, prev_dir)
    if cur and cur != prev:
        block_version(paths, cur, reason)
    _start_robot(paths, start_cmd)

    new_state = {
        "current_version": prev,
        "previous_version": None,
        "firmware_sha256": state.get("firmware_sha256"),
        "status": "rolled_back",
        "last_check_at": utc_now_iso(),
        "last_update_at": utc_now_iso(),
        "last_error": f"Rolled back from {cur}: {reason}",
    }
    write_json_atomic(paths.state_file, new_state)
    return new_state


def _load_runtime_config(paths: OtaPaths) -> dict[str, Any]:
    return read_json(paths.config_file, default={})


def _cmd_check(paths: OtaPaths, args: argparse.Namespace) -> int:
    ensure_layout(paths)
    cfg = _load_runtime_config(paths)
    state = read_json(paths.state_file)
    manifest_url = args.manifest_url or os.environ.get("DYNAMUHSIM_MANIFEST_URL") or cfg.get("manifest_url")
    github_repo = args.github_repo or cfg.get("github_repo") or DEFAULT_GITHUB_REPO
    token = os.environ.get("GITHUB_TOKEN") or cfg.get("github_token")

    remote = resolve_remote_release(manifest_url=manifest_url, github_repo=github_repo, token=token)
    blocked_reason = is_blocked(paths, remote.version)
    state["last_check_at"] = utc_now_iso()
    write_json_atomic(paths.state_file, state)

    payload = {
        "current_version": state.get("current_version"),
        "remote_version": remote.version,
        "update_available": remote.version != state.get("current_version") and blocked_reason is None,
        "blocked_reason": blocked_reason,
        "tarball_url": remote.tarball_url,
        "sha256": remote.sha256,
        "source": remote.source,
    }
    print(json.dumps(payload, indent=2))
    return 0


def _cmd_update(paths: OtaPaths, args: argparse.Namespace) -> int:
    ensure_layout(paths)
    with acquire_lock(paths.lock_file):
        cfg = _load_runtime_config(paths)
        state = read_json(paths.state_file)
        stop_cmd = args.stop_cmd or cfg.get("stop_cmd")
        start_cmd = args.start_cmd or cfg.get("start_cmd")
        hc_cmd = args.healthcheck_cmd or cfg.get("healthcheck_cmd")
        flash_cmd = args.flash_cmd or cfg.get("flash_cmd")
        firmware_port = args.firmware_port or cfg.get("firmware_port") or DEFAULT_ESP_PORT

        if args.tarball:
            tar_path = Path(args.tarball).resolve()
            if not tar_path.is_file():
                raise OtaError(f"Tarball not found: {tar_path}")
            if args.sha256:
                expected_sha = args.sha256.lower()
            elif Path(f"{tar_path}.sha256").is_file():
                expected_sha = parse_sha256_text(Path(f"{tar_path}.sha256").read_text(encoding="utf-8"))
            else:
                raise OtaError("Provide --sha256 or <tarball>.sha256 when installing local tarball")
            if not args.version:
                raise OtaError("Provide --version when installing directly from --tarball")
            version = validate_version(args.version)
        else:
            manifest_url = (
                args.manifest_url or os.environ.get("DYNAMUHSIM_MANIFEST_URL") or cfg.get("manifest_url")
            )
            github_repo = args.github_repo or cfg.get("github_repo") or DEFAULT_GITHUB_REPO
            token = os.environ.get("GITHUB_TOKEN") or cfg.get("github_token")
            remote = resolve_remote_release(
                manifest_url=manifest_url, github_repo=github_repo, token=token
            )
            version = remote.version
            if not args.force:
                reason = is_blocked(paths, version)
                if reason is not None:
                    print(json.dumps({"status": "blocked", "version": version, "reason": reason}, indent=2))
                    return 0
                if state.get("current_version") == version:
                    state["last_check_at"] = utc_now_iso()
                    write_json_atomic(paths.state_file, state)
                    print(json.dumps({"status": "up_to_date", "current_version": version, "updated": False}, indent=2))
                    return 0
            tar_path = paths.tmp / f"dynamuhsim-{version}.tar.gz"
            download_file(remote.tarball_url, tar_path, token=token)
            expected_sha = remote.sha256

        result = apply_release_archive(
            paths,
            tarball_path=tar_path,
            expected_sha256=expected_sha,
            version=version,
            force=args.force,
            skip_firmware=args.skip_firmware,
            skip_healthcheck=args.skip_healthcheck,
            quick_healthcheck=not args.full_healthcheck,
            firmware_port=firmware_port,
            stop_cmd=stop_cmd,
            start_cmd=start_cmd,
            healthcheck_cmd=hc_cmd,
            flash_cmd=flash_cmd,
            keep_releases=args.keep,
        )
        print(json.dumps(result, indent=2))
        return 0


def _cmd_rollback(paths: OtaPaths, args: argparse.Namespace) -> int:
    with acquire_lock(paths.lock_file):
        cfg = _load_runtime_config(paths)
        result = perform_rollback(
            paths,
            reason=args.reason,
            stop_cmd=args.stop_cmd or cfg.get("stop_cmd"),
            start_cmd=args.start_cmd or cfg.get("start_cmd"),
        )
        print(json.dumps(result, indent=2))
        return 0


def _cmd_unblock(paths: OtaPaths, args: argparse.Namespace) -> int:
    ensure_layout(paths)
    with acquire_lock(paths.lock_file):
        removed = unblock_version(paths, args.version)
        print(json.dumps({"version": args.version, "unblocked": removed}, indent=2))
        return 0


def _cmd_status(paths: OtaPaths, _args: argparse.Namespace) -> int:
    ensure_layout(paths)
    current_target = str(paths.current.resolve()) if paths.current.is_symlink() else None
    releases = (
        sorted(p.name for p in paths.releases.iterdir() if p.is_dir())
        if paths.releases.exists()
        else []
    )
    payload = {
        "root": str(paths.root),
        "current_symlink_target": current_target,
        "state": read_json(paths.state_file),
        "blocked": read_json(paths.blocked_file).get("blocked", {}),
        "installed_releases": releases,
    }
    print(json.dumps(payload, indent=2))
    return 0


def _cmd_prune(paths: OtaPaths, args: argparse.Namespace) -> int:
    ensure_layout(paths)
    with acquire_lock(paths.lock_file):
        removed = prune_releases(paths, keep=args.keep)
        print(json.dumps({"removed": removed, "keep": args.keep}, indent=2))
        return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="DynamuhSim Jetson + ESP32-S3 OTA updater")
    parser.add_argument("--root", type=Path, default=DEFAULT_ROOT, help="OTA root dir (default /opt/dynamuhsim)")
    sub = parser.add_subparsers(dest="command", required=True)

    p_check = sub.add_parser("check", help="Check remote release manifest against current state")
    p_check.add_argument("--manifest-url", default=None)
    p_check.add_argument("--github-repo", default=None)

    p_update = sub.add_parser("update", help="Download/verify and apply update atomically")
    p_update.add_argument("--manifest-url", default=None)
    p_update.add_argument("--github-repo", default=None)
    p_update.add_argument("--tarball", default=None, help="Install from local .tar.gz bundle")
    p_update.add_argument("--version", default=None, help="Expected version (required with --tarball)")
    p_update.add_argument("--sha256", default=None, help="Expected sha256 (or use <tarball>.sha256)")
    p_update.add_argument("--firmware-port", default=None)
    p_update.add_argument("--force", action="store_true", help="Ignore blocked/same-version/idle checks")
    p_update.add_argument("--skip-firmware", action="store_true")
    p_update.add_argument("--skip-healthcheck", action="store_true")
    p_update.add_argument("--full-healthcheck", action="store_true")
    p_update.add_argument("--stop-cmd", default=None)
    p_update.add_argument("--start-cmd", default=None)
    p_update.add_argument("--healthcheck-cmd", default=None)
    p_update.add_argument("--flash-cmd", default=None)
    p_update.add_argument("--keep", type=int, default=3)

    p_rb = sub.add_parser("rollback", help="Roll back symlink to previous_version and block current")
    p_rb.add_argument("--reason", default="manual rollback")
    p_rb.add_argument("--stop-cmd", default=None)
    p_rb.add_argument("--start-cmd", default=None)

    p_ub = sub.add_parser("unblock", help="Remove a version from blocked_versions.json")
    p_ub.add_argument("version")

    sub.add_parser("status", help="Show current OTA state and installed releases")

    p_pr = sub.add_parser("prune", help="Prune old releases while keeping current/previous")
    p_pr.add_argument("--keep", type=int, default=3)

    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    paths = OtaPaths(args.root)
    dispatch = {
        "check": _cmd_check,
        "update": _cmd_update,
        "rollback": _cmd_rollback,
        "unblock": _cmd_unblock,
        "status": _cmd_status,
        "prune": _cmd_prune,
    }
    try:
        return dispatch[args.command](paths, args)
    except OtaError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
