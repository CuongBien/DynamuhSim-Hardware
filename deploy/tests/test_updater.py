"""Unit and integration tests for DynamuhSim atomic OTA updater."""

from __future__ import annotations

import hashlib
import io
import json
import os
import subprocess
import sys
import tarfile
from pathlib import Path
from unittest import mock

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT))

from deploy.ota import updater  # noqa: E402


def _make_release_tarball(
    tmp_path: Path,
    version: str,
    *,
    fw_bytes: bytes = b"esp32s3-fw-v1",
    tamper_fw_sha: bool = False,
    healthcheck_exit: int = 0,
    idle_exit: int = 0,
) -> tuple[Path, str, str]:
    stage = tmp_path / f"stage_{version}"
    rel = stage / version
    (rel / "ros2_ws" / "install").mkdir(parents=True)
    (rel / "scripts").mkdir(parents=True)
    (rel / "firmware").mkdir(parents=True)

    (rel / "ros2_ws" / "install" / "local_setup.bash").write_text(
        f'export COLCON_PREFIX="/opt/dynamuhsim/current/ros2_ws/install"\n# {version}\n',
        encoding="utf-8",
    )
    (rel / "scripts" / "start_robot.sh").write_text("#!/usr/bin/env bash\nexit 0\n", encoding="utf-8")
    (rel / "scripts" / "stop_robot.sh").write_text("#!/usr/bin/env bash\nexit 0\n", encoding="utf-8")
    (rel / "scripts" / "healthcheck.sh").write_text(
        f"#!/usr/bin/env bash\nif [ \"${{1:-}}\" = \"--idle-only\" ]; then exit {idle_exit}; fi\nexit {healthcheck_exit}\n",
        encoding="utf-8",
    )
    for script in (rel / "scripts").iterdir():
        script.chmod(0o755)

    fw_file = rel / "firmware" / "firmware.bin"
    fw_file.write_bytes(fw_bytes)
    fw_sha = hashlib.sha256(fw_bytes).hexdigest()
    if tamper_fw_sha:
        fw_sha = "0" * 64

    (rel / "firmware" / "manifest.json").write_text(
        json.dumps(
            {
                "env": "esp32s3_microros",
                "mcu": "esp32s3",
                "binary": "firmware.bin",
                "sha256": fw_sha,
                "images": [{"offset": "0x10000", "file": "firmware.bin", "sha256": fw_sha}],
            }
        ),
        encoding="utf-8",
    )
    (rel / "manifest.json").write_text(
        json.dumps(
            {
                "version": version,
                "git_sha": "deadbeef",
                "ros_distro": "jazzy",
                "install_base": "/opt/dynamuhsim/current/ros2_ws/install",
                "firmware": {"env": "esp32s3_microros", "binary": "firmware.bin", "sha256": fw_sha},
            }
        ),
        encoding="utf-8",
    )

    tar_path = tmp_path / f"dynamuhsim-{version}-arm64.tar.gz"
    with tarfile.open(tar_path, "w:gz") as tf:
        tf.add(rel, arcname=version)
    tar_sha = updater.compute_sha256(tar_path)
    return tar_path, tar_sha, fw_sha


def test_atomic_install_and_conditional_firmware_flash(tmp_path: Path):
    ota_root = tmp_path / "opt_dynamuhsim"
    paths = updater.OtaPaths(ota_root)
    flash_log = tmp_path / "flash.log"

    tar_v1, sha_v1, fw_sha_v1 = _make_release_tarball(tmp_path, "v0.9.1", fw_bytes=b"fw-v1")
    res1 = updater.apply_release_archive(
        paths,
        tarball_path=tar_v1,
        expected_sha256=sha_v1,
        version="v0.9.1",
        flash_cmd=f"echo $DYNAMUHSIM_FIRMWARE_DIR >> {flash_log}",
    )
    assert res1["updated"] is True
    assert res1["firmware_flashed"] is True
    assert res1["firmware_sha256"] == fw_sha_v1
    assert paths.current.resolve() == (paths.releases / "v0.9.1").resolve()
    assert len(flash_log.read_text(encoding="utf-8").splitlines()) == 1

    # v0.9.2 keeps identical firmware bytes -> should NOT re-flash ESP32-S3
    tar_v2, sha_v2, _ = _make_release_tarball(tmp_path, "v0.9.2", fw_bytes=b"fw-v1")
    res2 = updater.apply_release_archive(
        paths,
        tarball_path=tar_v2,
        expected_sha256=sha_v2,
        version="v0.9.2",
        flash_cmd=f"echo $DYNAMUHSIM_FIRMWARE_DIR >> {flash_log}",
    )
    assert res2["updated"] is True
    assert res2["firmware_flashed"] is False
    assert res2["previous_version"] == "v0.9.1"
    assert paths.current.resolve() == (paths.releases / "v0.9.2").resolve()
    assert len(flash_log.read_text(encoding="utf-8").splitlines()) == 1

    # v0.9.3 changes firmware bytes -> MUST re-flash ESP32-S3
    tar_v3, sha_v3, fw_sha_v3 = _make_release_tarball(tmp_path, "v0.9.3", fw_bytes=b"fw-v3-new")
    res3 = updater.apply_release_archive(
        paths,
        tarball_path=tar_v3,
        expected_sha256=sha_v3,
        version="v0.9.3",
        flash_cmd=f"echo $DYNAMUHSIM_FIRMWARE_DIR >> {flash_log}",
    )
    assert res3["firmware_flashed"] is True
    assert res3["firmware_sha256"] == fw_sha_v3
    assert len(flash_log.read_text(encoding="utf-8").splitlines()) == 2
    state = updater.read_json(paths.state_file)
    assert state["current_version"] == "v0.9.3"
    assert state["previous_version"] == "v0.9.2"
    assert state["status"] == "healthy"


def test_healthcheck_failure_rolls_back_and_blocks_version(tmp_path: Path):
    ota_root = tmp_path / "opt_dynamuhsim"
    paths = updater.OtaPaths(ota_root)

    tar_v1, sha_v1, _ = _make_release_tarball(tmp_path, "v0.9.1", fw_bytes=b"fw-1")
    updater.apply_release_archive(
        paths,
        tarball_path=tar_v1,
        expected_sha256=sha_v1,
        version="v0.9.1",
        skip_firmware=True,
    )

    tar_bad, sha_bad, _ = _make_release_tarball(
        tmp_path, "v0.9.2-bad", fw_bytes=b"fw-1", healthcheck_exit=1
    )
    with pytest.raises(updater.OtaError, match="rolled back"):
        updater.apply_release_archive(
            paths,
            tarball_path=tar_bad,
            expected_sha256=sha_bad,
            version="v0.9.2-bad",
            skip_firmware=True,
        )

    assert paths.current.resolve() == (paths.releases / "v0.9.1").resolve()
    assert not (paths.releases / "v0.9.2-bad").exists()
    state = updater.read_json(paths.state_file)
    assert state["current_version"] == "v0.9.1"
    assert state["status"] == "rolled_back"
    assert updater.is_blocked(paths, "v0.9.2-bad") is not None

    with pytest.raises(updater.OtaError, match="blocked"):
        updater.apply_release_archive(
            paths,
            tarball_path=tar_bad,
            expected_sha256=sha_bad,
            version="v0.9.2-bad",
            skip_firmware=True,
        )

    assert updater.unblock_version(paths, "v0.9.2-bad") is True
    assert updater.is_blocked(paths, "v0.9.2-bad") is None


def test_firmware_flash_failure_aborts_before_symlink_swap(tmp_path: Path):
    ota_root = tmp_path / "opt_dynamuhsim"
    paths = updater.OtaPaths(ota_root)

    tar_v1, sha_v1, fw_sha_v1 = _make_release_tarball(tmp_path, "v0.9.1", fw_bytes=b"fw-1")
    updater.apply_release_archive(
        paths,
        tarball_path=tar_v1,
        expected_sha256=sha_v1,
        version="v0.9.1",
        flash_cmd="true",
    )

    tar_v2, sha_v2, _ = _make_release_tarball(tmp_path, "v0.9.2", fw_bytes=b"fw-2")
    with pytest.raises(updater.OtaError, match="firmware flash failed"):
        updater.apply_release_archive(
            paths,
            tarball_path=tar_v2,
            expected_sha256=sha_v2,
            version="v0.9.2",
            flash_cmd="exit 1",
        )

    assert paths.current.resolve() == (paths.releases / "v0.9.1").resolve()
    state = updater.read_json(paths.state_file)
    assert state["firmware_sha256"] == fw_sha_v1
    assert state["status"] == "failed"
    assert updater.is_blocked(paths, "v0.9.2") is not None


def test_defers_when_robot_is_not_idle_and_rejects_bad_tar_paths(tmp_path: Path):
    ota_root = tmp_path / "opt_dynamuhsim"
    paths = updater.OtaPaths(ota_root)

    tar_v1, sha_v1, _ = _make_release_tarball(tmp_path, "v0.9.1", idle_exit=1)
    updater.apply_release_archive(
        paths,
        tarball_path=tar_v1,
        expected_sha256=sha_v1,
        version="v0.9.1",
        skip_firmware=True,
    )

    tar_v2, sha_v2, _ = _make_release_tarball(tmp_path, "v0.9.2")
    with pytest.raises(updater.OtaError, match="not idle"):
        updater.apply_release_archive(
            paths,
            tarball_path=tar_v2,
            expected_sha256=sha_v2,
            version="v0.9.2",
            skip_firmware=True,
        )

    # Path traversal archive must be rejected
    evil_tar = tmp_path / "evil.tar.gz"
    with tarfile.open(evil_tar, "w:gz") as tf:
        info = tarfile.TarInfo("../escape.txt")
        payload = b"bad"
        info.size = len(payload)
        tf.addfile(info, io.BytesIO(payload))
    with pytest.raises(updater.OtaError, match="Unsafe tar member"):
        updater.safe_extract_tar(evil_tar, tmp_path / "extract_evil")

    # Tampered firmware sha inside archive must be rejected
    tar_tampered, sha_tampered, _ = _make_release_tarball(
        tmp_path, "v0.9.9", tamper_fw_sha=True
    )
    with pytest.raises(updater.OtaError, match="Firmware SHA-256 mismatch"):
        updater.apply_release_archive(
            paths,
            tarball_path=tar_tampered,
            expected_sha256=sha_tampered,
            version="v0.9.9",
            force=True,
            skip_firmware=True,
        )


def test_file_manifest_url_cli_update_and_prune(tmp_path: Path):
    ota_root = tmp_path / "opt_dynamuhsim"
    for ver in ("v0.9.1", "v0.9.2", "v0.9.3", "v0.9.4"):
        tar_p, sha_p, _ = _make_release_tarball(tmp_path, ver, fw_bytes=b"same-fw")
        manifest_p = tmp_path / "release-manifest.json"
        manifest_p.write_text(
            json.dumps(
                {
                    "version": ver,
                    "tarball_url": tar_p.as_uri(),
                    "sha256": sha_p,
                }
            ),
            encoding="utf-8",
        )
        rc = updater.main(
            [
                "--root",
                str(ota_root),
                "update",
                "--manifest-url",
                manifest_p.as_uri(),
                "--skip-firmware",
                "--keep",
                "2",
            ]
        )
        assert rc == 0

    paths = updater.OtaPaths(ota_root)
    installed = sorted(p.name for p in paths.releases.iterdir())
    assert "v0.9.4" in installed
    assert "v0.9.3" in installed
    assert len(installed) == 2

    # Manual rollback
    assert updater.main(["--root", str(ota_root), "rollback", "--reason", "operator test"]) == 0
    assert paths.current.resolve() == (paths.releases / "v0.9.3").resolve()
    assert updater.is_blocked(paths, "v0.9.4") == "operator test"


def test_github_release_resolver_uses_manifest_or_tarball_assets():
    gh_payload = {
        "tag_name": "v1.0.0",
        "assets": [
            {
                "name": "dynamuhsim-v1.0.0-arm64.tar.gz",
                "browser_download_url": "https://example.invalid/pkg.tar.gz",
            },
            {
                "name": "dynamuhsim-v1.0.0-arm64.tar.gz.sha256",
                "browser_download_url": "https://example.invalid/pkg.tar.gz.sha256",
            },
        ],
    }

    def fake_fetch(url: str, token=None, timeout_s=30.0) -> bytes:
        if "api.github.com" in url:
            return json.dumps(gh_payload).encode("utf-8")
        return b"a" * 64 + b"  dynamuhsim-v1.0.0-arm64.tar.gz\n"

    with mock.patch.object(updater, "fetch_bytes", side_effect=fake_fetch):
        rel = updater.resolve_remote_release(github_repo="CuongBien/DynamuhSim-Hardware")
    assert rel.version == "v1.0.0"
    assert rel.tarball_url == "https://example.invalid/pkg.tar.gz"
    assert rel.sha256 == "a" * 64


def test_flash_firmware_dry_run_validates_sha_and_builds_esptool_cmd(tmp_path: Path):
    fw_dir = tmp_path / "firmware"
    fw_dir.mkdir()
    fw_bin = fw_dir / "firmware.bin"
    fw_bin.write_bytes(b"binary-image")
    fw_sha = hashlib.sha256(b"binary-image").hexdigest()
    (fw_dir / "manifest.json").write_text(
        json.dumps(
            {
                "mcu": "esp32s3",
                "flash_mode": "qio",
                "flash_freq": "80m",
                "flash_size": "8MB",
                "baud": 460800,
                "binary": "firmware.bin",
                "sha256": fw_sha,
                "images": [{"offset": "0x10000", "file": "firmware.bin", "sha256": fw_sha}],
            }
        ),
        encoding="utf-8",
    )
    fake_esptool = tmp_path / "esptool"
    fake_esptool.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
    fake_esptool.chmod(0o755)

    env = os.environ.copy()
    env["DYNAMUHSIM_ESPTOOL"] = str(fake_esptool)
    proc = subprocess.run(
        [
            "bash",
            str(REPO_ROOT / "deploy" / "scripts" / "flash_firmware.sh"),
            "--firmware-dir",
            str(fw_dir),
            "--port",
            "/dev/dynamuhsim_base",
            "--dry-run",
        ],
        capture_output=True,
        text=True,
        env=env,
        check=True,
    )
    assert "DRY-RUN:" in proc.stdout
    assert "--chip esp32s3" in proc.stdout
    assert "0x10000" in proc.stdout
