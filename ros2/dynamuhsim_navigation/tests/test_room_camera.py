"""Synthetic sysfs and V4L2 devices. No camera is opened by these tests."""
from pathlib import Path
import subprocess
import sys
from unittest.mock import Mock

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from dynamuhsim_control import room_camera  # noqa: E402


NAME = "Wed Camera: Wed Camera"


def device(root, number, card, index=0):
    path = root / f"video{number}"
    path.mkdir()
    (path / "index").write_text(str(index))
    (path / "name").write_text(card + "\n")
    return path


def test_late_plug_and_renumber_never_select_d435i_or_metadata(tmp_path):
    device(tmp_path, 0, "Intel(R) RealSense(TM) Depth Camera 435i")
    device(tmp_path, 1, "Web Camera: Web Camera")
    device(tmp_path, 2, "Wed Camera: Wed Camera Pro")
    device(tmp_path, 7, NAME, index=1)
    with pytest.raises(RuntimeError, match="not found"):
        room_camera.find_webcam(sys_class=tmp_path)
    camera = device(tmp_path, 6, NAME)
    assert room_camera.find_webcam(sys_class=tmp_path) == 6
    camera.rename(tmp_path / "video12")
    device(tmp_path, 6, "Intel(R) RealSense(TM) Depth Camera 435i")
    assert room_camera.find_webcam(sys_class=tmp_path) == 12
    device(tmp_path, 5, NAME)
    with pytest.raises(RuntimeError, match="Multiple"):
        room_camera.find_webcam(sys_class=tmp_path)


def test_capture_only_opens_named_device_and_encodes_one_jpeg(monkeypatch):
    camera = Mock()
    camera.read.return_value = True, np.zeros((24, 32, 3), np.uint8)
    factory = Mock(return_value=camera)
    monkeypatch.setattr(cv2, "VideoCapture", factory)
    monkeypatch.setattr(room_camera, "find_webcam", lambda name: 12)
    stamp, width, height, data = room_camera.read_jpeg(NAME, 92)
    factory.assert_called_once_with(12, cv2.CAP_V4L2)
    camera.read.assert_called_once()
    camera.release.assert_called_once()
    assert stamp > 0 and (width, height) == (32, 24)
    assert cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR).shape == (24, 32, 3)


@pytest.mark.parametrize("failure", ["missing", "unplug", "busy", "read"])
def test_no_fallback_when_webcam_unavailable(failure, monkeypatch):
    camera = Mock()
    camera.isOpened.return_value = failure != "busy"
    camera.read.return_value = False, None
    factory = Mock(return_value=camera)
    monkeypatch.setattr(cv2, "VideoCapture", factory)
    err = RuntimeError("not found")
    lookup = Mock(side_effect=[err if failure == "missing" else 7,
                               err if failure == "unplug" else 7])
    monkeypatch.setattr(room_camera, "find_webcam", lookup)
    with pytest.raises(RuntimeError):
        room_camera.read_jpeg(NAME, 92)
    if failure == "missing":
        factory.assert_not_called()
    else:
        factory.assert_called_once_with(7, cv2.CAP_V4L2)
        camera.release.assert_called_once()


def test_capture_subprocess_timeout(monkeypatch):
    run = Mock(side_effect=subprocess.TimeoutExpired("webcam", 5))
    monkeypatch.setattr(subprocess, "run", run)
    with pytest.raises(RuntimeError, match="timed out"):
        room_camera.capture_webcam(NAME, 92, 5.0)
    assert run.call_args.kwargs["timeout"] == 5.0
