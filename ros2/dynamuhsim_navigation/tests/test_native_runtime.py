"""Reject zero-byte or truncated programs left by an interrupted build/reset."""
from pathlib import Path
import runpy

import pytest

MODULE = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'scripts/check_native_runtime.py'))


@pytest.mark.parametrize('data', [b'', b'not an ELF', Path('/usr/bin/true').read_bytes()[:100]])
def test_rejects_empty_or_truncated_native_files(tmp_path, data):
    executable = tmp_path / 'node'
    executable.write_bytes(data)
    with pytest.raises(ValueError):
        MODULE['check_elf'](executable)


def test_accepts_installed_system_elf():
    assert MODULE['check_elf']('/usr/bin/true') > 64


def test_baseline_and_geometry_do_not_require_yolo(tmp_path):
    required = MODULE['required_files'](tmp_path, 'tensorrt', social=False)
    assert len(required) == 2
    assert all('mecanum_social_grid' not in str(p) for p in required)
    required = MODULE['required_files'](tmp_path, 'tensorrt', geometry=True)
    assert not any('human_detector_node' in str(p) for p in required)
