"""Offline geometry and static keepout regressions."""
from pathlib import Path
import shutil
import subprocess
import sys

from PIL import Image
import pytest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE))

from dynamuhsim_control.keepout import (  # noqa: E402
    INFO_TOPIC, add_keepout_filters, validate_mask, write_neutral_keepout_mask,
)


def test_synthetic_edge_and_missing_depth(tmp_path):
    compiler = shutil.which("c++")
    if not compiler:
        pytest.skip("C++ compiler required for ground model test")
    binary = tmp_path / "traversability"
    subprocess.run(
        [compiler, "-std=c++17", "-Werror", "-Wall", "-Wextra", "-I", str(PACKAGE / "src"),
         str(PACKAGE / "tests" / "test_traversability_grid.cpp"), "-o", str(binary)],
        check=True,
    )
    subprocess.run([str(binary)], check=True)


def test_mask_is_required_to_contain_a_real_static_boundary_and_keeps_other_filters(tmp_path):
    image = Image.new("L", (8, 8), 255)
    image.putpixel((2, 2), 0)
    image.save(tmp_path / "mask.pgm")
    path = tmp_path / "mask.yaml"
    data = {"image": "mask.pgm", "mode": "trinary", "origin": [-1, -2, 0], "resolution": 0.1,
            "negate": 0, "free_thresh": 0.25, "occupied_thresh": 0.65}
    path.write_text(yaml.safe_dump(data))
    assert validate_mask(str(path)) == str(path)

    output = tmp_path / "runtime"
    output.mkdir()
    runtime_path = Path(write_neutral_keepout_mask(str(path), output))
    runtime = yaml.safe_load(runtime_path.read_text())
    assert runtime["origin"] == data["origin"]
    assert runtime["resolution"] == data["resolution"]
    with Image.open(output / runtime["image"]) as encoded:
        assert encoded.getpixel((2, 2)) == 0
        neutral_occupancy = 1 - encoded.getpixel((3, 2)) / 255
        assert runtime["free_thresh"] < neutral_occupancy < runtime["occupied_thresh"]

    params = {"plugins": ["voxel_layer"], "filters": ["existing_filter"]}
    config = {"local_costmap": {"local_costmap": {"ros__parameters": params}}}
    add_keepout_filters(config)
    assert params["plugins"] == ["voxel_layer"]
    assert params["filters"] == ["existing_filter", "keepout_filter"]
    for name in ("global_costmap", "local_costmap"):
        values = config[name][name]["ros__parameters"]
        assert values["keepout_filter"]["filter_info_topic"] == INFO_TOPIC

    path.write_text(yaml.safe_dump({**data, "origin": [-1, -2, 0.5]}))
    with pytest.raises(ValueError, match="zero yaw"):
        validate_mask(str(path))
    path.write_text(yaml.safe_dump(data))
    image.putpixel((2, 2), 255)
    image.save(tmp_path / "mask.pgm")
    with pytest.raises(ValueError, match="no blocked"):
        validate_mask(str(path))
