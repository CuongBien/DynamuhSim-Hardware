"""Configuration for an operator-supplied Nav2 Keepout Filter mask."""
from pathlib import Path
import math

from PIL import Image
import yaml


MASK_TOPIC = "/safety/keepout_mask"
INFO_TOPIC = "/safety/keepout_filter_info"


def validate_mask(path: str) -> str:
    """Verify that Nav2 can load a binary mask before launching the robot stack."""
    mask = Path(path).expanduser().resolve(strict=True)
    data = yaml.safe_load(mask.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("Keepout mask metadata must be a YAML mapping")

    def number(key, low, high):
        value = data.get(key)
        if not isinstance(value, (int, float)) or isinstance(value, bool) or not low <= value <= high:
            raise ValueError(f"Invalid keepout mask {key}")
        return value

    number("resolution", 1e-6, 100.0)
    number("negate", 0, 1)
    if data["negate"] not in (0, 1):
        raise ValueError("Keepout negate must be 0 or 1")
    free = number("free_thresh", 0.0, 1.0)
    occupied = number("occupied_thresh", 0.0, 1.0)
    if not 0.0 < free < occupied < 1.0 or data.get("mode", "trinary") != "trinary":
        raise ValueError("Keepout mask requires trinary mode and ordered thresholds inside (0, 1)")

    origin = data.get("origin")
    if (not isinstance(origin, list) or len(origin) != 3
            or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in origin)
            or abs(origin[2]) > 1e-8):
        raise ValueError("Keepout origin requires finite x, y and zero yaw in the map frame")
    image_path = data.get("image")
    if not isinstance(image_path, str) or not image_path.strip():
        raise ValueError("Keepout mask image path is missing")
    with Image.open(mask.parent / image_path) as image:
        rgba = image.convert("RGBA")
        if rgba.getchannel("A").getextrema() != (255, 255):
            raise ValueError("Keepout mask must be opaque")
        colors = rgba.getcolors(maxcolors=2)
        if colors is None or any(c not in ((0, 0, 0, 255), (255, 255, 255, 255)) for _, c in colors):
            raise ValueError("Keepout mask must use black and white pixels only")
        blocked = (255, 255, 255, 255) if data["negate"] else (0, 0, 0, 255)
        if not any(c == blocked for _, c in colors):
            raise ValueError("Keepout mask contains no blocked cells")
    return str(mask)


def write_neutral_keepout_mask(mask: str, directory: Path) -> str:
    """Encode a validated mask so Nav2 skips cells outside the keepout."""
    path = Path(mask)
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    blocked = 255 if data["negate"] else 0
    with Image.open(path.parent / data["image"]) as source:
        image = source.convert("L").point(lambda value: 0 if value == blocked else 128)
        image.save(directory / "keepout.pgm")
    data.update(image="keepout.pgm", negate=0, free_thresh=0.25, occupied_thresh=0.65)
    output = directory / "keepout.yaml"
    output.write_text(yaml.safe_dump(data), encoding="utf-8")
    return str(output)


def add_keepout_filters(config: dict) -> None:
    """Add the filter to both costmaps while preserving existing filters and plugins."""
    for name in ("global_costmap", "local_costmap"):
        params = config.setdefault(name, {}).setdefault(name, {}).setdefault("ros__parameters", {})
        filters = params.setdefault("filters", [])
        if not isinstance(filters, list):
            raise ValueError(f"{name}.filters must be a list")
        if "keepout_filter" not in filters:
            filters.append("keepout_filter")
        params["keepout_filter"] = {
            "plugin": "nav2_costmap_2d::KeepoutFilter",
            "enabled": True,
            "filter_info_topic": INFO_TOPIC,
        }
