"""Kiểm tra bag sau khi ghi: thiếu topic, khoảng trống, tần số, tuổi phép đo, robot có đứng yên không.

check.py ~/dynamuhsim_data/S01/S01_cat_ngang_P01_01        một lượt
check.py ~/dynamuhsim_data/S01                             cả buổi
"""

import argparse
from pathlib import Path
import sys

from common import CALIBRATION, TOPICS, Watch, bag_files, print_report, read_json, sha256, write_json


def read_bag(run, topics=None):
    """Yield (topic, receive time in ns, message)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(Path(run) / "bag"), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    kinds = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = [t for t in topics or TOPICS if t in kinds]
    if wrong := [t for t in wanted if kinds[t] != TOPICS[t].kind]:
        raise ValueError(f"Sai kiểu message: {', '.join(wrong)}")
    if not wanted:
        return
    classes = {t: get_message(kinds[t]) for t in wanted}
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    while reader.has_next():
        topic, data, ns = reader.read_next()
        yield topic, ns, deserialize_message(data, classes[topic])


def image_topics(run):
    import rosbag2_py

    info = rosbag2_py.Info().read_metadata(str(Path(run) / "bag"), "mcap")
    return [t.topic_metadata.name for t in info.topics_with_message_count if "Image" in t.topic_metadata.type]


def check_run(run):
    """Judge one bag and write check.json next to it."""
    run = Path(run)
    meta = read_json(run / "run.json")
    try:
        watch = Watch(meta["started_ns"], meta["ended_ns"])
        images = image_topics(run)
        for row in read_bag(run):
            watch.add(*row)
        report = watch.report(meta["moving"])
        if images:
            report["errors"].append(f"Bag chứa hình ảnh: {', '.join(images)}. Xóa bag này")
        report["warnings"] = []
        if meta["scenario"] != CALIBRATION:
            # Not an error. Dropping runs where perception failed would flatter every forecaster.
            report["warnings"] = [f"{name} không thấy ai trong cả lượt" for name, share in
                                  (("Camera", report["people_seen"]["camera"]), ("Bộ hợp nhất", report["people_seen"]["fused"]))
                                  if not share]
        report["bag_sha256"] = sha256(*bag_files(run))
    except (RuntimeError, OSError, ValueError) as error:
        report = {"errors": [f"Không đọc được bag: {error}"], "warnings": [], "silent": [], "topics": {}}
    report = {"ok": not report["errors"], **report}
    write_json(run / "check.json", report)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("paths", nargs="+", type=Path, help="thư mục của lượt hoặc của buổi")
    args = parser.parse_args()
    runs = [r for p in args.paths for r in ([p] if (p / "run.json").is_file() else sorted(q.parent for q in p.glob("*/run.json")))]
    if not runs:
        parser.error("không có run.json trong các thư mục này")
    good = 0
    for path in runs:
        print(f"\n{path.name}")
        result = check_run(path)
        print_report(result)
        print("  ĐẠT" if result["ok"] else "  KHÔNG ĐẠT")
        good += result["ok"]
    print(f"\n{good}/{len(runs)} lượt đạt")
    sys.exit(good != len(runs))
