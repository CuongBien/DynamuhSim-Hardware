"""Vị trí chuẩn của người, đo độc lập với robot. Không đọc đầu ra nhận diện hay hợp nhất nào.

reference.py clock                                         mã đồng hồ toàn màn hình để camera quay cùng
reference.py marker 3 --output p01.png                     mã ArUco gắn trên mũ hoặc dán trên sàn
reference.py pose S01/S01_hieu_chuan_khong-nguoi_01        vị trí robot trên sàn, từ LiDAR thô và cọc
reference.py ceiling video.mp4 S01/S01_cat_ngang_P01_*     camera trần
reference.py marks video.mp4 su_kien.csv S01/...           vạch đo, su_kien.csv có cột person,mark,video_s

Ghi reference.csv và reference.json vào thư mục từng lượt. Cấu hình sàn nằm trong san.yaml của buổi.
"""

import argparse
from collections import defaultdict
import csv
from dataclasses import dataclass
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import yaml

from check import check_run, read_bag
from common import STILL_M, STILL_RAD, read_json, wrap, write_json

# People and floor markers, then the two clock markers. Different grids, so one never reads as another.
BODY, FAST, SLOW = cv2.aruco.DICT_4X4_50, cv2.aruco.DICT_5X5_1000, cv2.aruco.DICT_6X6_1000
TICK_S, TURN_S, CYCLE_S = .05, 50.0, 50000.0
# Assumed, one sigma. The guide tells how to measure them.
SCREEN_STD_S = .02  # screen refresh and camera exposure: a constant delay the clock markers cannot reveal
BODY_STD_M = .05  # marker or foot against the middle of the body
MARK_STD_M = .05  # reading when a foot is on a mark
STEP_LIMIT_S = 1.5  # longer between two different marks: unknown, not a straight line


# Markers and clock

def marker_image(dictionary, marker, side):
    table = cv2.aruco.getPredefinedDictionary(dictionary) if hasattr(cv2.aruco, "getPredefinedDictionary") \
        else cv2.aruco.Dictionary_get(dictionary)
    draw = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
    return draw(table, marker, side)


def detect(gray, dictionary):
    """{marker: centre in pixels}"""
    if hasattr(cv2.aruco, "ArucoDetector"):
        corners, ids, _ = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(dictionary)).detectMarkers(gray)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(gray, cv2.aruco.Dictionary_get(dictionary))
    if ids is None:
        return {}
    result = {}
    for quad, marker in zip(corners, ids.ravel()):
        a, b, c, d = quad.reshape(4, 2).astype(float)
        # Where the diagonals cross is the true centre, also when seen at an angle.
        s = np.linalg.solve(np.stack([c - a, b - d], 1), b - a)[0]
        result[int(marker)] = a + s * (c - a)
    return result


def clock_ids(t):
    return int(t / TICK_S) % 1000, int(t / TURN_S) % 1000


def clock_image(t):
    image = np.full((760, 1360), 255, np.uint8)
    for x, dictionary, marker in zip((40, 720), (FAST, SLOW), clock_ids(t)):
        image[40:640, x:x + 600] = marker_image(dictionary, marker, 600)
    cv2.putText(image, time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(t)) + f".{int(t * 10) % 10}", (300, 720),
                cv2.FONT_HERSHEY_SIMPLEX, 1.8, 0, 4)
    return image


@dataclass
class Clock:
    rate: float
    offset: float
    origin: int  # ns, keeps the floats small
    std_s: float
    frames: int

    def ns(self, video):
        return self.origin + np.round((self.rate * np.asarray(video) + self.offset) * 1e9).astype(np.int64)


def fit_clock(video, fast, slow, near_ns):
    """Line from video time to robot time. near_ns only picks the 50000 s cycle."""
    if len(video) < 10:
        raise ValueError("Video thấy mã đồng hồ trong ít hơn 10 khung")
    video, near = np.asarray(video, float), near_ns // 10**9
    t = TURN_S * np.asarray(slow) + TICK_S * (np.asarray(fast) + .5)
    t = t - near % CYCLE_S
    t -= CYCLE_S * np.round(t / CYCLE_S)
    keep = np.abs(t - video - np.median(t - video)) < 1
    for limit in (.1, .06):
        # Phone clocks drift. A short view cannot show it and would only add noise.
        long = np.ptp(video[keep]) >= 60
        rate = np.polyfit(video[keep] - video[keep].mean(), t[keep], 1)[0] if long else 1.0
        offset = float(np.mean(t[keep] - rate * video[keep]))
        keep = np.abs(t - rate * video - offset) < limit
        if keep.sum() < 10:
            raise ValueError("Mã đồng hồ trong video không khớp một đường thẳng. Quay lại với tốc độ khung cố định")
    rms = float(np.sqrt(np.mean((t - rate * video - offset)[keep]**2)))
    return Clock(float(rate), offset, near * 10**9, float(np.hypot(SCREEN_STD_S, rms)), int(keep.sum()))


def read_video(path, body=True):
    """Clock readings and {marker: [(video time, pixel)]}. Keeps no image."""
    video = cv2.VideoCapture(str(path))
    if not video.isOpened():
        raise ValueError(f"Không mở được {path}")
    clock, seen = [], defaultdict(list)
    while True:
        ok, frame = video.read()
        if not ok:
            break
        t, gray = video.get(cv2.CAP_PROP_POS_MSEC) * 1e-3, cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        fast, slow = detect(gray, FAST), detect(gray, SLOW)
        if len(fast) == len(slow) == 1:
            clock.append((t, *fast, *slow))
        for marker, pixel in (detect(gray, BODY) if body else {}).items():
            seen[marker].append((t, pixel))
    video.release()
    return np.array(clock).reshape(-1, 3), seen


# Geometry

def place(pose, points):
    """Points of the frame that sits at pose (x, y, yaw), in the outer frame."""
    c, s = np.cos(pose[2]), np.sin(pose[2])
    return np.asarray(points, float) @ np.array([[c, s], [-s, c]]) + np.asarray(pose[:2])


def unplace(pose, points):
    c, s = np.cos(pose[2]), np.sin(pose[2])
    return (np.asarray(points, float) - np.asarray(pose[:2])) @ np.array([[c, -s], [s, c]])


def to_odom(floor, robot_floor_pose, odom_pose):
    return place(odom_pose, unplace(robot_floor_pose, floor))


def fit_pose(inner, outer):
    """Pose of the inner frame that best puts its points on the outer ones, and the RMS that is left."""
    a, b = np.asarray(inner, float), np.asarray(outer, float)
    da, db = a - a.mean(0), b - b.mean(0)
    yaw = np.arctan2((da[:, 0] * db[:, 1] - da[:, 1] * db[:, 0]).sum(), (da * db).sum())
    pose = (*(b.mean(0) - place((0, 0, yaw), a.mean(0)[None])[0]), yaw)
    return tuple(float(v) for v in pose), float(np.sqrt(((place(pose, a) - b)**2).sum(1).mean()))


def below(seen, camera_xy, camera_height, height):
    """Point under a marker at this height, from where its ray meets the floor."""
    return camera_xy + (seen - np.asarray(camera_xy)) * (camera_height - height) / camera_height


def floor_map(config, pixels):
    """Pixel to floor function, and its RMS error at check markers that the fit did not use."""
    fit, checks = config["floor_markers"], config["check_markers"]
    if not any(row.get("height_m", 0) > .5 for row in checks.values()):
        raise ValueError("check_markers cần ít nhất một mã có height_m trên 0,5 m để kiểm tra độ cao camera")
    if missing := [m for m in [*fit, *checks] if m not in pixels]:
        raise ValueError(f"Video không thấy mã {missing} trên sàn")
    lens = config.get("lens")

    def straight(points):
        points = np.asarray(points, float).reshape(-1, 1, 2)
        if lens:
            matrix = np.array(lens["matrix"], float)
            points = cv2.undistortPoints(points, matrix, np.array(lens["distortion"], float), P=matrix)
        return points
    h, _ = cv2.findHomography(straight([pixels[m] for m in fit]), np.array(list(fit.values()), float))
    if len(fit) < 4 or h is None:
        raise ValueError("floor_markers cần ít nhất 4 mã không thẳng hàng")

    def to_floor(points, height):
        floor = cv2.perspectiveTransform(straight(points), h).reshape(-1, 2)
        return below(floor, np.array(config["camera_xy"], float), config["camera_height_m"], height)
    error = [to_floor([pixels[m]], row.get("height_m", 0))[0] - row["xy"] for m, row in checks.items()]
    return to_floor, float(np.sqrt((np.square(error).sum(1)).mean()))


def between_marks(marks, events):
    """{person: (video times 0.1 s apart, xy)}. Straight between two marks, still between two events on one mark."""
    if unknown := {m for _, m, _ in events} - set(marks):
        raise ValueError(f"Vạch không có trong san.yaml: {', '.join(sorted(map(str, unknown)))}")
    people = defaultdict(list)
    for person, mark, t in events:
        people[person].append((float(t), mark))
    result = {}
    for person, rows in people.items():
        rows.sort()
        times, xy = np.array([t for t, _ in rows]), np.array([marks[m] for _, m in rows], float)
        grid = times[0] + .1 * np.arange(int((times[-1] - times[0]) * 10 + 1e-6) + 1)
        keep = np.zeros(len(grid), bool)
        for (a, first), (b, second) in zip(rows, rows[1:]):
            if b - a <= STEP_LIMIT_S or first == second:
                keep |= (grid >= a - 1e-9) & (grid <= b + 1e-9)
        result[person] = grid[keep], np.stack([np.interp(grid, times, xy[:, k]) for k in (0, 1)], 1)[keep]
    return result


# Session and runs

def load_run(run):
    run = Path(run)
    meta = read_json(run / "run.json")
    if meta["moving"]:
        raise ValueError(f"{run.name}: chỉ hỗ trợ lượt có robot đứng yên")
    report = read_json(run / "check.json") if (run / "check.json").is_file() else check_run(run)
    if not report.get("odom_pose"):
        raise ValueError(f"{run.name}: check.json không có odom_pose")
    return meta, report


def floor_config(run):
    path = Path(run).parent / "san.yaml"
    if not path.is_file():
        raise ValueError(f"Thiếu {path}")
    return yaml.safe_load(path.read_text())


def matrix(transform):
    t, q = transform.translation, transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    result = np.eye(4)
    result[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    result[:3, 3] = t.x, t.y, t.z
    return result


def robot_pose(run):
    """Robot pose on the floor from raw LiDAR points on poles at measured places.

    The first call of a session writes session.json. Later ones only tell how far the robot has moved since.
    """
    run = Path(run)
    _, report = load_run(run)
    config = floor_config(run)
    poles, radius, guess = np.array(config["poles"], float), config["pole_radius_m"], config["robot_guess"]
    if len(poles) < 3:
        raise ValueError("Cần ít nhất 3 cọc")
    static, scans = {}, []
    for topic, _, msg in read_bag(run, ["/tf_static", "/scan"]):
        if topic == "/scan":
            scans.append(msg)
        else:
            static |= {tf.child_frame_id.strip("/"): (tf.header.frame_id.strip("/"), matrix(tf.transform)) for tf in msg.transforms}
    laser, frame = np.eye(4), scans[0].header.frame_id.strip("/")
    while frame != "base_footprint":
        if frame not in static:
            raise ValueError(f"/tf_static không nối {scans[0].header.frame_id} với base_footprint")
        frame, step = static[frame]
        laser = step @ laser
    size = min(len(s.ranges) for s in scans)
    ranges = np.array([s.ranges[:size] for s in scans], float)
    ranges[~np.isfinite(ranges) | (ranges < scans[0].range_min) | (ranges > scans[0].range_max)] = np.nan
    good = np.isfinite(ranges).mean(0) > .5
    distance = np.nanmedian(ranges[:, good], 0)
    bearing = (scans[0].angle_min + scans[0].angle_increment * np.arange(size))[good]

    def to_base(points):
        return (np.c_[points, np.zeros(len(points)), np.ones(len(points))] @ laser.T)[:, :2]
    points = to_base(np.stack([distance * np.cos(bearing), distance * np.sin(bearing)], 1))
    expected, found = unplace([guess[0], guess[1], np.radians(guess[2])], poles), []
    for k, pole in enumerate(expected):
        near = np.linalg.norm(points - pole, axis=1) < .35
        if near.sum() < 3:
            raise ValueError(f"LiDAR không thấy cọc {k + 1} tại {poles[k].tolist()}")
        rays = np.stack([np.cos(bearing[near]), np.sin(bearing[near])], 1).mean(0)
        found.append(to_base((rays / np.linalg.norm(rays) * (distance[near].min() + radius))[None])[0])
    pose, rms = fit_pose(found, poles)
    left = np.linalg.norm(place(pose, found) - poles, axis=1)
    if left.max() > .05:
        raise ValueError(f"Các cọc lệch nhau tới {100 * left.max():.0f} cm. Đo lại cọc, hoặc sửa robot_guess trong san.yaml")
    noise = max(rms, .01)
    session = {"robot_floor_pose": list(pose), "rms_m": rms, "xy_std_m": noise,
               "yaw_std_rad": float(noise / np.sqrt(((np.array(found) - np.mean(found, 0))**2).sum())),
               "odom_pose": report["odom_pose"], "run": run.name}
    path = run.parent / "session.json"
    if not path.is_file():
        write_json(path, session)
        return {**session, "moved": None}
    shift = np.array(pose) - read_json(path)["robot_floor_pose"]
    return {**session, "moved": [float(np.hypot(*shift[:2])), float(abs(wrap(shift[2])))]}


def save(run, tracks, clock, method, position_std, details):
    """tracks: {person: (video times, floor xy)}. Keeps what lies inside the run and adds its uncertainty."""
    run = Path(run)
    meta, report = load_run(run)
    path = run.parent / "session.json"
    if not path.is_file():
        raise ValueError(f"Thiếu {path}. Ghi lượt hieu_chuan rồi chạy reference.py pose")
    session, rows, coverage, speeds = read_json(path), [], {}, []
    robot = np.array(session["robot_floor_pose"])
    for person in meta["people"]:
        video, floor = tracks.get(person, (np.zeros(0), np.zeros((0, 2))))
        ns = clock.ns(video)
        inside = (ns >= meta["started_ns"]) & (ns <= meta["ended_ns"])
        ns, floor = ns[inside], floor[inside]
        bins = max(1, int((meta["ended_ns"] - meta["started_ns"]) * 1e-8))
        coverage[person] = round(len(np.unique((ns - meta["started_ns"]) // 10**8)) / bins, 3)
        if len(ns) < 3:
            continue
        t = (ns - ns[0]) * 1e-9
        # Speed over 0.2 s, so that pixel noise does not look like walking.
        ahead, behind = (np.stack([np.interp(t + s, t, floor[:, k]) for k in (0, 1)], 1) for s in (.1, -.1))
        speed = np.linalg.norm(ahead - behind, axis=1) / np.maximum(np.minimum(t + .1, t[-1]) - np.maximum(t - .1, 0), 1e-3)
        speeds += speed.tolist()
        reach = np.linalg.norm(floor - robot[:2], axis=1)
        std = np.sqrt(position_std**2 + BODY_STD_M**2 + (speed * clock.std_s)**2 + session["xy_std_m"]**2
                      + (reach * session["yaw_std_rad"])**2)
        odom = to_odom(floor, robot, report["odom_pose"])
        rows += [(int(n), person, *np.round([*f, *o, s], 4)) for n, f, o, s in zip(ns, floor, odom, std)]
    warnings = [f"{p}: chỉ có vị trí chuẩn trong {100 * c:.0f}% lượt" for p, c in coverage.items() if c < .5]
    moved = np.array(report["odom_pose"]) - session["odom_pose"]
    if np.hypot(*moved[:2]) > STILL_M or abs(wrap(moved[2])) > STILL_RAD:
        warnings.append("odom khác lúc hiệu chuẩn. Nếu robot bị chạm hoặc dời, ghi lại hieu_chuan cho các lượt này")
    with open(run / "reference.csv", "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["stamp_ns", "person", "floor_x", "floor_y", "x", "y", "std_m"])
        writer.writerows(sorted(rows))
    summary = {"run": run.name, "method": method, "coverage": coverage, "warnings": warnings,
               "std_m": {"median": float(np.median([r[-1] for r in rows])), "max": float(max(r[-1] for r in rows))} if rows else None,
               "parts": {"position_m": position_std, "body_m": BODY_STD_M, "robot_xy_m": session["xy_std_m"],
                         "robot_yaw_rad": session["yaw_std_rad"], "clock_s": clock.std_s,
                         "clock_at_p95_speed_m": float(np.percentile(speeds, 95) * clock.std_s) if speeds else None},
               "clock_frames": clock.frames, "clock_drift_ppm": round(1e6 * (clock.rate - 1), 1), **details}
    write_json(run / "reference.json", summary)
    return summary


def started(runs):
    return read_json(Path(runs[0]) / "run.json")["started_ns"]


def ceiling(video, runs):
    config = floor_config(runs[0])
    readings, seen = read_video(video)
    clock = fit_clock(*readings.T, started(runs))
    to_floor, rms = floor_map(config, {m: np.median([p for _, p in rows], 0) for m, rows in seen.items()})
    tracks = {}
    for person, row in config["people"].items():
        if rows := seen.get(row["marker"]):
            tracks[person] = np.array([t for t, _ in rows]), to_floor([p for _, p in rows], row["height_m"])
    return [save(run, tracks, clock, "ceiling", rms, {"floor_rms_m": rms}) for run in runs]


def marks(video, events, runs):
    config = floor_config(runs[0])
    with open(events, newline="") as handle:
        rows = [(row["person"], row["mark"], float(row["video_s"])) for row in csv.DictReader(handle)]
    tracks = between_marks(config["marks"], rows)
    readings, _ = read_video(video, body=False)
    clock = fit_clock(*readings.T, started(runs))
    return [save(run, tracks, clock, "marks", MARK_STD_M, {}) for run in runs]


def show_clock():
    name = "Dong ho (q de thoat)"
    cv2.namedWindow(name, cv2.WINDOW_NORMAL)
    cv2.setWindowProperty(name, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
    while cv2.waitKey(5) & 0xff != ord("q"):
        cv2.imshow(name, clock_image(time.time()))
    cv2.destroyAllWindows()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("clock")
    one = commands.add_parser("marker")
    one.add_argument("id", type=int, choices=range(50), metavar="0..49")
    one.add_argument("--output", type=Path, required=True)
    commands.add_parser("pose").add_argument("run", type=Path)
    for name in ("ceiling", "marks"):
        one = commands.add_parser(name)
        one.add_argument("video", type=Path)
        if name == "marks":
            one.add_argument("events", type=Path)
        one.add_argument("runs", type=Path, nargs="+")
    args = parser.parse_args()
    try:
        if args.command == "clock":
            show_clock()
        elif args.command == "marker":
            # The white border is part of the marker.
            image = cv2.copyMakeBorder(marker_image(BODY, args.id, 1200), 200, 200, 200, 200, cv2.BORDER_CONSTANT, value=255)
            cv2.imwrite(str(args.output), image)
        elif args.command == "pose":
            found = robot_pose(args.run)
            x, y, yaw = found["robot_floor_pose"]
            print(f"Robot ở ({x:.3f}, {y:.3f}) m, hướng {np.degrees(yaw):.2f}°. Các cọc lệch {100 * found['rms_m']:.1f} cm (RMS)")
            if found["moved"]:
                print(f"So với session.json: dịch {100 * found['moved'][0]:.1f} cm, xoay {np.degrees(found['moved'][1]):.2f}°. "
                      "session.json giữ nguyên. Xóa file đó nếu muốn đo lại từ đầu")
        else:
            made = ceiling(args.video, args.runs) if args.command == "ceiling" else marks(args.video, args.events, args.runs)
            for row in made:
                std = row["std_m"]
                print(f"{row['run']}: " + (f"sai số 1σ {100 * std['median']:.1f} cm, lớn nhất {100 * std['max']:.1f} cm, "
                      f"phủ {row['coverage']}" if std else "không có vị trí chuẩn trong lượt này"))
                for line in row["warnings"]:
                    print(f"  LƯU Ý: {line}")
    except (ValueError, KeyError, OSError) as error:
        sys.exit(f"LỖI: {error}")
