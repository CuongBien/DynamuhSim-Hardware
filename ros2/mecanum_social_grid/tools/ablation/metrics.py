"""Forecast and closed-loop measures. Numpy only. The report prints DEFINITIONS, so keep them true to the code."""

from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.distance import cdist

SECOND = 10**9
STEP_NS = 10**8
AHEAD = np.arange(1, 13) * STEP_NS
MISSING, HOLD, VELOCITY, MODEL = range(4)  # what a configuration had for a person
SPACING_NS = 55_000_000  # the node skips frames closer than this
GATE_M = 0.60
FRESH_NS = 600_000_000  # the MPPI critic drops older grids
GAP_NS = 500_000_000  # longest hole in the reference
NEW_NS = 800_000_000
LEFT_NS = 2 * SECOND  # unseen for longer: the next sighting is a new appearance
WALK, STILL = 0.30, 0.15  # m/s
SEPARATION, CLEAR = 0.65, 0.73  # V3 separation, and the same with its 0.08 m hysteresis
HALF_LENGTH, HALF_WIDTH, BODY = 0.1275, 0.110, 0.30
REACTIONS = ("YIELD", "STOP", "LEFT", "RIGHT", "BACK", "GO", "GO_LEFT", "GO_RIGHT", "SIDE_LEFT", "SIDE_RIGHT", "ASIDE")

DEFINITIONS = {
    "cửa sổ": "Một người tại một thời điểm t. t lấy từ mốc của /perception/fused_objects đã ghi, cách nhau ít nhất 55 ms, "
              "không phụ thuộc model. Vị trí chuẩn phải phủ từ t − 0,4 s đến t + 1,2 s và không trống quá 0,5 s.",
    "ghép người": "Tại t, vị trí của từng cấu hình được ghép với vị trí chuẩn theo tổng khoảng cách nhỏ nhất, tối đa 0,6 m. "
                  "Dùng dự báo mới nhất không quá 0,6 s, đúng giới hạn tuổi lưới của MPPI. Nếu dự báo có mốc cũ hơn t thì "
                  "đọc đúng thời điểm trên đường dự báo; đoạn vượt 1,2 s kéo dài theo bước cuối.",
    "tập chung": "Các cửa sổ mà mọi cấu hình trong bảng đều có dự báo. ADE và FDE chính tính trên tập này.",
    "tập đủ": "Các cửa sổ mà mọi cấu hình đều biết vị trí người. Cấu hình không có dự báo được chấm như người đứng yên, "
              "vì đó là thứ node ghi lên lưới. Dùng cho người mới.",
    "không có dự báo": "Số cửa sổ bộ hợp nhất thấy người nhưng cấu hình không có đường dự báo: chưa đủ lịch sử "
                       "(node giữ người đứng yên) hoặc không có người đó trong đầu ra.",
    "ADE": "Trung bình khoảng cách giữa dự báo và vị trí chuẩn ở 12 mốc 0,1 đến 1,2 s.",
    "FDE": "Khoảng cách đó tại đúng 0,4, 0,8 hoặc 1,2 s. P90 FDE là phân vị 90 trên các cửa sổ.",
    "đi thẳng": "Vận tốc chuẩn trong 0,4 s trước t và trong đoạn 0,8 đến 1,2 s sau t đều từ 0,3 m/s, lệch hướng tối đa 15°.",
    "rẽ": "Như trên, lệch hướng từ 45° trở lên.",
    "dừng": "Trước t từ 0,3 m/s, đoạn 0,8 đến 1,2 s sau t dưới 0,15 m/s.",
    "người mới": "Trong 0,8 s đầu từ khi bộ hợp nhất thấy người. Nhóm này chồng lên các nhóm chuyển động.",
    "đổi ID": "Số lần ID của cùng một người thật thay đổi, khi hai lần thấy cách nhau không quá 2 s. ID cũ được giữ chừng nào "
              "nó còn trong đầu ra và cách người đó không quá 0,6 m, như CLEAR-MOT.",
    "thời gian chờ": "Từ lúc bộ hợp nhất thấy người đến cửa sổ đầu tiên có dự báo bất kỳ, và có dự báo của model "
                     "(đủ 8 mốc lịch sử). Người đi khỏi trước khi có dự báo được đếm riêng.",
    "khung bị rớt": "Tin của bộ hợp nhất cách lưới trước ít nhất 55 ms mà node không phát lưới nào cho nó: bị từ chối, quá cũ hoặc bị tin "
                    "mới hơn chen qua. Tin cách dưới 55 ms bị node bỏ qua có chủ ý nên không tính.",
    "độ nhảy": "Khoảng cách trung bình giữa hai dự báo liên tiếp của một người (cách nhau không quá 0,3 s) tại cùng thời "
               "điểm tương lai. Chỉ tính cặp cửa sổ thuộc tập chung.",
    "suy luận": "Thời gian gọi model cho mọi người trong một khung, đo khi chạy riêng từng cấu hình.",
    "tuổi lưới": "Từ mốc đo đến lúc lưới sẵn sàng: độ trễ nhận trong bag cộng thời gian xử lý của node trên máy chạy công cụ.",
    "RAM": "RSS cao nhất của tiến trình (gồm Python, ROS và dữ liệu phát lại), và phần tăng thêm khi nạp model.",
    "cảnh vòng kín": "Robot ảo bắt đầu tại vị trí robot trong bag, chạy thẳng tới trước bằng MPPI thật trong 6 s. Người đi "
                     "đúng quỹ đạo chuẩn và không phản ứng với robot. Không có vật cản tĩnh. Lưới được phát đúng thời điểm "
                     "ghi trong bag.",
    "xung đột thật": "Nếu robot chạy như khi không có ai thì tâm robot sẽ cách người dưới 0,65 m. Cảnh có khoảng cách này "
                     "từ 0,65 đến 0,73 m không tính vào hai tỉ lệ dưới.",
    "khoảng hở nhỏ nhất": "Trong cảnh có xung đột thật: khoảng cách nhỏ nhất từ mép thân robot đến vòng tròn bán kính 0,30 m "
                          "quanh người. Số âm nghĩa là đã lấn vào vòng tròn, kể cả khi robot đã dừng và người trong bag đi xuyên qua nó.",
    "va chạm": "Mép thân robot lấn vào vòng tròn bán kính 0,30 m quanh người trong lúc robot còn chạy từ 0,05 m/s. Người trong bag "
               "đi xuyên qua robot đã dừng thì không tính. Tính trên mọi cảnh.",
    "bỏ sót xung đột": "Cảnh có xung đột thật mà robot chưa ra quyết định YIELD, STOP, LEFT hoặc RIGHT nào trước thời điểm "
                       "lẽ ra vào vùng 0,65 m.",
    "phản ứng sớm": "Trong các cảnh có xung đột và không bị bỏ sót: từ quyết định đầu tiên đến lúc lẽ ra vào vùng 0,65 m.",
    "nhường nhầm": "Cảnh không có xung đột (luôn cách từ 0,73 m) mà robot vẫn ra một trong bốn quyết định trên.",
    "độ giật": "RMS của đạo hàm bậc hai vận tốc lệnh (vx, vy) ở 20 Hz, trước velocity_smoother.",
    "quãng đường": "Robot ảo tiến được bao xa theo tuyến trong 6 s. Càng gần quãng đường khi không có người thì càng ít bị cản.",
    "số lần dừng": "Số lần tốc độ xuống dưới 0,05 m/s sau khi đã từ 0,10 m/s trở lên.",
    "lần phát lại": "Mỗi lượt được phát lại theo thời gian thực bằng ros2 bag play --clock qua đúng bộ theo dõi LiDAR và bộ hợp nhất của "
                    "robot, chỉ từ /tf, /tf_static, /scan và /perception/human_detections. Mỗi lần phát là một chuỗi riêng cho mọi cấu hình. "
                    "Các bảng chính gộp mọi lần phát. Dao động là hiệu giữa lần cao nhất và lần thấp nhất.",
    "lịch sử chuẩn": "Cùng mốc thời gian, nhưng mọi người nằm đúng ở vị trí chuẩn, mỗi người một ID. Chỉ tính cửa sổ mà mọi cấu hình có đủ "
                     "8 mốc lịch sử ở cả hai nguồn. Sai số còn lại là của model và của chính vị trí chuẩn.",
    "KTC 95%": "Bootstrap phân vị: lấy lại mẫu cả lượt chạy, giữ mọi cửa sổ và mọi lần phát lại của lượt đó. Chỉ có khi còn từ 2 lượt.",
}


# Reference

@dataclass
class Reference:
    t: np.ndarray  # ns
    xy: np.ndarray

    def at(self, t):
        """Positions at t (ns). NaN outside the reference and inside its holes."""
        t = np.atleast_1d(np.asarray(t, np.int64))
        i = np.searchsorted(self.t, t, "right") - 1
        inside = (t >= self.t[0]) & (t <= self.t[-1])
        after = np.minimum(np.maximum(i, 0) + 1, len(self.t) - 1)
        inside &= (self.t[after] - self.t[np.maximum(i, 0)] <= GAP_NS) | (self.t[np.maximum(i, 0)] == t)
        out = np.stack([np.interp(t - self.t[0], self.t - self.t[0], self.xy[:, k]) for k in (0, 1)], -1)
        out[~inside] = np.nan
        return out

    def usable(self, t):
        return bool(np.isfinite(self.at(np.arange(t - 4 * STEP_NS, t + AHEAD[-1] + 1, STEP_NS // 2))).all())


def motion(reference, t):
    past, now, later, end = reference.at(np.array([t - 4 * STEP_NS, t, t + 8 * STEP_NS, t + 12 * STEP_NS]))
    before, after = (now - past) / .4, (end - later) / .4
    a, b = np.linalg.norm(before), np.linalg.norm(after)
    if a < WALK:
        return "other"
    if b < STILL:
        return "stop"
    if b < WALK:
        return "other"
    angle = np.degrees(np.arccos(np.clip(before @ after / (a * b), -1, 1)))
    return "straight" if angle <= 15 else "turn" if angle >= 45 else "other"


# Forecasts at a window

@dataclass
class Frame:
    """One published output. people holds (ID, MISSING..MODEL, 13 x 2 path starting at stamp)."""

    stamp: int
    people: list


def along(path, seconds):
    """Path read at these times after its stamp, extended with its last step."""
    path, u = np.asarray(path, float), np.asarray(seconds, float) / .1
    i = np.clip(np.floor(u).astype(int), 0, len(path) - 2)
    return path[i] + (path[i + 1] - path[i]) * (u - i)[..., None]


def pair(positions, truth):
    """Truth index -> position index, smallest total distance within GATE_M. NaN truth never matches."""
    if not len(positions) or not len(truth):
        return {}
    d = cdist(truth, positions)
    ok = np.isfinite(d) & (d <= GATE_M)
    i, j = linear_sum_assignment(np.where(ok, d, 1e3))
    return {int(a): int(b) for a, b in zip(i, j) if ok[a, b]}


def newest(stamps, t):
    i = int(np.searchsorted(stamps, t, "right")) - 1
    return i if i >= 0 and t - stamps[i] <= FRESH_NS else None


def anchors(stamps, start, end):
    out = []
    for t in stamps:
        if start <= t <= end and (not out or t - out[-1] >= SPACING_NS):
            out.append(t)
    return out


def dropped(stamps, published):
    """(messages that were due for a grid, those that got none), from the stamps of all messages and of all grids."""
    published, last, due, lost = set(published), None, 0, 0
    for stamp in sorted(set(stamps)):
        if stamp in published:
            due, last = due + 1, stamp
        elif last is None or stamp - last >= SPACING_NS:
            due, lost, last = due + 1, lost + 1, stamp
    return due, lost


@dataclass
class Run:
    """What does not depend on the configuration: windows, motion groups and when the perception saw whom."""

    name: str
    references: dict
    times: list
    seen: np.ndarray = None  # people x times
    since: np.ndarray = None  # ns since the current appearance
    usable: np.ndarray = None
    group: np.ndarray = None
    truth: np.ndarray = None  # people x times x 12 x 2
    now: np.ndarray = None  # people x times x 2

    def __post_init__(self):
        people, n = list(self.references.values()), len(self.times)
        self.usable = np.array([[r.usable(t) for t in self.times] for r in people]).reshape(len(people), n)
        self.group = np.array([[motion(r, t) if ok else "" for t, ok in zip(self.times, row)]
                               for r, row in zip(people, self.usable)], dtype="U8").reshape(len(people), n)
        self.now = np.array([r.at(self.times) for r in people]).reshape(len(people), n, 2)
        self.truth = np.array([[r.at(t + AHEAD) for t in self.times] for r in people]).reshape(len(people), n, 12, 2)

    def look(self, sightings):
        """sightings: Frame per recorded fused message, with everybody the fusion called a person."""
        seen = np.zeros(self.usable.shape, bool)
        stamps = np.array([f.stamp for f in sightings], np.int64)
        for k, t in enumerate(self.times):
            i = newest(stamps, t)
            if i is not None and stamps[i] == t:
                for person in pair([p[2][0] for p in sightings[i].people], self.now[:, k]):
                    seen[person, k] = True
        self.seen, self.since = seen, np.full(seen.shape, -1, np.int64)
        for person, row in enumerate(seen):
            start = last = None
            for k in np.flatnonzero(row):
                if last is None or self.times[k] - last > LEFT_NS:
                    start = self.times[k]
                last = self.times[k]
                self.since[person, k] = last - start
        return self


@dataclass
class Scores:
    """One configuration on one run, people x times."""

    status: np.ndarray
    error: np.ndarray  # x 12, m. A held person is scored as standing still
    ids: list = field(default_factory=list)  # per person: (t, ID)
    path: dict = field(default_factory=dict)  # (person, time index) -> (stamp, path)


def score(run, frames):
    shape = run.usable.shape
    out = Scores(np.zeros(shape, int), np.full((*shape, 12), np.nan), [[] for _ in range(shape[0])])
    stamps = np.array([f.stamp for f in frames], np.int64)
    for k_t, t in enumerate(run.times):
        i = newest(stamps, t)
        if i is None:
            continue
        frame, late = frames[i], (t - stamps[i]) * 1e-9
        now = [along(path, late) for _, _, path in frame.people]
        for person, j in pair(now, run.now[:, k_t]).items():
            key, status, path = frame.people[j]
            before = out.ids[person][-1] if out.ids[person] else (0, None)
            still = t - before[0] <= LEFT_NS and any(
                k == before[1] and np.linalg.norm(p - run.now[person, k_t]) <= GATE_M for (k, _, _), p in zip(frame.people, now))
            out.ids[person].append((t, before[1] if still else key))
            out.status[person, k_t] = status
            out.path[person, k_t] = int(stamps[i]), path
            out.error[person, k_t] = np.linalg.norm(along(path, late + np.arange(1, 13) * .1) - run.truth[person, k_t], axis=1)
    return out


def id_switches(scores):
    return sum(b != a and u - t <= LEFT_NS for row in scores.ids for (t, a), (u, b) in zip(row, row[1:]))


def waits(run, scores):
    """Per appearance: seconds to the first forecast and to the first model forecast, None if it never came."""
    out = []
    for since, seen, status in zip(run.since, run.seen, scores.status):
        starts = [*np.flatnonzero(seen & (since == 0)), len(run.times)]
        for a, b in zip(starts, starts[1:]):
            first = []
            for level in (VELOCITY, MODEL):
                hits = [k for k in range(a, b) if seen[k] and status[k] >= level]
                first.append((run.times[hits[0]] - run.times[a]) * 1e-9 if hits else None)
            out.append(first)
    return out


def jumps(run, scores, common):
    """Mean distance between consecutive forecasts at the same future times."""
    out = []
    for person, row in enumerate(common):
        for a, b in zip(range(len(row) - 1), range(1, len(row))):
            if not (row[a] and row[b]):
                continue
            (t, old), (u, new) = scores.path[person, a], scores.path[person, b]
            if 0 < u - t <= 3 * STEP_NS:
                shift = (u - t) * 1e-9
                k = np.arange(0, 1.2 - shift + 1e-9, .1)
                out.append(float(np.linalg.norm(along(new, k) - along(old, k + shift), axis=1).mean()))
    return out


# Bootstrap over runs

class Bootstrap:
    """The same resampled runs for every measure, so differences between configurations are paired."""

    def __init__(self, runs, repeats=2000, seed=0):
        self.runs = runs
        picks = np.random.default_rng(seed).integers(0, runs, (repeats, runs)) if runs else np.zeros((repeats, 0), int)
        self.weights = np.stack([np.bincount(p, minlength=runs) for p in picks]).astype(np.float32)

    def __call__(self, values, run, quantile=None):
        """(value, low, high, windows, runs). quantile None gives the mean."""
        values, run = np.asarray(values, float), np.asarray(run, int)
        present = len(np.unique(run))
        if not len(values):
            return None, None, None, 0, 0
        # The smallest value with this share of the windows at or below it, here and in every draw.
        value = values.mean() if quantile is None else np.percentile(values, quantile, method="inverted_cdf")
        if present < 2:
            return float(value), None, None, len(values), present
        if quantile is None:
            total = self.weights @ np.bincount(run, values, self.runs)
            count = self.weights @ np.bincount(run, minlength=self.runs)
            draws = total[count > 0] / count[count > 0]
        else:
            order = np.argsort(values)
            values, run, draws = values[order], run[order], []
            for chunk in np.array_split(self.weights, 20):
                mass = np.cumsum(chunk[:, run], axis=1)
                chosen = mass[:, -1] > 0
                target = quantile / 100 * mass[chosen, -1:]
                draws.append(values[(mass[chosen] < target).sum(1)])
            draws = np.concatenate(draws)
        low, high = np.percentile(draws, [2.5, 97.5])
        return float(value), float(low), float(high), len(values), present

    def gain(self, values, base, run):
        """How many percent the mean of values is below the mean of base on the same windows: (value, low, high, windows, runs)."""
        values, base, run = np.asarray(values, float), np.asarray(base, float), np.asarray(run, int)
        present = len(np.unique(run))
        if not len(values) or base.sum() <= 0:
            return None, None, None, len(values), present
        value = 100 * (1 - values.sum() / base.sum())
        if present < 2:
            return float(value), None, None, len(values), present
        a, b = (self.weights @ np.bincount(run, v, self.runs) for v in (values, base))
        low, high = np.percentile(100 * (1 - a[b > 0] / b[b > 0]), [2.5, 97.5])
        return float(value), float(low), float(high), len(values), present


# Closed loop

def clearance(robot, people):
    """Robot outline (x, y, yaw rows) to the 0.30 m circle around each person (people x steps x 2)."""
    offset = people - robot[None, :, :2]
    c, s = np.cos(robot[:, 2]), np.sin(robot[:, 2])
    local = np.stack([c * offset[..., 0] + s * offset[..., 1], -s * offset[..., 0] + c * offset[..., 1]], -1)
    outside = np.maximum(np.abs(local) - [HALF_LENGTH, HALF_WIDTH], 0)
    return np.linalg.norm(outside, axis=-1) - BODY


def closest(robot, people):
    return np.linalg.norm(people - robot[None, :, :2], axis=-1)


def scene_scores(alone, robot, speed, actions, people, dt=.05):
    """alone: poses of the robot with nobody around. robot, speed, actions: the closed loop at the same steps."""
    free = np.nanmin(np.where(np.isfinite(closest(alone, people)), closest(alone, people), np.inf), axis=0)
    conflict, clear = bool(free.min() < SEPARATION), bool(free.min() >= CLEAR)
    reacted = np.isin(actions, REACTIONS)
    entry = int(np.argmax(free < SEPARATION)) if conflict else None
    gaps = np.where(np.isfinite(clearance(robot, people)), clearance(robot, people), np.inf).min(0)
    second = np.diff(speed[:, :2], n=2, axis=0) / dt**2
    stops, moving = 0, False
    for v in np.linalg.norm(speed[:, :2], axis=1):
        if v >= .10:
            moving = True
        elif v < .05 and moving:
            stops, moving = stops + 1, False
    return {"conflict": conflict, "clear": clear, "free_distance_m": float(free.min()),
            "min_gap_m": float(gaps.min()), "collided": bool(((gaps < 0) & (np.linalg.norm(speed[:, :2], axis=1) >= .05)).any()),
            "missed": bool(conflict and not reacted[:entry].any()),
            "false_yield": bool(clear and reacted.any()),
            "lead_s": float((entry - np.argmax(reacted)) * dt) if conflict and reacted[:entry].any() else None,
            "jerk_mps3": float(np.sqrt((second**2).sum(1).mean())), "stops": stops,
            "travel_m": float(robot[-1, 0] - robot[0, 0])}
