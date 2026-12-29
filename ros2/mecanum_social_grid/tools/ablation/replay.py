"""Steps that need ROS, each in its own process: replay.py task.json

prepare    one bag -> the fused people each forecaster will see, as recorded and with added noise and lost frames
live       one bag played in real time through the robot's tracker and fusion, see live.py
forecast   the forecast node of one configuration on prepared runs, with the clock of the bag
"""

import csv
import json
import os
from pathlib import Path
import pickle
import resource
import sys
from time import perf_counter

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "dataset")]
import metrics

PERSON_CONFIDENCE = .25  # fused_points() of the node


def load(path):
    with open(path, "rb") as handle:
        return pickle.load(handle)


def save(path, value):
    with open(path, "wb") as handle:
        pickle.dump(value, handle, pickle.HIGHEST_PROTOCOL)


def reference(run):
    import numpy as np

    rows = {}
    with open(run / "reference.csv", newline="") as handle:
        for row in csv.DictReader(handle):
            rows.setdefault(row["person"], []).append((int(row["stamp_ns"]), float(row["x"]), float(row["y"])))
    out = {}
    for person, found in rows.items():
        found = sorted({t: (t, x, y) for t, x, y in found}.values())
        out[person] = np.array([r[0] for r in found], np.int64), np.array([r[1:] for r in found], float)
    return out


def save_reference(out, messages, references):
    """The same messages, but everybody is where the reference has them, with one ID and a fresh measurement.

    What a model still gets wrong with this history is not the fault of the sensors, the tracker or the fusion.
    """
    import numpy as np
    from dynamuhsim_perception_msgs.msg import FusedObject, FusedObjectArray
    from fusion import ns_of
    from rclpy.serialization import serialize_message

    people = [metrics.Reference(*rows) for rows in references.values()]
    stamps = np.array([ns_of(msg.header.stamp) for _, msg in messages], np.int64)
    now, before = (np.array([r.at(stamps - back) for r in people]).reshape(-1, len(stamps), 2) for back in (0, 2 * metrics.STEP_NS))
    covariance = np.diag(np.square([.02, .02, .1, .1])).ravel().tolist()
    rows = []
    for k, (ns, msg) in enumerate(messages):
        result = FusedObjectArray(header=msg.header)
        for i in np.flatnonzero(np.isfinite(now[:, k]).all(1)):
            o = FusedObject(id=int(i) + 1, class_id=1, class_name="person", tracking_state=1, motion_state=2, source_mask=1, radius=.25,
                            confidence=1.0, semantic_confidence=1.0, covariance=covariance, last_lidar_stamp=msg.header.stamp,
                            lidar_age_s=0.0, camera_age_s=-1.0)
            o.position.x, o.position.y = map(float, now[i, k])
            v = (now[i, k] - before[i, k]) / .2
            if np.isfinite(v).all():
                o.velocity.x, o.velocity.y = map(float, v)
            else:  # just appeared: the forecaster must not start from a velocity nobody knows
                o.covariance = np.diag([4e-4, 4e-4, 4.0, 4.0]).ravel().tolist()
            result.objects.append(o)
        rows.append((ns, serialize_message(result)))
    save(out / "reference.pkl", rows)


def sightings(messages):
    """Everybody the fusion called a person, by the same rule as the node."""
    from fusion import ns_of

    return [metrics.Frame(ns_of(msg.header.stamp), [
        (str(o.id), metrics.HOLD, [[o.position.x, o.position.y]] * 13) for o in msg.objects
        if o.tracking_state != 0 and o.class_id == 1 and o.semantic_confidence >= PERSON_CONFIDENCE]) for _, msg in messages]


def prepare(task):
    from common import read_json
    import fusion

    fusion.check_defaults(HERE.parents[2] / "dynamuhsim_perception")
    for run in map(Path, task["runs"]):
        prepare_run(run, read_json(run / "run.json"), Path(task["out"]) / run.name, task)


def prepare_run(run, meta, out, task):
    import numpy as np
    from check import read_bag
    from common import yaw_of
    import fusion
    from rclpy.serialization import serialize_message

    base, transforms, sensors, recorded = [], [], [], []
    for topic, ns, msg in read_bag(run, ["/tf", "/tf_static", fusion.LIDAR, fusion.CAMERA, fusion.FUSED]):
        if topic.startswith("/tf"):
            for tf in msg.transforms:
                if {tf.header.frame_id.strip("/"), tf.child_frame_id.strip("/")} & {"map", "world"}:
                    continue
                transforms.append((topic == "/tf_static", tf))
                if (tf.header.frame_id.strip("/"), tf.child_frame_id.strip("/")) == ("odom", "base_footprint"):
                    t = tf.transform
                    base.append((ns, fusion.ns_of(tf.header.stamp), t.translation.x, t.translation.y, yaw_of(t.rotation)))
        elif topic == fusion.FUSED:
            recorded.append((ns, msg))
        else:
            sensors.append((ns, topic, msg))
    if not base or not recorded:
        raise ValueError(f"{run.name}: bag thiếu odom -> base_footprint hoặc /perception/fused_objects")
    streams, repeat = {"recorded": recorded}, None
    for noise_cm, loss in task["conditions"]:
        disturb = fusion.Disturbance(noise_cm / 100, loss / 100, task["seed"], run.name)
        streams[f"{noise_cm}cm-{loss}%"] = fusion.refuse(task["fusion"], sensors, transforms, disturb)
        if not noise_cm and not loss:
            repeat = compare(recorded, streams["0cm-0%"])
    head = {"run": run.name, "source": run.name, "synthetic": bool(meta.get("synthetic")), "origin": meta.get("origin"),
            "cluster": meta.get("cluster", run.name), "scenario": meta["scenario"], "session": meta["session"],
            "people": meta["people"], "started": meta["started_ns"], "ended": meta["ended_ns"], "moving": meta["moving"],
            "base": base, "reference": reference(run), "sightings": sightings(recorded), "repeat": repeat}
    out.mkdir()
    save(out / "head.pkl", head)
    for name, messages in streams.items():
        save(out / f"{name}.pkl", [(ns, serialize_message(msg)) for ns, msg in messages])
    save_reference(out, recorded, head["reference"])


def compare(recorded, again):
    """How close the offline fusion comes to the recorded one, without added noise."""
    import numpy as np

    old = {f.stamp: f.people for f in sightings(recorded)}
    distance, missing, total = [], 0, 0
    for frame in sightings(again):
        if frame.stamp not in old:
            continue
        a, b = (np.array([p[2][0] for p in people]).reshape(-1, 2) for people in (old[frame.stamp], frame.people))
        found = metrics.pair(b, a)
        total, missing = total + len(a), missing + len(a) - len(found)
        distance += [float(np.linalg.norm(a[i] - b[j])) for i, j in found.items()]
    return {"people": total, "missing": missing, "p95_m": float(np.percentile(distance, 95)) if distance else None}


# Forecast node

class Clock:
    now_ns = 0

    def now(self):
        from rclpy.time import Time
        from rclpy.clock import ClockType
        return Time(nanoseconds=self.now_ns, clock_type=ClockType.ROS_TIME)


class Capture:
    """Stands in for a publisher."""

    def __init__(self, wanted):
        self.wanted, self.last = int(wanted), None

    def get_subscription_count(self):
        return self.wanted

    def publish(self, msg):
        self.last = msg


def timed(model, spent):
    """Same object, but every outermost call of the model adds its milliseconds to spent[0]."""
    kind, busy = type(model), []

    def wrap(name):
        def call(self, *args, **kwargs):
            if busy:
                return getattr(kind, name)(self, *args, **kwargs)
            busy.append(1)
            start = perf_counter()
            try:
                return getattr(kind, name)(self, *args, **kwargs)
            finally:
                busy.pop()
                spent[0] += 1000 * (perf_counter() - start)
        return call
    model.__class__ = type(kind.__name__, (kind,), {n: wrap(n) for n in ("__call__", "people", "observe") if hasattr(kind, n)})
    return model


def rss_mib():
    pages = int(Path("/proc/self/statm").read_text().split()[1])
    return pages * os.sysconf("SC_PAGE_SIZE") / 2**20


def scans_of(run):
    """(receive ns, scan) of the bag, and its static transforms, for social_lidar_movers."""
    from check import read_bag

    scans, static = [], []
    for topic, ns, msg in read_bag(run, ["/scan", "/tf_static"]):
        if topic == "/scan":
            scans.append((ns, "scan", msg))
        else:
            static += msg.transforms
    return scans, static


def forecast(task):
    sys.path.insert(0, task["scripts"])
    import numpy as np
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from dynamuhsim_perception_msgs.msg import FusedObjectArray
    from rclpy.serialization import deserialize_message
    from rclpy.time import Time
    from ros_predictor import load_predictor
    import stgcnn_node

    params = {"social_source": "fused", "social_mode": "mppi", "social_planning": "predictive", **task["parameters"]}
    args = [a for k, v in params.items() for a in ("-p", f"{k}:={str(v).lower() if isinstance(v, bool) else v}")]
    rclpy.init(args=["--ros-args", "--log-level", "error", *args])
    before = rss_mib()
    node = stgcnn_node.SocialForecast()
    walk = np.cumsum(np.full((2, 8, 2), .05), 1) + [[[0, 0]], [[0, 1]]]
    if params["social_profile"] in ("dual", "near_far", "jmid", "jmid_risk"):  # also takes the long histories, velocities and who is turning
        node.predict(walk, 4 * walk, np.full((2, 2), .5), np.zeros(2, bool))
    else:
        node.predict(walk)
    loaded = rss_mib() - before
    clock, spent = Clock(), [0.0]
    node.get_clock = lambda: clock
    timed(node.predict, spent)
    drawn = [None]

    def skip(center, paths, covs=None, with_mask=True):
        """The grid is drawn again for the closed loop, scores do not need it. Keep what dual wanted to draw."""
        drawn[0] = None if covs is None else (np.reshape(paths, (-1, 13, 2)), np.reshape(covs, (-1, 13, 2, 2)))
        return np.zeros(2), np.zeros((13, 1, 1), np.uint8), None
    if not task["measure"]:
        node.predict.raster = skip
    node.grid, node.status = Capture(True), Capture(True)
    node.mask, node.slice, node.paths = Capture(False), Capture(False), Capture(False)
    results = {"loaded_mib": loaded, "backend": node.predict.backend, "runs": {}}
    for folder in map(Path, task["runs"]):
        head = load(folder / "head.pkl")
        for condition in task["conditions"]:
            if getattr(node.predict, "stateful", False):  # nobody carries over from the run before
                raster, node.predict = node.predict.raster, timed(load_predictor(node.profile.name), spent)
                node.predict.raster = raster
            node.tf.clear()
            node.last_now = node.rejected = 0
            node.reset_stream()
            events = [(ns, "tf", (stamp, x, y, yaw)) for ns, stamp, x, y, yaw in head["base"]]
            events += [(ns, "fused", data) for ns, data in load(folder / f"{condition}.pkl")]
            if params.get("social_lidar_movers"):
                scans, static = scans_of(task["bags"][head["source"]])
                events += scans
                for tf in static:
                    node.tf.set_transform_static(tf, "bag")
            events.sort(key=lambda e: e[0])
            frames, stamps = [], []

            def advance(call):
                node.status.last = None
                spent[0] = 0.0
                call()
                if node.status.last is not None:
                    frames.append(output(json.loads(node.status.last.data), node.grid.last, clock.now_ns, spent[0], drawn[0]))
            for ns, kind, data in events:
                # The node's 10 ms timer, for messages that wait for odometry.
                while node.pending and clock.now_ns + 10**7 < ns:
                    clock.now_ns += 10**7
                    advance(node.process)
                clock.now_ns = ns
                if kind == "fused":
                    msg = deserialize_message(data, FusedObjectArray)
                    stamps.append(msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)
                    advance(lambda: node.receive(msg))
                    continue
                if kind == "scan":
                    node.receive_scan(data)
                    continue
                stamp, x, y, yaw = data
                tf = TransformStamped()
                tf.header.frame_id, tf.child_frame_id = "odom", "base_footprint"
                tf.header.stamp = Time(nanoseconds=stamp).to_msg()
                tf.transform.translation.x, tf.transform.translation.y = x, y
                tf.transform.rotation.z, tf.transform.rotation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2))
                node.tf.set_transform(tf, "bag")
            due, dropped = metrics.dropped(stamps, [f["stamp"] for f in frames])
            results["runs"][f"{head['run']}|{condition}"] = {"frames": frames, "rejected": node.rejected, "due": due, "dropped": dropped}
    results["peak_mib"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024
    save(task["out"], results)
    node.destroy_node()
    rclpy.shutdown()


def output(state, grid, now, infer_ms, spread=None):
    """What the planner and the grid got: per person the source of the forecast and the 13 points at 100 ms.

    dual also has spread, the paths and covariances of its grid at 200 ms, and in sent the 4.8 s for the V4 planner.
    """
    import numpy as np

    stamp = grid.header.stamp.sec * 10**9 + grid.header.stamp.nanosec
    # The status of dual lists its path every 200 ms. The message has the 100 ms that every model is scored on.
    dual = {str(f.id): np.stack([f.x, f.y], 1) for f in grid.forecasts if len(f.mean_x)}
    people = []
    for row in state["tracks"]:
        path = dual.get(str(row["id"]))
        if path is None:
            path = np.array([row["xy"], *([row["xy"]] * 12 if row["held"] else row["nn"])], np.float32)
        people.append((str(row["id"]), metrics.MODEL, path))
    for row in state["warming_tracks"]:
        velocity = row.get("forecast_source") == "velocity"
        path = dual.get(str(row["id"]))
        if path is None:
            path = np.array([row["xy"], *(row["path"] if velocity else [row["xy"]] * 12)], np.float32)
        people.append((str(row["id"]), metrics.VELOCITY if velocity else metrics.HOLD, path))
    sent = [(f.id, np.stack([f.x, f.y], 1), f.vx, f.vy, f.turning, (
        np.stack([f.mean_x, f.mean_y], 1), np.reshape(np.stack([f.cov_xx, f.cov_xy, f.cov_xy, f.cov_yy], 1), (-1, 2, 2)), f.standing,
        *([np.reshape(np.stack([f.scenario_x, f.scenario_y], 1), (-1, 13, 2)).astype(np.float32)] if len(f.scenario_x) else []))
        if len(f.mean_x) else None) for f in grid.forecasts]
    return {"stamp": stamp, "published": now, "people": people, "sent": sent, "spread": spread,
            "infer_ms": infer_ms if state["tracks"] or dual else None,
            "compute_ms": state["compute_ms"], "age_ms": (now - stamp) / 1e6 + state["compute_ms"]}


if __name__ == "__main__":
    job = json.loads(Path(sys.argv[1]).read_text())
    if job["step"] == "synthetic":
        import synthetic
        synthetic.write(job)
    elif job["step"] == "live":
        import live
        live.work(job)
    elif job["step"] == "closed_loop":
        import closed_loop
        closed_loop.work(job)
    else:
        {"prepare": prepare, "forecast": forecast}[job["step"]](job)
