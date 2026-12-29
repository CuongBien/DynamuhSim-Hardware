"""Recorded people for drive_scenes() of test/check_optimizer.py: the real MPPI and critic, nothing sent to a robot.

A virtual robot starts where the recorded robot stands and drives straight ahead. People follow their reference tracks
and never react to it. Forecasts reach the critic when the node published them.
"""

from pathlib import Path
import sys
import tempfile

import numpy as np

import metrics as m

STEPS, STEP_NS = 120, 50_000_000  # 6 s at 20 Hz
SETTLE_NS = m.SECOND  # histories and filters fill before the first scene
CENTRE = np.array([1.5, 0.0])  # of the 6 m grid, in the frame of the robot at the start


def turn(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


def cut(head, every_s):
    """Scenes of one run: start time, robot pose there and everybody's positions around it at each step."""
    references = [m.Reference(*rows) for rows in head["reference"].values()]
    base = np.array([row[1:] for row in head["base"]], float)
    out = []
    for start in range(head["started"] + SETTLE_NS, head["ended"] - STEPS * STEP_NS + 1, round(every_s * m.SECOND)):
        x, y, yaw = base[np.argmin(np.abs(base[:, 0] - start)), 1:]
        times = start + np.arange(STEPS) * STEP_NS
        people = np.array([(r.at(times) - [x, y]) @ turn(yaw) for r in references]).reshape(-1, STEPS, 2)
        # Somebody must be known for the whole scene, and nobody inside the separation before it begins.
        if np.isfinite(people).all((1, 2)).any() and not (np.linalg.norm(people[:, 0], axis=1) < m.SEPARATION).any():
            out.append({"run": head["run"], "scenario": head["scenario"], "start": start,
                        "start_s": round((start - head["started"]) / m.SECOND, 3), "pose": (x, y, yaw), "people": people})
    return out


def serialized(stamp, paths, sent=(), covs=None):
    """Grid of these paths and the forecasts sent with it, in the frame of the scene. covs: the grid of dual."""
    from mecanum_social_grid.msg import TrackForecast
    from rclpy.serialization import serialize_message
    from stgcnn_core import DUAL, STEP_NS as grid_step, raster
    from stgcnn_node import grid_message
    from std_msgs.msg import Header

    origin, costs, _ = raster(CENTRE, paths, covs, with_mask=False)
    header = Header(frame_id="odom")
    header.stamp.sec, header.stamp.nanosec = divmod(int(stamp), 10**9)
    grid = grid_message(header, origin, costs, grid_step if covs is None else DUAL.step_ns)
    for key, path, v, turning, more in sent:
        person = TrackForecast(id=key, x=path[:, 0].tolist(), y=path[:, 1].tolist(), vx=float(v[0]), vy=float(v[1]), turning=turning)
        if more is not None:
            mean, cov, person.standing, *scenarios = more
            for paths_ in scenarios:
                person.scenario_x, person.scenario_y = paths_.reshape(-1, 2).T.tolist()
            person.mean_x, person.mean_y = mean.T.tolist()
            person.cov_xx, person.cov_xy, person.cov_yy = cov[:, 0, 0].tolist(), cov[:, 0, 1].tolist(), cov[:, 1, 1].tolist()
        grid.forecasts.append(person)
    return serialize_message(grid)


def arriving(scene, frames, delay_ns):
    """The newest grid that arrived since the last control step, or b""."""
    out, used = [], None
    ready = np.array([f["published"] + delay_ns for f in frames], np.int64)
    x, y, yaw = scene["pose"]

    def local(xy):
        return ((np.asarray(xy, float) - [x, y]) @ turn(yaw)).astype(np.float32)

    def local_cov(cov):
        return turn(yaw).T @ cov @ turn(yaw)
    for k in range(STEPS):
        i = int(np.searchsorted(ready, scene["start"] + k * STEP_NS, "right")) - 1
        if i < 0 or i == used:
            out.append(b"")
            continue
        used, frame = i, frames[i]
        sent = [(key, local(path), np.array([vx, vy]) @ turn(yaw), turning,
                 more and (local(more[0]), local_cov(more[1]), more[2], *map(local, more[3:]))) for key, path, vx, vy, turning, more in frame["sent"]]
        if frame["spread"] is None:
            out.append(serialized(frame["stamp"], [local(path) for _, _, path in frame["people"]], sent))
        else:
            paths, covs = frame["spread"]
            out.append(serialized(frame["stamp"], local(paths), sent, local_cov(covs)))
    return out


def work(task):
    """All configurations on the scenes of some runs. Saves one row per configuration, scene and seed."""
    from replay import load, save

    pkg = Path(__file__).resolve().parents[2]
    sys.path[:0] = [str(pkg / "test"), str(pkg / "scripts")]
    from check_optimizer import critic_parameters, drive_scenes
    from dynamuhsim_control.social import DEFAULT_WEIGHT

    scenes = [scene for folder in task["runs"] for scene in cut(load(Path(folder) / "head.pkl"), task["every_s"])]
    rows, seeds = [], range(task["seeds"])
    with tempfile.TemporaryDirectory() as folder:
        def drive(veto, jobs):
            path = Path(folder) / "probe.yaml"
            critic_parameters(path, task["drive"] == "mecanum", "predictive", DEFAULT_WEIGHT, veto, "/ablation/grid")
            return drive_scenes(task["program"], path, jobs) if scenes else {}
        # With nobody around the robot does the same in every scene, so once per seed is enough.
        start = 1_800_000_000 * m.SECOND
        nobody = [serialized(start + k * STEP_NS - 10**8, []) for k in range(STEPS)]
        alone = drive(False, [(f"alone-{seed}", seed, start, nobody) for seed in seeds])
        for seed in seeds:
            poses, speeds, _ = alone[f"alone-{seed}"] if scenes else (None,) * 3
            if scenes:
                nothing = np.full((1, STEPS, 2), np.nan)
                empty = m.scene_scores(poses, poses, speeds, np.full(STEPS, "BASE"), nothing)
                rows += [{"configuration": "alone", **{k: scenes[0][k] for k in ("run", "scenario", "start_s")}, "seed": seed, **empty}]
        for name, veto, source in task["configurations"]:
            mine = {f"{s['run']}|recorded" for s in scenes}
            found = {key: run for path in source for key, run in load(path)["runs"].items() if key in mine}

            def jobs():
                """One scene at a time: its grids take 20 MB, and all scenes together did not fit in a Jetson."""
                for i, s in enumerate(scenes):
                    sent = arriving(s, found[f"{s['run']}|recorded"]["frames"], task["delay_ns"])
                    for seed in seeds:
                        yield f"{i}-{seed}", seed, s["start"], sent
            results = drive(veto, jobs())
            for i, scene in enumerate(scenes):
                for seed in seeds:
                    rows.append({"configuration": name, **{k: scene[k] for k in ("run", "scenario", "start_s")}, "seed": seed,
                                 **m.scene_scores(alone[f"alone-{seed}"][0], *results[f"{i}-{seed}"], scene["people"])})
    save(task["out"], rows)
