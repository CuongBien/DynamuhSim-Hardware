"""Compare grid and V3 modes on fixed and moving synthetic scenes, real Jazzy MPPI, no driver or cmd_vel.

drive_scenes() runs the same MPPI on recorded people for tools/ablation, in simulated time.
"""
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np
import yaml
from rclpy.serialization import serialize_message
from std_msgs.msg import Header
from dynamuhsim_control.motion_config import apply_strafe_policy
from dynamuhsim_control.social import add_social_critic

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / "scripts"))
from imm_core import Config, Imm
from ros_predictor import MODELS
from stgcnn_core import PROFILES, ConstantVelocity, forecast
from stgcnn_node import grid_message, predictive_tracks


def turning_away(t):
    """Walk towards the route at 0.5 m/s, then bend away from it within 0.5 s from t = 0.9 s."""
    s = np.linspace(0, max(t, 0), 200)
    heading = np.pi / 2 - np.radians(115) * np.clip((s - .9) / .5, 0, 1)
    step = .5 * np.gradient(s) if t > 0 else np.zeros(200)
    return [1.2 + step @ np.cos(heading), -1.5 + min(t, 0) * .5 + step @ np.sin(heading)]


class KnowsTheTurn(ConstantVelocity):
    """Perfect predictor for turning_away(). Shows what V3 does with a right forecast, whatever the model."""

    frame = 0

    def __call__(self, history):
        t = self.frame * .05
        self.frame += 1
        return np.array([[turning_away(t + .1*k) for k in range(1, 13)]], np.float32)


def critic_parameters(path, omni, mode, weight, veto, topic):
    """Controller of the robot's own nav2_mecanum.yaml with the social critic, for the node of optimizer_probe."""
    cfg = yaml.safe_load((PKG.parent / "dynamuhsim_navigation/config/nav2_mecanum.yaml").read_text())
    apply_strafe_policy(cfg, omni)
    add_social_critic(cfg, weight, mode, veto)
    mppi = cfg["controller_server"]["ros__parameters"]["FollowPath"]
    mppi["SocialGridCritic"]["topic"] = topic
    path.write_text(yaml.safe_dump({"v3_probe": {"ros__parameters": {"FollowPath": mppi}}}))
    return mppi


def drive_scenes(program, params, scenes):
    """scenes: (name, seed, start ns, serialized grid or b"" for each 50 ms step).

    The robot starts at the origin at cruise speed on a straight route along x. Returns by name its x, y, yaw at every
    step, the commanded vx, vy, wz there, and the critic's decisions.
    """
    process = subprocess.Popen([str(program), "--scenes", "--ros-args", "--params-file", str(params), "--log-level", "fatal"],
                               stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    results = {}
    try:
        for name, seed, start, grids in scenes:
            process.stdin.write(f"scene {name} {seed} {start} {len(grids)}\n".encode()
                                + b"".join(b"%d\n" % len(g) + g + b"\n" for g in grids))
            process.stdin.flush()
            while (line := process.stdout.readline()) != f"SCENE {name}\n".encode():
                if not line:
                    raise EOFError(name)
            rows = [process.stdout.readline().split() for _ in grids]
            if process.stdout.readline() != b"END\n":
                raise EOFError(name)
            numbers = np.array([row[:6] for row in rows], float)
            results[name] = numbers[:, :3], numbers[:, 3:], np.array([row[6].decode() for row in rows])
        process.stdin.close()
        if process.wait(20):
            raise EOFError("exit")
    except (EOFError, BrokenPipeError) as error:
        process.kill()
        raise RuntimeError(f"optimizer_probe stopped at {error}: {process.stderr.read().decode(errors='replace')[-500:]}") from None
    return results


def probe(directory, predictor, omni, mode, y, vy, moving=False, away=False, veto=True):
    """moving returns first time below 0.35 m/s, closest distance, lowest and final speed, last time below, travel."""
    params = directory / "probe.yaml"
    mppi = critic_parameters(params, omni, mode, 6., veto, "/test/v3_grid")
    payload = directory / "sample.cdr"
    persons = []
    with payload.open("wb") as handle:
        for frame in range(111 if moving else 1):
            # A turn from +X to +Y 400 ms before the first exposure.
            def position(t):
                if away:
                    return turning_away(t)
                if moving and t < -.4:
                    return [1.2+vy*(t+.4), y-.4*vy]
                return [1.2, y+vy*t]

            if moving:
                persons.append(position(frame*.05+.15))
            history = {"1": np.array([position(t+frame*.05) for t in np.arange(-7, 1)*.1])}
            paths, _ = forecast(predictor, history, {})
            origin, costs, _ = predictor.raster(np.zeros(2), paths)
            grid = grid_message(Header(frame_id="odom"), origin, costs, predictor.profile.step_ns)
            if mode == "predictive":
                grid.forecasts = predictive_tracks(history, {}, {}, paths)
            handle.write(serialize_message(grid))
    Path(f"{payload}.xy").write_text("\n".join(f"{px} {py}" for px, py in persons))
    result = subprocess.run([sys.argv[1], str(payload), "moving" if moving else "fixed",
                             "--ros-args", "--params-file",
                             str(params), "--log-level", "warn"], stdout=subprocess.PIPE,
                            text=True, timeout=25, check=True)
    prefix = "MOVING " if moving else "RESULT "
    row = next(s for s in result.stdout.splitlines() if s.startswith(prefix))
    print(mppi["motion_model"], mode, y, vy, row, flush=True)
    fields = row.split()
    if moving:
        return list(map(float, fields[1:]))
    assert mode == "grid" or fields[-1] in ("model", "velocity", "none"), row
    return float(fields[2]), fields[3]


if __name__ == "__main__":
    if len(sys.argv) not in (2, 3) or sys.argv[2:] not in ([], *([n] for n, p in PROFILES.items() if p.predictive and not p.joint)) or int(os.getenv("ROS_DOMAIN_ID", "0")) <= 0:
        raise SystemExit("Use an unused ROS_DOMAIN_ID and pass the path to optimizer_probe, then optionally a profile of the V3 planner")
    os.environ.pop("ROS_LOCALHOST_ONLY", None)
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    profile = PROFILES[(sys.argv[2:] or ["full52"])[0]]
    predictor = (MODELS[profile.model](PKG / "model" / profile.filename, backend="cpu") if profile.filename
                 else Imm(Config.load(yaml.safe_load((PKG / "config/imm.yaml").read_text()))) if profile.name == "imm"
                 else ConstantVelocity())
    nav2 = yaml.safe_load((PKG.parent / "dynamuhsim_navigation/config/nav2_mecanum.yaml").read_text())
    top = nav2["controller_server"]["ros__parameters"]["FollowPath"]["vx_max"]
    with tempfile.TemporaryDirectory() as tmp:
        for omni in (False, True):
            base, _ = probe(Path(tmp), predictor, omni, "grid", -1.5, .5)
            crossing, action = probe(Path(tmp), predictor, omni, "predictive", -1.5, .5)
            away, clear = probe(Path(tmp), predictor, omni, "predictive", -1.5, -.5)
            early, passed = probe(Path(tmp), predictor, omni, "predictive", -.25, .5)
            assert action in ("YIELD", "STOP", "LEFT", "RIGHT")
            assert clear == passed == "KEEP"
            assert crossing + .08 < min(base, away, early)
            old = probe(Path(tmp), predictor, omni, "grid", -1.5, .5, moving=True)
            new = probe(Path(tmp), predictor, omni, "predictive", -1.5, .5, moving=True)
            # Afterwards it drives on: above 0.30 m/s when vx_max was 0.48, and in proportion since the demo speed of 0.30.
            assert 0 <= new[0] < 1.0 and new[1] > old[1] and new[3] > .30/.48*top
            # E3 leaves a real crossing alone. MPPI samples randomly: repeated runs differ by up to 0.05 m.
            plain = probe(Path(tmp), predictor, omni, "predictive", -1.5, .5, moving=True, veto=False)
            assert abs(new[0] - plain[0]) <= .10 and new[1] > plain[1] - .10
            # Someone about to turn away, forecast correctly: the robot gets further and keeps its distance.
            before = probe(Path(tmp), KnowsTheTurn(), omni, "predictive", 0, 0, moving=True, away=True, veto=False)
            after = probe(Path(tmp), KnowsTheTurn(), omni, "predictive", 0, 0, moving=True, away=True)
            assert after[1] > .80 and after[5] > before[5]
