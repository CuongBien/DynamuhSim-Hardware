"""Compare Full52 modes on fixed and moving synthetic scenes, real Jazzy MPPI, no driver or cmd_vel."""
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
from stgcnn_core import Predictor, forecast
from stgcnn_node import grid_message, predictive_tracks


def probe(directory, predictor, omni, mode, y, vy, moving=False):
    cfg = yaml.safe_load((PKG.parent / "dynamuhsim_navigation/config/nav2_mecanum.yaml").read_text())
    apply_strafe_policy(cfg, omni)
    add_social_critic(cfg, 6., mode)
    mppi = cfg["controller_server"]["ros__parameters"]["FollowPath"]
    mppi["SocialGridCritic"]["topic"] = "/test/v3_grid"
    params = directory / "probe.yaml"
    params.write_text(yaml.safe_dump({"v3_probe": {"ros__parameters": {"FollowPath": mppi}}}))
    payload = directory / "sample.cdr"
    with payload.open("wb") as handle:
        for frame in range(111 if moving else 1):
            # A turn from +X to +Y 400 ms before the first exposure.
            def position(t):
                if moving and t < -.4:
                    return [1.2+vy*(t+.4), y-.4*vy]
                return [1.2, y+vy*t]

            history = {"1": np.array([position(t+frame*.05) for t in np.arange(-7, 1)*.1])}
            paths, _ = forecast(predictor, history, {})
            origin, costs, _ = predictor.raster(np.zeros(2), paths)
            grid = grid_message(Header(frame_id="odom"), origin, costs, predictor.profile.step_ns)
            if mode == "predictive":
                grid.forecasts = predictive_tracks(history, paths)
            handle.write(serialize_message(grid))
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
    return float(fields[2]), fields[3]


if __name__ == "__main__":
    if len(sys.argv) != 2 or int(os.getenv("ROS_DOMAIN_ID", "0")) <= 0:
        raise SystemExit("Use an unused ROS_DOMAIN_ID and pass the path to optimizer_probe")
    os.environ.pop("ROS_LOCALHOST_ONLY", None)
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    predictor = Predictor(PKG / "model/stgcnn.onnx", backend="cpu")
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
            assert 0 <= new[0] < 1.0 and new[1] > old[1] and new[3] > .30
