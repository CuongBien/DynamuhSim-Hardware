"""RViz view of the paths actually rasterized, with time labels and model status."""

import numpy as np
from geometry_msgs.msg import Point
from rclpy.duration import Duration
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from stgcnn_core import STEP_NS

CURRENT = (0.12, 0.95, 0.64, 1.0)
FUTURE = (1.0, 0.55, 0.12, 1.0)
FAR = (0.85, 0.35, 1.0, 0.9)
UNSEEN = (0.55, 0.65, 1.0, 0.8)


def ellipse(marker, cov):
    """Outline containing half of the forecast probability."""
    values, vectors = np.linalg.eigh(np.asarray(cov, float))
    marker.scale.x, marker.scale.y = (float(2 * np.sqrt(1.386 * v)) for v in np.maximum(values, 1e-6))
    yaw = np.arctan2(vectors[1, 0], vectors[0, 0])
    marker.pose.orientation.z, marker.pose.orientation.w = float(np.sin(yaw / 2)), float(np.cos(yaw / 2))


def markers(header, state, radius):
    result = MarkerArray(markers=[Marker(header=header, action=Marker.DELETEALL)])

    def point(xy, height):
        return Point(x=float(xy[0]), y=float(xy[1]), z=height)

    def create(key, ns, kind, width, color):
        marker_id = (int(key) + 2**31) % 2**32 - 2**31
        m = Marker(header=header, id=marker_id, ns=ns, type=kind)
        m.lifetime = Duration(seconds=0.30).to_msg()
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = width
        m.color.r, m.color.g, m.color.b, m.color.a = color
        result.markers.append(m)
        return m

    def text(key, ns, xy, height, caption, color, size=0.14):
        m = create(key, ns, Marker.TEXT_VIEW_FACING, size, color)
        m.pose.position = point(xy, height)
        m.text = caption
        return m

    base = state.get("base_xy", [0, 0])
    moving = sum(not row["held"] for row in state["tracks"])
    mode = state.get("mode", "shadow")
    route = "MPPI input: /social/grid" if mode == "mppi" else "SHADOW - observe only"
    if state.get("source") == "synthetic":
        route = "SYNTHETIC INPUT - real ONNX - no Nav2/motors"
    health = state.get("health", "LIVE")
    timing = (f"age {state.get('age_ms', 0):.0f} ms | compute {state.get('compute_ms', 0):.1f} ms"
              if health == "LIVE" else "No fresh prediction")
    source = ""
    if state.get("source") == "yolo_rgbd":
        source = f"YOLO + aligned depth | 3D people: {state.get('detections', 0)}\n"
    elif state.get("source") == "fused":
        source = f"LiDAR + YOLO-RGBD EKF Fusion | active tracks: {state.get('detections', 0)}\n"
    elif state.get("source") == "depth":
        source = "Depth geometry | unclassified objects\n"
    step_s = state.get("step_ns", STEP_NS) / 1e9
    profile = state.get("social_profile", "full52")
    model = {"cv": "Constant velocity", "tutr": "TUTR", "imm": "Kalman CV+CT"}.get(state.get("model"), "Social-STGCNN")
    seen_s, horizon_s = state.get("history_s", 7 * step_s), state.get("horizon_s", 12 * step_s)
    dual = profile in ("dual", "near_far", "jmid", "jmid_risk")
    caption = (
        f"{source}"
        f"{model} {profile} | {'TensorRT GPU' if state.get('backend') == 'tensorrt' else 'CPU reference'} | {route}\n"
        f"{health} | AI moving: {moving} | held: {len(state['tracks']) - moving} | warming: {state.get('warming', 0)}\n"
        f"{seen_s:.1f} s observed -> {horizon_s:.1f} s ahead{' | joint diffusion, 20 scenarios' if profile.startswith('jmid') else ' | Full52 + far STGCNN, 5 channels' if profile == 'near_far' else ' | Full52 + ETH, 5 channels' if dual else ''}\n"
        f"{timing}\n"
        + ("GRAY: observed | GREEN: now | ORANGE: predicted | ellipses: where 50 % of people end up"
           if dual else "GRAY: observed | GREEN: now | ORANGE: predicted | discs: occupancy radius")
    )
    text(0, "dashboard", [base[0], base[1] + 2.5], 0.4, caption,
         (1.0, 1.0, 1.0, 1.0) if health == "LIVE" else FUTURE, 0.13)

    if state.get("social_planning") == "predictive":
        d = state.get("decision")
        version = "V4" if dual else "V3"
        label = f"{version} | waiting for MPPI"
        if d:
            label = f"{version} {d['action']} | target {d['target_speed_mps']:.2f} m/s"
            if d["track_id"]:
                label += (f" | #{d['track_id']} {d['hypothesis']} | TTC {d['ttc_s']:.2f} s"
                          f" | TCPA {d['tcpa_s']:.2f} s | DCPA {d['dcpa_m']:.2f} m")
            left = d.get("person_left_probability", -1.0)
            if left >= 0:
                side, chance = ("LEFT", left) if left >= 0.5 else ("RIGHT", 1 - left)
                label += (f"\nperson will be on robot's {side} ({chance:.0%})"
                          f" | conflict {d['conflict_probability']:.0%}")
        text(0, "behavior", [base[0], base[1] + 1.9], 0.4, label, CURRENT)
        positions = {int(row["id"]): row["xy"] for row in [*state["tracks"], *state.get("warming_tracks", []), *state.get("unseen", [])]}
        for motion in state["motion"]:
            xy = positions[motion["id"]]
            line = create(motion["id"], "recent_velocity", Marker.LINE_STRIP,
                          0.018, (0.3, 0.85, 1.0, 0.9))
            line.points = [point(xy, 0.08), point(
                [xy[0] + motion["vx"] * 3.5, xy[1] + motion["vy"] * 3.5], 0.08)]

    for row in state.get("warming_tracks", []):
        key, xy = row["id"], row["xy"]
        dot = create(key, "warming", Marker.SPHERE, 0.12, (1.0, 0.85, 0.1, 1.0))
        dot.pose.position = point(xy, 0.12)
        by_velocity = row.get("forecast_source") == "velocity"
        text(key, "warming_id", xy, 0.38, f"#{key} collecting {seen_s:.1f} s history"
             + (" | velocity forecast" if by_velocity else ""), (1.0, 0.85, 0.1, 1.0))
        if by_velocity:
            line = create(key, "warming_forecast", Marker.LINE_STRIP, 0.045, (1.0, 0.85, 0.1, 1.0))
            line.points = [point(p, 0.12) for p in [xy, *row["path"]]]

    for row in state.get("unseen", []):
        key, xy = row["id"], row["xy"]
        dot = create(key, "current", Marker.SPHERE, 0.14, UNSEEN)
        dot.pose.position = point(xy, 0.12)
        text(key, "id", xy, 0.45, f"#{key} out of sight - expected here", UNSEEN)
        line = create(key, "forecast", Marker.LINE_STRIP, 0.045, UNSEEN)
        line.points = [point(p, 0.12) for p in [xy, *row["path"]]]

    for row in state["tracks"]:
        key = row["id"]
        past = create(key, "history", Marker.LINE_STRIP, 0.035, (0.72, 0.78, 0.84, 1.0))
        past.points = [point(p, 0.06) for p in row["history"]]
        dot = create(key, "current", Marker.SPHERE, 0.14, CURRENT)
        dot.pose.position = point(row["xy"], 0.12)
        text(key, "id", row["xy"], 0.45,
             f"#{key} " + ("STILL - held at current position" if row["held"] else "AI forecast"), CURRENT)
        future = [row["xy"]] * 12 if row["held"] else row["nn"]
        if not row["held"]:
            line = create(key, "forecast", Marker.LINE_STRIP, 0.045, FUTURE)
            # The website draws only this line, so it holds the whole forecast. Its later part is purple in RViz.
            far = row.get("far", [])[1:]
            line.points = [point(p, 0.12) for p in [row["xy"], *future, *far]]
            line.colors = [ColorRGBA(r=r, g=g, b=b, a=a) for r, g, b, a in [FUTURE] * (1 + len(future)) + [FAR] * len(far)]
            dots = create(key, "forecast_samples", Marker.SPHERE_LIST, 0.07, FUTURE)
            dots.points = [point(p, 0.12) for p in future]
        if row.get("far") and not row["held"]:
            text(key, "intention_time", row["far"][-1], 0.23, f"+{horizon_s:.1f}s", FAR, 0.11)
        for step in (0, 3, 6, 9, 12):
            if step and row["held"]:
                continue
            xy = row["xy"] if step == 0 else future[step - 1]
            color = CURRENT if step == 0 else FUTURE
            zone = create(key, f"mask_{step}", Marker.CYLINDER, 2.0 * radius,
                          (*color[:3], 0.30 if step == 0 else 0.16))
            zone.pose.position = point(xy, 0.025 + step * 0.002)
            zone.scale.z = 0.01
            if step and row.get("cov"):
                ellipse(zone, row["cov"][step - 1])
            if step:
                text(key, f"time_{step}", xy, 0.23,
                     f"+{step * step_s:.1f}s", FUTURE, 0.11)

    if state.get("source") == "synthetic":
        robot = create(0, "demo_robot", Marker.CUBE, 0.25, (0.2, 0.65, 1.0, 1.0))
        robot.scale.y, robot.scale.z = 0.22, 0.12
        robot.pose.position = point(base, 0.06)
        text(0, "demo_robot_label", base, 0.3, "Robot reference (stationary)", (0.2, 0.65, 1.0, 1.0))
    return result
