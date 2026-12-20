"""E08.2E runtime robustness integration tests for compiled rgbd_obstacle_cloud_node."""
from pathlib import Path
import os
import struct
import subprocess
import time

import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from tf2_msgs.msg import TFMessage


WS_ROOT = Path(os.environ.get("DYNAMUHSIM_TEST_WS", "/home/wina_robot/dynamuhsim_ros2_ws"))
NODE_BIN = WS_ROOT / "install/dynamuhsim_navigation/lib/dynamuhsim_navigation/rgbd_obstacle_cloud_node"


@pytest.fixture(scope="module", autouse=True)
def _rclpy_session():
    if not rclpy.ok():
        rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def _make_cloud(stamp_msg, frame_id: str, points):
    msg = PointCloud2()
    msg.header.stamp = stamp_msg
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = len(points)
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * len(points)
    msg.is_dense = False
    buf = bytearray(12 * len(points))
    for i, (x, y, z) in enumerate(points):
        struct.pack_into("<fff", buf, i * 12, x, y, z)
    msg.data = bytes(buf)
    return msg


def _unpack_xyz(msg: PointCloud2):
    offs = {f.name: f.offset for f in msg.fields}
    pts = []
    for i in range(0, len(msg.data), msg.point_step):
        x, y, z = struct.unpack_from("<fff", msg.data, i + offs["x"])
        pts.append((x, y, z))
    return pts


def _corridor_scene_optical(include_obstacle: bool = True, include_flash: bool = False):
    """Build synthetic D435i optical-frame cloud: floor + optional persistent box + optional 1-frame glint."""
    pts = []
    # Floor at base_footprint z=0 => optical y = +0.170, z = distance
    for z_fwd in [0.5 + 0.08 * i for i in range(25)]:
        for x_right in [-0.6 + 0.06 * j for j in range(21)]:
            pts.append((x_right, 0.170, z_fwd))
    # Persistent small obstacle at x_bf=1.0 (z_opt=0.925), height 0.10m (y_opt=0.07..0.12)
    if include_obstacle:
        for z_fwd in [0.90, 0.93, 0.96]:
            for x_right in [-0.04, 0.0, 0.04]:
                for y_down in [0.06, 0.09, 0.12]:
                    pts.append((x_right, y_down, z_fwd))
    # Transient glare flash far to left (x_right=-0.45, z_opt=1.50, height ~0.20m)
    if include_flash:
        for z_fwd in [1.48, 1.51, 1.54]:
            for x_right in [-0.48, -0.45, -0.42]:
                for y_down in [-0.05, -0.02, 0.01]:
                    pts.append((x_right, y_down, z_fwd))
    return pts


@pytest.mark.skipif(not NODE_BIN.exists(), reason="rgbd_obstacle_cloud_node binary not built")
def test_rgbd_node_robustness_lifecycle():
    ns = "/e082e_test"
    proc = subprocess.Popen(
        [
            str(NODE_BIN),
            "--ros-args",
            "-r", f"__ns:={ns}",
            "-p", f"input_topic:={ns}/points_in",
            "-p", "use_depth_image:=false",
            "-p", f"obstacles_topic:={ns}/obstacles_out",
            "-p", f"clearing_topic:={ns}/clearing_out",
            "-p", f"diagnostics_topic:={ns}/diagnostics",
            "-p", "target_frame:=e082e_base_footprint",
            "-p", "max_rate_hz:=30.0",
            "-p", "watchdog_hz:=10.0",
            "-p", "startup_grace_sec:=0.3",
            "-p", "camera_timeout_sec:=0.45",
            "-p", "stale_clear_delay_sec:=0.85",
            "-p", "min_valid_input_points:=100",
            "-p", "min_valid_input_ratio:=0.1",
            "-p", "max_obstacle_points:=500",
            "-p", "temporal_consistency_enabled:=true",
            "-p", "temporal_window_sec:=0.8",
            "-p", "publish_empty_on_fault:=false",
            "-p", "clear_voxels_on_sustained_loss:=false",
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )

    node = rclpy.create_node("e082e_test_harness")
    obs_msgs = []
    clr_msgs = []
    diag_msgs = []

    try:
        qos_rel = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        qos_tf = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        in_pub = node.create_publisher(PointCloud2, f"{ns}/points_in", qos_rel)
        tf_pub = node.create_publisher(TFMessage, "/tf_static", qos_tf)
        tf_dyn_pub = node.create_publisher(TFMessage, "/tf", 10)
        obs_sub = node.create_subscription(PointCloud2, f"{ns}/obstacles_out", obs_msgs.append, qos_rel)
        clr_sub = node.create_subscription(PointCloud2, f"{ns}/clearing_out", clr_msgs.append, qos_rel)
        diag_sub = node.create_subscription(DiagnosticArray, f"{ns}/diagnostics", diag_msgs.append, 10)

        def spin_until(pred, timeout: float = 2.5):
            end = time.time() + timeout
            while time.time() < end and not pred():
                rclpy.spin_once(node, timeout_sec=0.02)
            if not pred():
                print("LIFECYCLE DEBUG DIAGS:", [s.message for d in diag_msgs for s in d.status],
                      "OBS:", len(obs_msgs), "CLR:", len(clr_msgs))
            assert pred()

        # Wait for full pub/sub discovery and first watchdog diagnostic (proves DDS graph is live)
        spin_until(
            lambda: in_pub.get_subscription_count() > 0
            and obs_sub.get_publisher_count() > 0
            and clr_sub.get_publisher_count() > 0
            and diag_sub.get_publisher_count() > 0
            and len(diag_msgs) >= 1,
            timeout=5.0,
        )

        tf_msg = TransformStamped()
        tf_msg.header.stamp = node.get_clock().now().to_msg()
        tf_msg.header.frame_id = "e082e_base_footprint"
        tf_msg.child_frame_id = "e082e_cam_optical"
        tf_msg.transform.translation.x = 0.075
        tf_msg.transform.translation.y = 0.0
        tf_msg.transform.translation.z = 0.170
        tf_msg.transform.rotation.x = -0.5
        tf_msg.transform.rotation.y = 0.5
        tf_msg.transform.rotation.z = -0.5
        tf_msg.transform.rotation.w = 0.5
        tf_pub.publish(TFMessage(transforms=[tf_msg]))
        tf_dyn_pub.publish(TFMessage(transforms=[tf_msg]))
        t_tf = time.time() + 0.15
        while time.time() < t_tf:
            rclpy.spin_once(node, timeout_sec=0.02)

        # 1) Frame 1 with obstacle -> RECOVERING state, nothing published yet (fail-safe confirm)
        obs_msgs.clear()
        clr_msgs.clear()
        diag_msgs.clear()
        in_pub.publish(_make_cloud(node.get_clock().now().to_msg(), "e082e_cam_optical",
                                   _corridor_scene_optical(include_obstacle=True, include_flash=False)))
        spin_until(lambda: any("RECOVERING" in s.message for d in diag_msgs for s in d.status))
        assert len(obs_msgs) == 0 and len(clr_msgs) == 0

        # 2) Frame 2 with persistent obstacle + new 1-frame flash -> HEALTHY, obstacle survives, 1-frame flash suppressed
        time.sleep(0.05)
        obs_msgs.clear()
        clr_msgs.clear()
        diag_msgs.clear()
        in_pub.publish(_make_cloud(node.get_clock().now().to_msg(), "e082e_cam_optical",
                                   _corridor_scene_optical(include_obstacle=True, include_flash=True)))
        spin_until(
            lambda: len(clr_msgs) >= 1
            and len(obs_msgs) >= 1
            and any(s.level == DiagnosticStatus.OK and "HEALTHY" in s.message
                    for d in diag_msgs for s in d.status)
        )
        pts_obs = _unpack_xyz(obs_msgs[-1])
        assert len(pts_obs) > 0
        assert all(p[2] >= 0.028 for p in pts_obs)
        assert all(abs(p[1]) < 0.20 for p in pts_obs)  # flash at y=+0.45 never emitted

        # 3) All-NaN / low-valid-depth washout -> stops publishing obstacles_out so CollisionMonitor stops + WARN
        time.sleep(0.05)
        obs_msgs.clear()
        clr_msgs.clear()
        diag_msgs.clear()
        nan_pts = [(float("nan"), float("nan"), float("nan"))] * 400
        in_pub.publish(_make_cloud(node.get_clock().now().to_msg(), "e082e_cam_optical", nan_pts))
        spin_until(
            lambda: any("DEGRADED_LOW_VALID_DEPTH" in s.message for d in diag_msgs for s in d.status)
        )
        assert len(obs_msgs) == 0 and len(clr_msgs) == 0

        # 4) Sustained camera loss -> stops publishing obstacles_out & no fake clearing sweep + ERROR
        obs_msgs.clear()
        clr_msgs.clear()
        diag_msgs.clear()
        spin_until(
            lambda: any(s.level == DiagnosticStatus.ERROR and "CAMERA_LOST" in s.message
                        for d in diag_msgs for s in d.status),
            timeout=2.5,
        )
        assert len(obs_msgs) == 0 and len(clr_msgs) == 0

        # 5) Camera recovery -> requires 2 valid frames (RECOVERING -> HEALTHY) before resuming output
        diag_msgs.clear()
        in_pub.publish(_make_cloud(node.get_clock().now().to_msg(), "e082e_cam_optical",
                                   _corridor_scene_optical(include_obstacle=True, include_flash=False)))
        spin_until(lambda: any("RECOVERING" in s.message for d in diag_msgs for s in d.status))
        assert len(obs_msgs) == 0

        time.sleep(0.05)
        diag_msgs.clear()
        in_pub.publish(_make_cloud(node.get_clock().now().to_msg(), "e082e_cam_optical",
                                   _corridor_scene_optical(include_obstacle=True, include_flash=False)))
        spin_until(
            lambda: len(obs_msgs) >= 1
            and len(clr_msgs) >= 1
            and any(s.level == DiagnosticStatus.OK and "HEALTHY" in s.message
                    for d in diag_msgs for s in d.status)
        )
    finally:
        node.destroy_node()
        proc.terminate()
        try:
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            proc.kill()


@pytest.mark.skipif(not NODE_BIN.exists(), reason="rgbd_obstacle_cloud_node binary not built")
def test_rgbd_node_depth_image_z16_mode():
    ns = "/e082f_z16_test"
    proc = subprocess.Popen(
        [
            str(NODE_BIN),
            "--ros-args",
            "-r", f"__ns:={ns}",
            "-p", "use_depth_image:=true",
            "-p", "enable_ground_grid:=true",
            "-r", f"/traversability/local_grid:={ns}/ground_out",
            "-r", f"/traversability/edge_evidence:={ns}/edge_out",
            "-p", f"depth_image_topic:={ns}/depth_raw",
            "-p", f"depth_info_topic:={ns}/camera_info",
            "-p", "depth_stride:=2",
            "-p", f"obstacles_topic:={ns}/obstacles_out",
            "-p", f"clearing_topic:={ns}/clearing_out",
            "-p", f"diagnostics_topic:={ns}/diagnostics",
            "-p", "target_frame:=z16_base_footprint",
            "-p", "max_rate_hz:=30.0",
            "-p", "min_valid_input_points:=100",
            "-p", "temporal_consistency_enabled:=true",
            "-p", "temporal_window_sec:=1.0",
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )

    node = rclpy.create_node("e082f_z16_harness")
    obs_msgs = []
    clr_msgs = []
    diag_msgs = []
    ground_msgs = []

    try:
        qos_rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        qos_tf = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        img_pub = node.create_publisher(Image, f"{ns}/depth_raw", qos_rel)
        info_pub = node.create_publisher(CameraInfo, f"{ns}/camera_info", qos_rel)
        tf_pub = node.create_publisher(TFMessage, "/tf_static", qos_tf)
        tf_dyn_pub = node.create_publisher(TFMessage, "/tf", 10)
        obs_sub = node.create_subscription(PointCloud2, f"{ns}/obstacles_out", obs_msgs.append, qos_rel)
        clr_sub = node.create_subscription(PointCloud2, f"{ns}/clearing_out", clr_msgs.append, qos_rel)
        diag_sub = node.create_subscription(DiagnosticArray, f"{ns}/diagnostics", diag_msgs.append, 10)
        node.create_subscription(OccupancyGrid, f"{ns}/ground_out", ground_msgs.append, 5)

        def spin_until(pred, timeout: float = 3.0):
            end = time.time() + timeout
            while time.time() < end and not pred():
                rclpy.spin_once(node, timeout_sec=0.02)
            if not pred():
                print("DEBUG DIAGS:", [s.message for d in diag_msgs for s in d.status],
                      "OBS:", len(obs_msgs), "CLR:", len(clr_msgs))
            assert pred()

        spin_until(
            lambda: img_pub.get_subscription_count() > 0
            and info_pub.get_subscription_count() > 0
            and obs_sub.get_publisher_count() > 0
            and clr_sub.get_publisher_count() > 0
            and diag_sub.get_publisher_count() > 0
            and len(diag_msgs) >= 1,
            timeout=5.0,
        )

        tf_msg = TransformStamped()
        tf_msg.header.stamp = node.get_clock().now().to_msg()
        tf_msg.header.frame_id = "z16_base_footprint"
        tf_msg.child_frame_id = "z16_cam_optical"
        tf_msg.transform.translation.x = 0.075
        tf_msg.transform.translation.y = 0.0
        tf_msg.transform.translation.z = 0.170
        tf_msg.transform.rotation.x = -0.5
        tf_msg.transform.rotation.y = 0.5
        tf_msg.transform.rotation.z = -0.5
        tf_msg.transform.rotation.w = 0.5
        tf_pub.publish(TFMessage(transforms=[tf_msg]))

        # Build synthetic 160x120 16UC1 depth image: lower rows = floor (z_bf=0), center box = 1.0m at z_bf=0.10m
        w, h = 160, 120
        fx = fy = 200.0
        cx, cy = 80.0, 60.0
        info = CameraInfo()
        info.width = w
        info.height = h
        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]

        buf = bytearray(w * h * 2)
        for v in range(h):
            for u in range(w):
                d_mm = 0
                if 54 <= v <= 74 and 70 <= u <= 90:
                    # center low obstacle (~1.0 m away, y_opt = [-0.03, +0.07] -> z_bf = [0.10, 0.20])
                    d_mm = 1000
                elif v >= 78:
                    # floor plane at y_opt = +0.170 => z_m = 0.170 * fy / (v - cy)
                    y_px = v - cy
                    z_m = 0.170 * fy / y_px
                    if 0.4 <= z_m <= 2.8:
                        d_mm = int(round(z_m * 1000.0))
                struct.pack_into("<H", buf, (v * w + u) * 2, d_mm)

        def publish_depth():
            stamp = node.get_clock().now().to_msg()
            tf_msg.header.stamp = stamp
            tf_dyn_pub.publish(TFMessage(transforms=[tf_msg]))
            info.header.stamp = stamp
            info.header.frame_id = "z16_cam_optical"
            img = Image()
            img.header.stamp = stamp
            img.header.frame_id = "z16_cam_optical"
            img.height = h
            img.width = w
            img.encoding = "16UC1"
            img.is_bigendian = False
            img.step = w * 2
            img.data = bytes(buf)
            info_pub.publish(info)
            t_wait_info = time.time() + 0.03
            while time.time() < t_wait_info:
                rclpy.spin_once(node, timeout_sec=0.01)
            img_pub.publish(img)

        t_tf = time.time() + 0.25
        while time.time() < t_tf:
            rclpy.spin_once(node, timeout_sec=0.02)

        publish_depth()
        spin_until(lambda: any("RECOVERING" in s.message for d in diag_msgs for s in d.status))

        time.sleep(0.05)
        obs_msgs.clear()
        clr_msgs.clear()
        diag_msgs.clear()
        publish_depth()
        spin_until(
            lambda: len(obs_msgs) >= 1
            and len(clr_msgs) >= 1
            and any(s.level == DiagnosticStatus.OK and "HEALTHY" in s.message
                    for d in diag_msgs for s in d.status)
        )
        pts = _unpack_xyz(obs_msgs[-1])
        assert len(pts) > 0
        assert all(0.028 <= p[2] <= 0.32 for p in pts)
        # RECOVERING publishes an unknown grid first. Check the ground grid
        # paired with the accepted depth exposure, not that startup message.
        exposure = obs_msgs[-1].header.stamp
        spin_until(lambda: any(g.header.stamp == exposure for g in ground_msgs))
        ground = next(g for g in reversed(ground_msgs) if g.header.stamp == exposure)
        assert ground.info.origin.position.x == pytest.approx(-0.60)
        assert ground.header.frame_id == "z16_base_footprint"
        assert 0 in ground.data  # Actually observed floor remains usable.
        assert -1 in ground.data  # The camera's unobserved area stays unknown.
    finally:
        node.destroy_node()
        proc.terminate()
        try:
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            proc.kill()
