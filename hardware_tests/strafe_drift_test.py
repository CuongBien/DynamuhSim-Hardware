#!/usr/bin/python3
"""Đo lệch hướng trên sàn: tiến, lùi, ngang trái, ngang phải. CÓ CHẠY MOTOR.

Gửi lệnh thẳng tới ESP32 (không Nav2, không tự sửa hướng) rồi so sánh
  gyro      thân xe thật sự xoay bao nhiêu
  LiDAR     thân xe thật sự đi đâu (khớp vòng quét với lúc xuất phát)
  encoder   xe tưởng mình đi đâu, và số xung lỗi của từng bánh

Chuẩn bị: sàn phẳng, trống ít nhất 2,5 m phía trước, sau, trái, phải, không cầu thang hay mép sàn.
Có tường hoặc đồ vật quanh xe để LiDAR bám, đừng đo giữa hành lang dài trống.
Một người đứng cạnh công tắc nguồn motor. Tắt mọi phiên robot khác.

  python3 hardware_tests/strafe_drift_test.py                 đo đủ 4 hướng, mỗi hướng 5 lần
  python3 hardware_tests/strafe_drift_test.py --repeat 1      thử nhanh 1 vòng
  python3 hardware_tests/strafe_drift_test.py --analyze DIR   tính lại từ dữ liệu đã ghi, không chạy xe

Khi xe đang chạy, bấm phím bất kỳ để dừng. LiDAR không thấy vật thấp hơn 24 cm hay mép sàn.
"""
import argparse
import csv
from datetime import datetime
import math
import os
from pathlib import Path
import re
import select
import signal
import subprocess
import sys
import termios
import time
import tty

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
WHEELS = ('FL', 'FR', 'RL', 'RR')
JOINTS = ('front_left_wheel_joint', 'front_right_wheel_joint', 'rear_left_wheel_joint', 'rear_right_wheel_joint')
DIRS = {'forward': ('TIẾN', 1, 0), 'backward': ('LÙI', -1, 0), 'left': ('NGANG TRÁI', 0, 1), 'right': ('NGANG PHẢI', 0, -1)}
CMD, IMU, JOINT, DIAG = (f'/dynamuhsim/{x}' for x in ('cmd_vel', 'imu/data_raw', 'joint_states', 'diagnostics'))

# Same values as include/microros/config.h and dynamuhsim_description/config/dimensions.yaml.
RADIUS, HALF_SUM, COUNTS = 0.031, 0.055 + 0.090, 900.8
LIDAR_X, LIDAR_YAW = 0.060, math.pi
HALF_BODY = (0.1275, 0.110)

RAMP = 0.4           # s, speeds up and slows down gently so that the start itself does not slip
MARGIN = 0.5         # m, free space wanted beyond the end of the path
STOP_GAP = 0.30      # m, stop when something is this close ahead
MAX_YAW, MAX_RATE = math.radians(30), 0.7
YAW_LIMIT = 2 / 1.6  # deg per metre: the accepted 2 deg over 1.6 m
OFF_LIMIT = 5 / 1.6  # cm per metre: the accepted 5 cm over 1.6 m
INV_LIMIT = 0.005    # same as jetson_check/hw_check.py


# Geometry -----------------------------------------------------------------------------
def rot(a):
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def body_from_wheels(angle):
    """Wheel angles FL, FR, RL, RR (rad) to body x, y (m), yaw (rad)."""
    fl, fr, rl, rr = np.moveaxis(np.asarray(angle, float), -1, 0) * RADIUS / 4
    return np.stack([fl + fr + rl + rr, -fl + fr + rl - rr, (-fl + fr - rl + rr) / HALF_SUM], axis=-1)


def points(ranges, meta):
    """One scan as points in the body frame (x forward, y left)."""
    a = meta[0] + meta[1] * np.arange(len(ranges)) + LIDAR_YAW
    ok = np.isfinite(ranges) & (ranges > 0.15) & (ranges < 10.0)
    a, r = a[ok], ranges[ok]
    p = np.stack([LIDAR_X + r * np.cos(a), r * np.sin(a)], axis=1)
    return p[(np.abs(p) > np.array(HALF_BODY) + 0.03).any(axis=1)]  # not our own cables or posts


def still_scan(scans):
    """Median of scans taken at rest: removes range noise and people walking through."""
    s = np.where(np.isfinite(scans) & (scans > 0.15), scans, np.nan)
    enough = np.isfinite(s).sum(axis=0) * 2 > len(s)
    out = np.full(s.shape[1], np.nan)
    out[enough] = np.nanmedian(s[:, enough], axis=0)
    return out


class Reference:
    """Scan at the start. match() finds the body pose of a later scan (point-to-line ICP)."""

    def __init__(self, pts):
        from scipy.spatial import cKDTree
        self.pts, self.tree = pts, cKDTree(pts)
        dist, near = self.tree.query(pts, k=6)
        local = pts[near] - pts[near].mean(axis=1, keepdims=True)
        val, vec = np.linalg.eigh(np.einsum('nki,nkj->nij', local, local))
        self.normal = vec[:, :, 0]
        self.flat = (val[:, 0] < 0.1 * val[:, 1]) & (dist[:, -1] < 0.5)

    def match(self, pts, guess):
        """Returns pose (x, y, yaw), matched share, and how well the weakest direction is held (0 to 0.5)."""
        pose, held = np.array(guess, float), 0.0
        for gate in np.repeat([0.4, 0.2, 0.1, 0.07], 5):
            arm = pts @ rot(pose[2]).T
            q = arm + pose[:2]
            d, i = self.tree.query(q, distance_upper_bound=gate)
            ok = np.isfinite(d)
            ok[ok] = self.flat[i[ok]]
            if ok.sum() < 30:
                return pose, 0.0, 0.0
            n, arm = self.normal[i[ok]], arm[ok]
            r = ((q[ok] - self.pts[i[ok]]) * n).sum(axis=1)
            j = np.column_stack([n, n[:, 1] * arm[:, 0] - n[:, 0] * arm[:, 1]])
            jw = j / (1 + (r / 0.03) ** 2)[:, None]
            pose -= np.linalg.solve(jw.T @ j + 1e-9 * np.eye(3), jw.T @ r)
            held = np.linalg.eigvalsh(n.T @ n / len(n))[0]
        return pose, float(np.isfinite(d).mean()), float(held)


# Analysis (works offline from the saved runs) -------------------------------------------
def analyse(run):
    """Drift of one run. Angles in degrees, + is left. Distances in metres, x forward, y left."""
    name, (t0, t1) = str(run['name']), run['moving']
    axis = 0 if name in ('forward', 'backward') else 1
    out = {'run': int(run['index']), 'dir': name, 'abort': str(run['abort'])}

    # Gyro: the rest before and after the run gives the remaining bias.
    t, gz = run['imu'][:, 0], run['imu'][:, 1]
    rest = (t < t0) | (t > t1)
    rate = gz - gz[rest].mean()
    move = (t >= t0 - 0.05) & (t <= t1 + 0.05)
    step_t, rate = np.diff(t[move]), rate[move]
    out['yaw_gyro'] = math.degrees((step_t * (rate[1:] + rate[:-1]) / 2).sum())
    out['gyro_gap_s'] = float(step_t.max())

    # Encoders: what the robot believes, plus what the counted faults would hide (2 counts each).
    turned = run['joint'][-1, 1:5] - run['joint'][0, 1:5]
    wheel = body_from_wheels(turned)
    out['wheel_along'], out['wheel_off'], out['yaw_wheel'] = wheel[axis], wheel[1 - axis], math.degrees(wheel[2])
    bad = run['diag'][-1, 5:9] - run['diag'][0, 5:9]
    lost = 2 * bad * np.sign(turned) * 2 * math.pi / COUNTS
    out['yaw_lost'] = math.degrees(body_from_wheels(lost)[2])
    travelled = np.abs(np.diff(run['joint'][:, 1:5], axis=0)).sum(axis=0) / (2 * math.pi) * COUNTS
    for i, w in enumerate(WHEELS):
        out[f'inv_{w}'] = bad[i] / max(travelled[i], 1)
        out[f'pwm_{w}'] = np.abs(run['diag'][:, 9 + i]).max()

    # LiDAR: follow every scan from the start, then match the scan at rest.
    ts, scans, meta = run['scan_t'], run['scans'], run['scan_meta']
    before, after = ts + 0.1 < t0, ts > t1
    out.update(along=math.nan, off_body=math.nan, end_x=math.nan, end_y=math.nan, yaw_lidar=math.nan, matched=0.0, held=0.0)
    if before.sum() >= 3 and after.sum() >= 3:
        ref = Reference(points(still_scan(scans[before]), meta))
        track, step = [np.zeros(3)], np.zeros(3)
        for s in scans[~before & ~after]:
            pose, matched, _ = ref.match(points(s, meta), track[-1] + step)
            step = pose - track[-1] if matched else step
            track.append(track[-1] + step)
        pose, out['matched'], out['held'] = ref.match(points(still_scan(scans[after]), meta), track[-1])
        track = np.array(track + [pose])
        # Seen from the body, a sideways slip stays visible even when the robot also turns.
        mid = (track[1:, 2] + track[:-1, 2]) / 2
        body = sum(rot(-a) @ d for a, d in zip(mid, np.diff(track[:, :2], axis=0)))
        out.update(along=body[axis], off_body=body[1 - axis], end_x=pose[0], end_y=pose[1], yaw_lidar=math.degrees(pose[2]))
    out['lidar_ok'] = bool(out['matched'] > 0.5 and out['held'] > 0.05 and abs(out['yaw_lidar'] - out['yaw_gyro']) < 3)
    out['dist'] = abs(out['along'] if out['lidar_ok'] else out['wheel_along'])
    tape = re.findall(r'[-+]?\d+(?:[.,]\d+)?', str(run['tape']))
    out['tape_x'], out['tape_y'] = [float(x.replace(',', '.')) / 100 for x in tape] if len(tape) == 2 else (math.nan, math.nan)
    return out


def mean_std(values):
    v = np.array([x for x in values if np.isfinite(x)], float)
    return (v.mean(), v.std(ddof=1) if len(v) > 1 else math.nan, len(v)) if len(v) else (math.nan, math.nan, 0)


def report(rows):
    """Table per direction, then the most likely cause. Returns text."""
    text, use = [], [r for r in rows if r['dist'] > 0.5]
    stat = {}
    # The same turn in all four directions is a LiDAR mounted at an angle, not a slip.
    tilt = {d: mean_std([math.degrees(math.atan2(r['off_body'], abs(r['along']))) * s for r in use
                         if r['dir'] == d and r['lidar_ok']])[0]
            for d, s in (('forward', 1), ('backward', -1), ('left', -1), ('right', 1))}
    tilt = [x for x in tilt.values() if math.isfinite(x)]
    mount = float(np.mean(tilt)) if len(tilt) == 4 and max(tilt) - min(tilt) < 1.5 else 0.0
    text.append(f'{"Hướng":<11}{"Lượt":>5}{"Xoay thật":>18}{"Encoder thấy":>14}{"Do xung lỗi":>13}'
                f'{"Trượt chéo":>18}{"Thật/encoder":>14}')
    text.append(f'{"":<16}{"độ/m":>18}{"độ/m":>14}{"độ/m":>13}{"cm/m":>18}')
    for d, (label, ux, uy) in DIRS.items():
        runs = [r for r in use if r['dir'] == d]
        if not runs:
            continue
        good = [r for r in runs if r['lidar_ok']]
        sign = {'forward': 1, 'backward': -1, 'left': -1, 'right': 1}[d]
        s = stat[d] = {
            'yaw': mean_std([r['yaw_gyro'] / r['dist'] for r in runs]),
            'wheel': mean_std([r['yaw_wheel'] / r['dist'] for r in runs]),
            'lost': mean_std([r['yaw_lost'] / r['dist'] for r in runs]),
            'off': mean_std([(r['off_body'] / r['dist'] - sign * math.tan(math.radians(mount))) * 100 for r in good]),
            'scale': mean_std([r['along'] / r['wheel_along'] for r in good])}
        spread = [f'±{s[key][1]:<5.{p}f}' if s[key][2] > 1 else ' ' * 6 for key, p in (('yaw', 2), ('off', 1))]
        text.append(f'{label:<11}{len(runs):>5}{s["yaw"][0]:>+11.2f} {spread[0]}{s["wheel"][0]:>+14.2f}'
                    f'{s["lost"][0]:>+13.2f}{s["off"][0]:>+11.1f} {spread[1]}{s["scale"][0]:>14.3f}')
    text.append('Dấu +: xoay trái; trượt chéo + là sang trái khi tiến/lùi, về phía trước khi đi ngang.')
    if abs(mount) > 1:
        text.append(f'Cả 4 hướng cùng lệch {mount:+.1f} độ: nhiều khả năng LiDAR lắp xoay góc này. Đã trừ khỏi cột trượt chéo.')

    inv = {w: max((r[f'inv_{w}'] for r in rows), default=0) for w in WHEELS}
    text.append('Xung lỗi lớn nhất: ' + ', '.join(f'{w} {100 * x:.2f}%' for w, x in inv.items()) + ' (giới hạn 0,5%)')
    tape = [math.hypot(r['tape_x'] - r['end_x'], r['tape_y'] - r['end_y']) for r in rows if r['lidar_ok']]
    tape = [x for x in tape if math.isfinite(x)]
    if tape:
        text.append(f'Thước dây và LiDAR khác nhau trung bình {100 * np.mean(tape):.1f} cm ({len(tape)} lượt).')
    skipped = [r['run'] for r in rows if r not in use]
    weak = [r['run'] for r in use if not r['lidar_ok']]
    if skipped:
        text.append(f'Lượt đi dưới 0,5 m, không tính: {skipped}')
    if weak:
        text.append(f'Lượt LiDAR không đủ tin cậy, chỉ dùng gyro và encoder: {weak}')

    text += ['', 'NHẬN ĐỊNH (nghi ngờ theo dấu hiệu, chưa phải kết luận cơ khí):']
    if len(stat) < 4:
        return '\n'.join(text + ['- Chưa đủ 4 hướng nên chưa phân biệt được nguyên nhân.'])
    worst = lambda key, *ds: max((abs(stat[d][key][0]) for d in ds if math.isfinite(stat[d][key][0])), default=math.nan)
    straight, strafe = worst('yaw', 'forward', 'backward'), worst('yaw', 'left', 'right')
    dirty = [w for w in WHEELS if inv[w] > INV_LIMIT]
    if dirty:
        text.append(f'- Encoder {", ".join(dirty)} có nhiều xung lỗi. Sửa trước (A1), rồi đo lại. '
                    'Cột "Do xung lỗi" là phần góc tối thiểu nó gây ra.')
    if straight > YAW_LIMIT and strafe > YAW_LIMIT:
        text.append('- Tiến/lùi và đi ngang đều xoay: ' + ('phù hợp với lỗi encoder ở trên.' if dirty else
                    'encoder sạch, nghi bán kính hoặc PI từng bánh. Cần hiệu chuẩn từng bánh.'))
    elif strafe > YAW_LIMIT:
        text.append('- Đi thẳng tốt, chỉ đi ngang bị xoay: nghi trượt, trọng tâm, con lăn hoặc bánh chạm sàn '
                    'không đều. Kiểm tra cơ khí, rồi giữ hướng bằng gyro (A2).')
    elif straight > YAW_LIMIT:
        text.append('- Chỉ tiến/lùi bị xoay: nghi bán kính hoặc PI từng bánh hai bên khác nhau.')
    else:
        text.append(f'- Góc xoay trong mức chấp nhận ({YAW_LIMIT:.2f} độ/m) ở cả 4 hướng.')
    if max(straight, strafe) > YAW_LIMIT:
        hidden = max(abs(s['yaw'][0] - s['wheel'][0]) for s in stat.values())
        text.append('- Encoder không thấy góc xoay này nên PI bánh không thể tự sửa: cần gyro.' if hidden > YAW_LIMIT else
                    '- Encoder cũng thấy góc xoay này: bánh chưa theo đúng tốc độ được lệnh.')
    # A wrong wheel radius shortens every direction alike, so slip is strafing compared with driving straight.
    ahead, side = (mean_std([stat[a]['scale'][0], stat[b]['scale'][0]])[0]
                   for a, b in (('forward', 'backward'), ('left', 'right')))
    off, scale = worst('off', 'left', 'right'), side / ahead
    if abs(ahead - 1) > 0.03:
        text.append(f'- Đi thẳng, quãng đường thật bằng {ahead:.3f} lần encoder: bán kính bánh trong cấu hình sai hoặc '
                    'encoder mất xung đều. Đối chiếu bằng thước dây.')
    if math.isnan(off) or math.isnan(scale):
        text.append('- Chưa đánh giá được trượt ngang vì LiDAR không đủ tin cậy.')
    elif off > OFF_LIMIT or abs(scale - 1) > 0.05:
        text.append(f'- Đi ngang bị trượt: chéo {off:.1f} cm/m, quãng đường ngang đạt {scale:.2f} lần so với đi thẳng. '
                    'Cần bù trượt (A3).')
    else:
        text.append(f'- Trượt chéo khi đi ngang trong mức chấp nhận ({OFF_LIMIT:.1f} cm/m).')
    noisy = [DIRS[d][0] for d, s in stat.items() if s['yaw'][2] > 1 and s['yaw'][1] > max(YAW_LIMIT, abs(s['yaw'][0]))]
    if noisy:
        text.append(f'- {", ".join(noisy)}: các lượt khác nhau nhiều hơn độ lệch trung bình, hệ số bù cố định sẽ không đủ.')
    if any(r['abort'] for r in rows):
        text.append('- Có lượt bị dừng sớm, xem cột abort trong ket_qua.csv.')
    return '\n'.join(text)


def finish(out):
    rows = []
    for f in sorted(out.glob('run_*.npz')):
        with np.load(f) as data:
            try:
                rows.append(analyse(dict(data)))
            except (ValueError, IndexError) as exc:
                print(f'Bỏ qua {f.name}, thiếu dữ liệu: {exc}')
    if not rows:
        print('Chưa có lượt đo nào dùng được.')
        return 1
    with (out / 'ket_qua.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows({k: round(v, 5) if isinstance(v, float) else v for k, v in r.items()} for r in rows)
    text = report(rows)
    (out / 'ket_luan.txt').write_text(text + '\n')
    print(f'\n{text}\n\nKết quả: {out}')
    return 0


# Robot ----------------------------------------------------------------------------------
def ask(prompt):
    """Drop keys typed before the question: an early Enter must never start the motors."""
    termios.tcflush(sys.stdin, termios.TCIFLUSH)
    return input(prompt).strip()


class Rig:
    def __init__(self, out, attach):
        import rclpy
        from diagnostic_msgs.msg import DiagnosticArray
        from geometry_msgs.msg import Twist
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import Imu, JointState, LaserScan
        # Our own handlers: Ctrl+C must still be able to send the zero command.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.rclpy, self.Twist, self.out, self.attach = rclpy, Twist, out, attach
        self.node = rclpy.create_node('strafe_drift_test')
        self.procs, self.pub, self.seen, self.diag = [], None, {}, {}
        self.clear()

        def qos(depth):
            return QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=depth)
        self.cmd_qos = qos(1)
        self.node.create_subscription(Imu, IMU, self.on_imu, qos(50))
        self.node.create_subscription(JointState, JOINT, self.on_joint, qos(20))
        self.node.create_subscription(LaserScan, '/scan', self.on_scan, qos(5))
        self.node.create_subscription(DiagnosticArray, DIAG, self.on_diag, qos(5))

    def clear(self):
        self.imu, self.joint, self.scans, self.scan_t, self.diags = [], [], [], [], []

    @staticmethod
    def stamp(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_imu(self, m):
        self.seen['IMU'] = time.monotonic()
        self.imu.append((self.stamp(m), m.angular_velocity.z))

    def on_joint(self, m):
        by_name = dict(zip(m.name, zip(m.position, m.velocity)))
        if all(j in by_name for j in JOINTS):
            self.seen['encoder'] = time.monotonic()
            self.joint.append([self.stamp(m)] + [by_name[j][0] for j in JOINTS] + [by_name[j][1] for j in JOINTS])

    def on_scan(self, m):
        self.seen['LiDAR'] = time.monotonic()
        ranges = np.array(m.ranges, dtype=np.float32)
        if self.scans and len(ranges) != len(self.scans[0]):
            return
        self.scans.append(ranges)
        self.scan_t.append(self.stamp(m))
        self.meta = (m.angle_min, m.angle_increment)

    def on_diag(self, m):
        if not m.status:
            return
        self.diag = d = {x.key: x.value for x in m.status[0].values}
        found = re.search(r'ticks=([-\d,]+) inv=([\d,]+)', d.get('encoder_available', ''))
        if found:
            self.seen['diagnostics'] = time.monotonic()
            counts = [float(x) for g in found.groups() for x in g.split(',')]
            self.diags.append([time.time()] + counts + [float(d.get(f'applied_pwm_{w}', 0)) for w in WHEELS])

    def spin(self, seconds, until=None):
        end = time.monotonic() + seconds
        while (left := end - time.monotonic()) > 0:
            self.rclpy.spin_once(self.node, timeout_sec=left)
            if until and until():
                return True
        return False

    def start(self):
        """Open the drivers and check that nobody else drives. Returns an error text or None."""
        self.spin(2)  # discovery
        busy = [t for t in (CMD,) + (() if self.attach else (IMU, '/scan')) if self.node.count_publishers(t)]
        if not self.attach and subprocess.run(['pgrep', '-x', 'micro_ros_agent|sllidar_node'], stdout=subprocess.DEVNULL,
                                              check=False).returncode == 0:
            busy.append('driver ESP32 hoặc LiDAR')
        if busy:
            return f'Đang có phiên khác phát hoặc giữ: {", ".join(busy)}. Tắt phiên đó rồi chạy lại.'
        if not self.attach:
            missing = [p for p in ('/dev/dynamuhsim_base', '/dev/rplidar') if not os.path.exists(p)]
            if missing:
                return f'Không thấy {", ".join(missing)}. Cắm cáp và bật nguồn rồi chạy lại.'
            self.launch('agent', 'micro_ros_agent', 'micro_ros_agent', 'serial', '--dev', '/dev/dynamuhsim_base', '-b', '921600')
            self.launch('lidar', 'sllidar_ros2', 'sllidar_node', '--ros-args', '-r', '__node:=sllidar_node',
                        '--params-file', str(ROOT / 'ros2/dynamuhsim_lidar/config/c1.yaml'))
        print('Chờ ESP32, IMU, encoder và LiDAR...')
        want = {'motor_enabled': 'true', 'time_sync': 'synced', 'imu_status': 'OK'}
        if not self.spin(30, lambda: len(self.seen) == 4 and all(self.diag.get(k) == v for k, v in want.items())):
            lost = {'IMU', 'encoder', 'LiDAR', 'diagnostics'} - set(self.seen)
            return (f'Chưa sẵn sàng. Thiếu dữ liệu: {", ".join(sorted(lost)) or "không"}. '
                    f'Trạng thái ESP32: { {k: self.diag.get(k) for k in want} }. Xem log trong {self.out}')
        self.pub = self.node.create_publisher(self.Twist, CMD, self.cmd_qos)
        self.spin(1)
        return None

    def launch(self, name, *cmd):
        log = (self.out / f'{name}.log').open('w')
        self.procs.append(subprocess.Popen(['ros2', 'run', *cmd], stdout=log, stderr=subprocess.STDOUT,
                                           stdin=subprocess.DEVNULL, start_new_session=True))

    def send(self, vx=0.0, vy=0.0):
        m = self.Twist()
        m.linear.x, m.linear.y = float(vx), float(vy)
        self.pub.publish(m)

    def rest(self, seconds):
        """Zero commands stop the robot and open the firmware latch (WAITING_ZERO_CMD)."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.send()
            self.spin(0.05)

    def gap(self, name):
        """Free distance ahead of the body (m) and the share of rays that way with a return."""
        _, ux, uy = DIRS[name]
        raw = self.scans[-1]
        p = points(raw, self.meta)
        ahead, side = p @ (ux, uy), np.abs(p @ (-uy, ux))
        front, half = (HALF_BODY if ux else HALF_BODY[::-1])
        hit = np.sort(ahead[(side < half + 0.08) & (ahead > front)]) - front
        angle = self.meta[0] + self.meta[1] * np.arange(len(raw)) + LIDAR_YAW - math.atan2(uy, ux)
        cone = np.cos(angle) > math.cos(math.radians(15))
        return (hit[2] if len(hit) > 2 else math.inf), float((np.isfinite(raw) & (raw > 0.15))[cone].mean())

    def problem(self, name, target, t, full):
        """Reason to stop now, or None."""
        now = time.monotonic()
        for source, limit in (('IMU', 0.3), ('encoder', 0.4), ('LiDAR', 0.5)):
            if now - self.seen[source] > limit:
                return f'mất dữ liệu {source}'
        if select.select([sys.stdin], [], [], 0)[0]:
            return 'người vận hành dừng'
        if self.node.count_publishers(CMD) != 1:
            return 'có nguồn lệnh khác'
        speed = np.array(self.joint[-1][5:9])
        if np.abs(speed).max() > 2.5 * target + 2:
            return f'bánh quay quá nhanh: {speed.round(1).tolist()} rad/s'
        if full and t > 1.2 and np.abs(speed).min() < 0.3:
            return f'có bánh đứng yên theo encoder: {speed.round(1).tolist()} rad/s'
        if len(self.imu) > 3 and min(abs(x[1]) for x in self.imu[-3:]) > MAX_RATE:
            return 'xe xoay quá nhanh'
        if abs(sum((b[0] - a[0]) * b[1] for a, b in zip(self.imu, self.imu[1:]))) > MAX_YAW:
            return 'xe đã xoay quá 30 độ'
        if self.gap(name)[0] < STOP_GAP:
            return 'có vật cản phía trước'
        return None

    def drive(self, index, name, speed, seconds):
        _, ux, uy = DIRS[name]
        self.clear()
        begin = time.time()
        self.rest(1.6)
        if not (self.joint and self.scans and self.diags and self.imu):
            return None, 'thiếu dữ liệu trước khi chạy'
        abort, old = None, termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin)
        t0, start = time.time(), time.monotonic()
        try:
            while (t := time.monotonic() - start) < seconds and not abort:
                part = max(0.0, min(1.0, t / RAMP, (seconds - t) / RAMP))
                self.send(speed * part * ux, speed * part * uy)
                self.spin(0.05)
                abort = self.problem(name, speed / RADIUS, t, part == 1.0)
        finally:
            for _ in range(3):
                self.send()
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        self.rest(0.6)
        t1 = time.time()
        self.rest(1.6)  # at rest: LiDAR, gyro bias and one more 1 Hz diagnostics message

        def since(rows):
            a = np.array(rows, float)
            return a[a[:, 0] >= begin]
        keep = np.array(self.scan_t) >= begin
        run = {'index': index, 'name': name, 'abort': abort or '', 'moving': (t0, t1), 'speed': speed,
               'imu': since(self.imu), 'joint': since(self.joint), 'diag': since(self.diags),
               'scan_t': np.array(self.scan_t)[keep], 'scans': np.array(self.scans)[keep], 'scan_meta': self.meta}
        return run, abort

    @staticmethod
    def signal_group(p, sig):
        p.poll()
        try:
            os.killpg(p.pid, sig)
            return True
        except ProcessLookupError:
            return False

    def close(self):
        if self.pub:
            for _ in range(5):
                self.send()
                time.sleep(0.02)
        for sig, wait in ((signal.SIGINT, 6), (signal.SIGTERM, 3), (signal.SIGKILL, 1)):  # only what we started
            for p in self.procs:
                self.signal_group(p, sig)
            end = time.monotonic() + wait
            while time.monotonic() < end and any([self.signal_group(p, 0) for p in self.procs]):
                time.sleep(0.1)
        self.node.destroy_node()
        self.rclpy.shutdown()


def measure(rig, args, out):
    path = args.speed * (args.seconds - RAMP)
    print(f'\n*** XE SẼ TỰ CHẠY {path:.1f} m MỖI LƯỢT, {args.speed:.2f} m/s ***\n'
          'Đặt xe xuống sàn, đứng cạnh công tắc nguồn motor, không đứng trên đường đi.\n'
          'Khi xe chạy: phím bất kỳ = dừng. Trước mỗi lượt có thể nhấc xe về chỗ cũ.')
    if ask('Gõ  SAN SANG  để bắt đầu: ').upper() != 'SAN SANG':
        return
    plan = [d for _ in range(args.repeat) for d in args.dirs]
    for k, name in enumerate(plan, 1):
        while True:
            rig.spin(1.0)  # refresh data that waited behind the question
            free, seen = rig.gap(name)
            enough = free > path + MARGIN
            note = '' if seen > 0.5 else ' LiDAR hầu như không thấy gì phía này, hãy tự nhìn kỹ.'
            print(f'\n[{k}/{len(plan)}] {DIRS[name][0]}: phía trước trống '
                  f'{"không giới hạn" if math.isinf(free) else f"{free:.1f} m"}, cần {path + MARGIN:.1f} m.{note}')
            key = ask('Enter = CHẠY, b = bỏ lượt này, q = kết thúc: ' if enough else
                      'KHÔNG ĐỦ CHỖ. Xoay hoặc dời xe rồi Enter để đo lại, b = bỏ, q = kết thúc: ').lower()
            if key == 'q':
                return
            if key == 'b' or (enough and not key):
                break
        if key == 'b':
            continue
        rig.spin(0.4)
        if rig.gap(name)[0] < path + MARGIN:
            print('Vừa có vật cản xuất hiện, bỏ lượt này.')
            continue
        run, abort = rig.drive(k, name, args.speed, args.seconds)
        if abort:
            print(f'ĐÃ DỪNG: {abort}')
        if run is None:
            continue
        run['tape'] = ''
        if k <= len(args.dirs):
            run['tape'] = ask('Thước dây, so với vị trí và hướng lúc đầu: "tiến trái" theo cm (vd. -4 152), Enter = bỏ qua: ')
        np.savez_compressed(out / f'run_{k:02d}_{name}.npz', **run)
        try:
            r = analyse({x: np.asarray(v) for x, v in run.items()})
        except (ValueError, IndexError) as exc:
            print(f'  Lượt này thiếu dữ liệu, không tính được: {exc}')
            continue
        off = r['end_y'] if name in ('forward', 'backward') else r['end_x']
        print(f'  đi {r["dist"]:.2f} m, xoay {r["yaw_gyro"]:+.1f} độ (encoder thấy {r["yaw_wheel"]:+.1f}), '
              + (f'lệch khỏi đường thẳng {100 * off:+.0f} cm' if r['lidar_ok'] else 'LiDAR không đủ tin cậy'))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--speed', type=float, default=0.20, help='m/s, tối đa 0,25 như Nav2')
    p.add_argument('--seconds', type=float, default=8.0, help='thời gian mỗi lượt, 3 đến 10')
    p.add_argument('--repeat', type=int, default=5, help='số lượt mỗi hướng, 1 đến 10')
    p.add_argument('--dirs', default=','.join(DIRS), help='các hướng cần đo')
    p.add_argument('--attach', action='store_true', help='dùng driver ESP32 và LiDAR đang chạy sẵn')
    p.add_argument('--analyze', type=Path, metavar='DIR', help='chỉ tính lại từ thư mục kết quả')
    p.add_argument('--out', type=Path, default=Path.home() / 'strafe_drift_logs')
    args = p.parse_args()
    if args.analyze:
        return finish(args.analyze.expanduser())
    args.dirs = args.dirs.split(',')
    if set(args.dirs) - set(DIRS):
        p.error(f'--dirs chỉ nhận: {",".join(DIRS)}')
    if not (0.05 <= args.speed <= 0.25 and 3 <= args.seconds <= 10 and 1 <= args.repeat <= 10):
        p.error('ngoài giới hạn: speed 0,05..0,25, seconds 3..10, repeat 1..10')
    if not sys.stdin.isatty():
        p.error('cần người vận hành ở terminal')

    def terminate(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminate)
    signal.signal(signal.SIGHUP, terminate)
    out = args.out.expanduser() / datetime.now().strftime('%Y%m%d_%H%M%S')
    out.mkdir(parents=True)
    rig = Rig(out, args.attach)
    try:
        error = rig.start()
        if error:
            print(error)
            return 1
        measure(rig, args, out)
    except KeyboardInterrupt:
        print('\nĐã dừng theo yêu cầu.')
    finally:
        rig.close()
    return finish(out)


def with_ros():
    """Restart once inside the ROS environment, so that one plain command is enough."""
    if '--analyze' in sys.argv or '-h' in sys.argv or '--help' in sys.argv or os.environ.get('STRAFE_DRIFT_ENV'):
        return
    env = {k: v for k, v in os.environ.items() if k not in ('AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'COLCON_PREFIX_PATH')}
    env.update(STRAFE_DRIFT_ENV='1', PYTHONDONTWRITEBYTECODE='1')
    env.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    script = ('source /opt/ros/jazzy/setup.bash; for w in dynamuhsim_uros_agent_ws dynamuhsim_agent_ws sllidar_ros2_ws; do '
              'f="$HOME/$w/install/local_setup.bash"; [[ -f "$f" ]] && source "$f"; done; exec /usr/bin/python3 "$@"')
    os.execve('/bin/bash', ['bash', '-c', script, 'bash', os.path.abspath(__file__), *sys.argv[1:]], env)


if __name__ == '__main__':
    with_ros()
    raise SystemExit(main())
