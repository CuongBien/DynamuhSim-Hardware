#!/usr/bin/python3
"""DynamuhSim hardware acceptance check on the Jetson. Writes CSV evidence for review.

Phases: static, base (ESP32/IMU/encoder), lidar, camera, webcam, system (all together),
motors (only with --motors, wheels raised, operator present).
"""
import argparse
import csv
import fcntl
from datetime import datetime
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import tarfile
import termios
import threading
import time
import tty
import zlib

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
NAV = ROOT / 'ros2/dynamuhsim_navigation'
sys.path[:0] = [str(NAV / 'scripts'), str(NAV / 'dynamuhsim_control')]
import record_resources  # noqa: E402  (INA3221, temperature, RAM sampler of this repo)
import room_camera  # noqa: E402  (webcam lookup and bounded capture of this repo)

import rclpy  # noqa: E402
from diagnostic_msgs.msg import DiagnosticArray  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from rclpy.signals import SignalHandlerOptions  # noqa: E402
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan  # noqa: E402

PHASES = ['static', 'base', 'lidar', 'camera', 'webcam', 'system']
WHEELS = ('FL', 'FR', 'RL', 'RR')
JOINTS = ('front_left_wheel_joint', 'front_right_wheel_joint',
          'rear_left_wheel_joint', 'rear_right_wheel_joint')
# Same constants as include/microros/config.h.
RADIUS, HALF_SUM = 0.031, 0.055 + 0.090
CMD_TOPIC = '/dynamuhsim/cmd_vel'
CAM = '/camera/camera'
BASE_PORT, LIDAR_PORT = '/dev/dynamuhsim_base', '/dev/rplidar'
ESP_BAUD = 460800  # Config::SERIAL_BAUD in include/config/settings.h
ROM_BAUD = 115200  # Fixed by the ESP32-S3 boot ROM, and used by firmware built before config.md
MAX_WHEEL = 20.0  # rad/s, abort a motor pulse above this
STACK = {'micro_ros_agent', 'sllidar_node', 'ydlidar_ros2_driver_node', 'realsense2_camera_node',
         'cmd_mux_node.py', 'cmd_vel_bridge_node.py', 'mecanum_odom_node.py', 'ekf_node',
         'controller_server', 'collision_monitor', 'velocity_smoother', 'teleop_twist_keyboard',
         'async_slam_toolbox_node', 'sync_slam_toolbox_node'}
KERNEL_BAD = re.compile(r'USB disconnect|device descriptor read|error -(?:71|110|32)\b|over-?current|'
                        r'under-?voltage|soctherm.*(?:oc|throttl)|Out of memory|oom-kill|'
                        r'uvcvideo.*(?:fail|error)|nvme.*(?:error|timeout)|EXT4-fs error|I/O error', re.I)


def sh(*cmd, timeout=10):
    try:
        done = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, check=False)
        return done.returncode, (done.stdout + done.stderr).strip()
    except (OSError, subprocess.TimeoutExpired) as exc:
        return 1, str(exc)


def ask(prompt):
    """Drop keys typed before the question: an early answer must never start the motors."""
    termios.tcflush(sys.stdin, termios.TCIFLUSH)
    return input(prompt).strip()


def listen_esp32(port, seconds=3.0, reset=False, baud=ESP_BAUD):
    """Raw bytes from the ESP32 UART. reset pulses EN through DTR/RTS like esptool (GPIO0 stays high)."""
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        tty.setraw(fd)
        attrs = termios.tcgetattr(fd)
        attrs[4] = attrs[5] = getattr(termios, f'B{baud}')
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        if reset:
            rts, dtr = (bit.to_bytes(4, sys.byteorder) for bit in (termios.TIOCM_RTS, termios.TIOCM_DTR))
            fcntl.ioctl(fd, termios.TIOCMBIS, rts)
            fcntl.ioctl(fd, termios.TIOCMBIC, dtr)
            time.sleep(0.1)
            fcntl.ioctl(fd, termios.TIOCMBIC, rts)
        data, end = b'', time.monotonic() + seconds
        while time.monotonic() < end:
            try:
                data += os.read(fd, 4096)
            except BlockingIOError:
                pass
            time.sleep(0.01)
        return data
    finally:
        os.close(fd)


def explain_esp32(before, old_baud, boot, after):
    """(short code, advice). micro-ROS sends 0x7E framed pings while it waits for the Agent.

    before/after are read at ESP_BAUD, old_baud/boot at ROM_BAUD, boot and after follow a reset.
    """
    if before.count(b'\x7e') >= 2:
        return 'MICROROS_ALIVE', 'Firmware micro-ROS vẫn gửi gói nhưng Agent không kết nối được. Chạy lại một lần, rồi gửi agent.log.'
    if old_baud.count(b'\x7e') >= 2:
        return 'OLD_BAUD', (f'ESP32 đang mang firmware cũ {ROM_BAUD} baud, Agent dùng {ESP_BAUD}. '
                            'Nạp lại esp32s3_microros theo config.md mục 1.')
    boots = boot.count(b'ESP-ROM')
    if b'DOWNLOAD' in boot:
        return 'BOOTLOADER', 'ESP32 kẹt ở chế độ nạp. Thả nút BOOT, kiểm tra GPIO0 rồi bấm RESET.'
    if after.count(b'\x7e') >= 2:
        return 'RECOVERED_BY_RESET', 'Trước reset ESP32 im lặng, sau reset micro-ROS hoạt động. Chạy lại script.'
    if boots > 1:
        return 'BOOT_LOOP', 'ESP32 khởi động lặp: nguồn yếu hoặc firmware lỗi.'
    if boots or boot or after:
        return 'NOT_MICROROS', ('ESP32 khởi động được nhưng không gửi micro-ROS. Nhiều khả năng đang mang firmware khác '
                                '(bản web hoặc bản test motor). Nạp lại esp32s3_microros.')
    return 'SILENT', ('Chip USB-UART có mặt nhưng ESP32 không phát gì kể cả sau reset. Kiểm tra đèn nguồn và 5 V của ESP32, '
                      'nút RESET, đúng cổng USB, rồi thử nạp lại esp32s3_microros.')


def uptime():
    return float(Path('/proc/uptime').read_text().split()[0])


class Csv:
    """Every row is fsynced: a sudden Jetson reset must not erase the evidence."""

    def __init__(self, path, header):
        self.file = path.open('w', newline='', encoding='utf-8')
        self.writer = csv.writer(self.file)
        self.write([header])

    def write(self, rows):
        self.writer.writerows(rows)
        self.file.flush()
        os.fsync(self.file.fileno())


class Report:
    def __init__(self, out):
        self.csv = Csv(out / 'summary.csv', ['run_id', 'elapsed_s', 'phase', 'component', 'check', 'value',
                                             'unit', 'expected', 'status', 'critical', 'note'])
        self.run_id, self.start, self.rows = out.name, time.monotonic(), []

    def add(self, phase, component, check, value, unit, expected, status, critical=True, note=''):
        if isinstance(value, (float, np.floating)):
            value = round(float(value), 4)
        note = ' '.join(str(note).split())
        self.rows.append((phase, component, check, status, critical, note))
        self.csv.write([[self.run_id, round(time.monotonic() - self.start, 1), phase, component, check, value,
                         unit, expected, status, 'yes' if critical else 'no', note]])
        if status != 'INFO':
            tail = f'  -> {note}' if note and status != 'PASS' else ''
            print(f'  [{status:4}] {component}.{check} = {value} {unit}{tail}')

    def ok(self, phase, component, check, passed, value, expected, critical=True, note='', bad='FAIL'):
        self.add(phase, component, check, value, '', expected, 'PASS' if passed else bad, critical,
                 '' if passed else note)

    def band(self, phase, component, check, value, unit, good, warn, critical=True, note=''):
        """good and warn are inclusive (low, high). Outside warn is FAIL."""
        value = float(value)
        inside = lambda b: math.isfinite(value) and b[0] <= value <= b[1]  # noqa: E731
        status = 'PASS' if inside(good) else 'WARN' if inside(warn) else 'FAIL'
        self.add(phase, component, check, value, unit, f'{good[0]}..{good[1]} (warn {warn[0]}..{warn[1]})',
                 status, critical, '' if status == 'PASS' else note)

    def critical_fails(self):
        return [r for r in self.rows if r[3] == 'FAIL' and r[4]]


class Robot:
    """One ROS node. Values collected per phase, per-second aggregates go to timeseries.csv."""

    def __init__(self, out):
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('hw_check')
        self.series = Csv(out / 'timeseries.csv',
                          ['elapsed_s', 'phase', 'source', 'metric', 'n', 'mean', 'min', 'max'])
        self.trace = None
        self.start, self.phase = time.monotonic(), 'static'
        self.bucket, self.next_flush = {}, time.monotonic() + 1
        self.cpu = None
        self.diag = {}
        self.latest = {}
        self.crc = {}
        self.image_subs = []
        self.on_joint = None
        self.reset()
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=10)
        self.qos = qos
        sub = self.node.create_subscription
        sub(DiagnosticArray, '/dynamuhsim/diagnostics', self.cb_diag, qos)
        sub(Imu, '/dynamuhsim/imu/data_raw', self.cb_imu, qos)
        sub(JointState, '/dynamuhsim/joint_states', self.cb_joint, qos)
        sub(LaserScan, '/scan', self.cb_scan, qos)
        sub(Odometry, '/wheel/odom', lambda m: self.cb_odom('wheel_odom', m), qos)
        sub(Odometry, '/odometry/filtered', lambda m: self.cb_odom('ekf_odom', m), qos)

    def reset(self):
        self.t, self.v = {}, {}
        self.first, self.restarts, self.last_seq = {}, 0, None
        self.window = time.monotonic()

    def put(self, source, metric, value):
        self.v.setdefault(f'{source}.{metric}', []).append(value)
        if isinstance(value, (int, float, np.number)) and math.isfinite(value):
            b = self.bucket.setdefault((source, metric), [0, 0.0, value, value])
            b[0] += 1
            b[1] += value
            b[2], b[3] = min(b[2], value), max(b[3], value)

    def tick(self, source, stamp=None):
        self.t.setdefault(source, []).append(time.monotonic())
        if stamp is not None:
            now = self.node.get_clock().now().nanoseconds
            self.put(source, 'latency_s', (now - Time.from_msg(stamp).nanoseconds) * 1e-9)

    # Callbacks -----------------------------------------------------------------
    def cb_diag(self, msg):
        if not msg.status:
            return
        self.tick('diag')
        self.diag = d = {kv.key: kv.value for kv in msg.status[0].values}
        self.first.setdefault('diag', d)
        try:
            seq = int(d.get('imu_sample_seq', '0'))
            if self.last_seq is not None and seq < self.last_seq:
                self.restarts += 1
            self.last_seq = seq
            self.put('diag', 'imu_sample_seq', seq)
            for w in WHEELS:
                self.put('diag', f'pwm_{w}', int(d.get(f'applied_pwm_{w}', '0')))
        except ValueError:
            pass

    def cb_imu(self, msg):
        self.tick('imu', msg.header.stamp)
        a, g = msg.linear_acceleration, msg.angular_velocity
        for name, value in (('ax', a.x), ('ay', a.y), ('az', a.z), ('gx', g.x), ('gy', g.y), ('gz', g.z)):
            self.put('imu', name, value)

    def cb_joint(self, msg):
        vel, pos = dict(zip(msg.name, msg.velocity)), dict(zip(msg.name, msg.position))
        if any(j not in vel or j not in pos for j in JOINTS):
            return
        self.tick('joint', msg.header.stamp)
        speeds = [vel[j] for j in JOINTS]
        self.latest['joint'] = (time.monotonic(), speeds)
        for w, j in zip(WHEELS, JOINTS):
            self.put('joint', f'vel_{w}', vel[j])
            self.put('joint', f'pos_{w}', pos[j])
        if self.on_joint:
            self.on_joint(speeds)

    def cb_scan(self, msg):
        self.tick('scan', msg.header.stamp)
        r = np.asarray(msg.ranges, dtype=np.float32)
        if not r.size:
            return
        valid = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
        self.put('scan', 'beams', r.size)
        self.put('scan', 'valid_ratio', float(valid.mean()))
        self.put('scan', 'near_ratio', float((valid & (r < 0.15)).mean()))
        self.put('scan', 'median_m', float(np.median(r[valid])) if valid.any() else math.nan)
        for i, part in enumerate(np.array_split(valid, 12)):
            self.v.setdefault(f'scan.sector_{i}', []).append(float(part.mean()))
        self.frozen('scan', r.tobytes())

    def cb_odom(self, source, msg):
        self.tick(source)
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.put(source, 'x', p.x)
        self.put(source, 'y', p.y)
        self.put(source, 'yaw', 2 * math.atan2(q.z, q.w))

    def cb_image(self, source, msg):
        self.tick(source, msg.header.stamp)
        n = len(self.t[source])
        if n % 5 != 1:  # keep Python image processing cheap
            return
        depth = msg.encoding in ('16UC1', 'mono16')
        data = np.frombuffer(msg.data, np.uint16 if depth else np.uint8)[::16 if depth else 47]
        self.latest[source] = f'{msg.width}x{msg.height} {msg.encoding}'
        if depth:
            good = (data > 0) & (data < 10000)
            self.put(source, 'valid_ratio', float(good.mean()))
            self.put(source, 'median_m', float(np.median(data[good])) / 1000 if good.any() else math.nan)
        else:
            self.put(source, 'brightness', float(data.mean()))
            self.put(source, 'contrast', float(data.std()))
        self.frozen(source, data.tobytes())

    def frozen(self, source, data):
        crc = zlib.crc32(data)
        self.put(source, 'frozen', int(self.crc.get(source) == crc))
        self.crc[source] = crc

    def images(self, on):
        for s in self.image_subs:
            self.node.destroy_subscription(s)
        self.image_subs = []
        if on:
            for source, topic in (('color', 'color/image_raw'), ('depth', 'depth/image_rect_raw'),
                                  ('aligned', 'aligned_depth_to_color/image_raw')):
                self.image_subs.append(self.node.create_subscription(
                    Image, f'{CAM}/{topic}', lambda m, s=source: self.cb_image(s, m), self.qos))
                # One small camera_info per frame: measures the camera, not DDS transport of large images.
                self.image_subs.append(self.node.create_subscription(
                    CameraInfo, f'{CAM}/{topic.split("/")[0]}/camera_info',
                    lambda m, s=source: self.cb_info(s, m), self.qos))

    def cb_info(self, source, msg):
        self.tick(f'{source}_info')
        if source == 'color':
            self.latest['fx'] = msg.k[0]

    # Loop ----------------------------------------------------------------------
    def spin(self, seconds, until=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if time.monotonic() >= self.next_flush:
                self.flush()
            if until and until():
                return True
        return until is None

    def flush(self):
        self.resources()
        now = round(time.monotonic() - self.start, 1)
        self.series.write([[now, self.phase, s, m, n, round(total / n, 5), round(lo, 5), round(hi, 5)]
                           for (s, m), (n, total, lo, hi) in sorted(self.bucket.items())])
        self.bucket, self.next_flush = {}, time.monotonic() + 1

    def resources(self):
        s = record_resources.sample()
        self.put('jetson', 'mem_available_mib', s['MemAvailable_kib'] / 1024)
        self.put('jetson', 'oom_kill', s.get('oom_kill', 0))
        temps = [t / 1000 for t in s.get('temperature_millicelsius', {}).values() if t > 0]
        if temps:
            self.put('jetson', 'temp_max_c', max(temps))
        vdd = s.get('module_rails', {}).get('VDD_IN')
        if vdd:
            self.put('jetson', 'vdd_in_v', vdd['millivolts'] / 1000)
            self.put('jetson', 'vdd_in_w', vdd['milliwatts'] / 1000)
        for path in Path('/sys/class/hwmon').glob('hwmon*/oc*_event_cnt'):
            try:
                self.put('jetson', path.name, int(path.read_text()))
            except (OSError, ValueError):
                pass
        cpu = [int(x) for x in Path('/proc/stat').read_text().splitlines()[0].split()[1:9]]
        if self.cpu:
            d = [a - b for a, b in zip(cpu, self.cpu)]
            if sum(d):
                self.put('jetson', 'cpu_percent', 100 * (1 - (d[3] + d[4]) / sum(d)))
        self.cpu = cpu

    def rate(self, source):
        return len(self.t.get(source, [])) / max(time.monotonic() - self.window, 1e-6)

    def gap(self, source):
        t = [self.window] + self.t.get(source, []) + [time.monotonic()]
        return max(b - a for a, b in zip(t, t[1:]))

    def arr(self, key):
        return np.asarray(self.v.get(key, []), dtype=float)


class Checker:
    def __init__(self, args, out):
        self.args, self.out = args, out
        self.rep, self.robot = Report(out), Robot(out)
        self.procs = []
        self.kernel_start = uptime()
        self.done = []

    # Processes: only ever stop what this script started --------------------------
    def launch(self, name, *cmd):
        if self.args.attach:
            return
        log = (self.out / f'{name}.log').open('w')
        self.procs.append((name, subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                                 stdin=subprocess.DEVNULL, start_new_session=True)))

    def stop_all(self):
        for sig, wait in ((signal.SIGINT, 8), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
            for _, p in self.procs:
                try:
                    os.killpg(p.pid, sig)
                except ProcessLookupError:
                    pass
            end = time.monotonic() + wait
            while time.monotonic() < end and any(self.group_alive(p) for _, p in self.procs):
                time.sleep(0.1)
        if self.procs:
            time.sleep(2)  # let USB devices settle before the next driver opens them
        self.procs = []

    @staticmethod
    def group_alive(p):
        p.poll()
        try:
            os.killpg(p.pid, 0)
            return True
        except ProcessLookupError:
            return False

    def log_text(self, name):
        path = self.out / f'{name}.log'
        return path.read_text(errors='replace') if path.exists() else ''

    def log_tail(self, name):
        return ' | '.join(self.log_text(name).splitlines()[-3:])[-400:]

    # Phases ----------------------------------------------------------------------
    def static(self):
        add, ok, band = self.rep.add, self.rep.ok, self.rep.band
        p = 'static'
        model = Path('/proc/device-tree/model')
        add(p, 'jetson', 'model', model.read_text().strip('\0') if model.exists() else os.uname().machine,
            '', '', 'INFO')
        reset = Path('/sys/devices/platform/bus@0/c360000.pmc/reset_reason')
        try:
            add(p, 'jetson', 'reset_reason', reset.read_text().strip(), '', '', 'INFO', False,
                'Lý do khởi động gần nhất. SYS_RESET_N từng gặp khi Jetson tự reset 20/12/2026.')
        except OSError:
            pass
        add(p, 'jetson', 'uptime', uptime(), 's', '', 'INFO')
        add(p, 'jetson', 'power_mode', sh('nvpmodel', '-q')[1].replace('\n', ' ')[:120], '', '', 'INFO')
        add(p, 'software', 'git_commit', sh('git', '-C', str(ROOT), 'rev-parse', '--short', 'HEAD')[1], '', '', 'INFO')
        band(p, 'jetson', 'disk_free', shutil.disk_usage(Path.home()).free / 2**30, 'GiB', (5, 1e6), (1, 1e6),
             note='Ổ đĩa gần đầy.')
        domain = os.environ.get('ROS_DOMAIN_ID', '0') or '0'
        ok(p, 'software', 'ros_domain_id', domain == '0', domain, '0', note='Firmware ESP32 dùng domain 0.')

        for pkg in ('micro_ros_agent', 'sllidar_ros2', 'realsense2_camera', 'robot_localization',
                    'dynamuhsim_bringup', 'dynamuhsim_description', 'dynamuhsim_lidar'):
            ok(p, 'software', f'package_{pkg}', bool(self.share(pkg)), bool(self.share(pkg)), 'True',
               note='Chưa cài hoặc chưa build. Gói dynamuhsim_*: chạy bash setup_social.sh.')
        pairs = [('dynamuhsim_bringup', 'launch/robot.launch.py'), ('dynamuhsim_bringup', 'config/ekf.yaml'),
                 ('dynamuhsim_description', 'config/dimensions.yaml'), ('dynamuhsim_lidar', 'config/c1.yaml')]
        stale = []
        for pkg, rel in pairs:
            share = self.share(pkg)
            f = Path(share or '/nonexistent') / rel
            if not f.exists() or f.read_bytes() != (ROOT / 'ros2' / pkg / rel).read_bytes():
                stale.append(f'{pkg}/{rel}')
        ok(p, 'software', 'overlay_matches_repo', not stale, not stale, 'True',
           note=f'Workspace đang dùng bản khác repo ({", ".join(stale)}). Chạy lại bash setup_social.sh.')

        for comp, port, hint in (
                ('esp32', BASE_PORT, 'Kiểm tra cáp USB và ros2/udev/99-dynamuhsim-base.rules (rule khớp theo serial).'),
                ('lidar', LIDAR_PORT, 'Kiểm tra cáp USB và ros2/dynamuhsim_lidar/udev/install_udev.sh.')):
            ok(p, comp, 'port_present', os.path.exists(port), os.path.exists(port), 'True', note=f'Thiếu {port}. {hint}')
            if os.path.exists(port):
                access = os.access(port, os.R_OK | os.W_OK)
                ok(p, comp, 'port_access', access, access, 'True', note='Không có quyền đọc/ghi, xem nhóm dialout.')
        speed = None
        for d in Path('/sys/bus/usb/devices').glob('*'):
            try:
                if (d / 'idVendor').read_text().strip() == '8086' and (d / 'idProduct').read_text().strip() == '0b3a':
                    speed = int((d / 'speed').read_text())
            except (OSError, ValueError):
                continue
        ok(p, 'camera', 'usb_present', speed is not None, speed is not None, 'True', note='Không thấy D435i 8086:0b3a.')
        if speed is not None:
            ok(p, 'camera', 'usb_speed_mbps', speed >= 5000, speed, '>= 5000', False,
               'D435i đang chạy USB 2. Đổi cổng hoặc cáp USB 3.', 'WARN')
        try:
            room_camera.find_webcam()
            found, note = True, ''
        except (RuntimeError, ValueError) as exc:
            found, note = False, exc
        ok(p, 'webcam', 'present', found, found, 'True', False, note, 'WARN')
        self.kernel(p, 0.0, 'kernel_errors_since_boot', critical=False)

    @staticmethod
    def share(pkg):
        from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
        try:
            return get_package_share_directory(pkg)
        except PackageNotFoundError:
            return None

    def kernel(self, phase, since, name, critical=True):
        code, text = sh('dmesg')
        if code:
            code, text = sh('journalctl', '-k', '-b', '-o', 'short-monotonic', '--no-pager')
        lines = re.findall(r'^\[\s*(\d+\.\d+)\]\s*(.*)$', text, re.M)
        if code or not lines:
            self.rep.add(phase, 'jetson', name, '', '', '0', 'SKIP', critical,
                         'Không đọc được log kernel. Chạy: sudo usermod -aG adm $USER rồi đăng nhập lại.')
            return
        # journalctl prefixes the hostname, which has no place in a shared CSV.
        bad = [re.sub(r'^\S+ kernel: ', '', msg) for t, msg in lines if float(t) >= since and KERNEL_BAD.search(msg)]
        self.rep.ok(phase, 'jetson', name, not bad, len(bad), '0', critical,
                    'Lỗi USB/nguồn/đĩa trong kernel: ' + ' || '.join(bad[-6:]), 'FAIL' if critical else 'WARN')

    def base(self):
        self.launch('agent', 'ros2', 'run', 'micro_ros_agent', 'micro_ros_agent', 'serial', '--dev', BASE_PORT,
                    '-b', str(ESP_BAUD))
        self.check_base('base', self.args.duration)

    def check_base(self, p, duration):
        """Robot must be stationary."""
        r, add, ok, band = self.robot, self.rep.add, self.rep.ok, self.rep.band
        up = r.spin(25, lambda: r.diag.get('agent_connected') == 'true')
        ok(p, 'esp32', 'agent_connected', up, up, 'True',
           note='ESP32 không trả lời micro-ROS trong 25 s. Kiểm tra nguồn, cáp, firmware esp32s3_microros. '
                + self.log_tail('agent'))
        if not up:
            if p == 'base' and not self.args.attach:
                self.stop_all()  # release the port before listening to it
                try:
                    before = listen_esp32(BASE_PORT)
                    old_baud = listen_esp32(BASE_PORT, baud=ROM_BAUD)
                    boot = listen_esp32(BASE_PORT, 5.0, reset=True, baud=ROM_BAUD)
                    after = listen_esp32(BASE_PORT)
                    code, advice = explain_esp32(before, old_baud, boot, after)
                    text = re.sub(r'[^ -~]+', ' ', boot.decode('ascii', 'replace'))[:300]
                    add(p, 'esp32', 'uart_probe', code, '', 'MICROROS_ALIVE', 'FAIL', True,
                        f'{advice} [{len(before)} byte trước reset, {len(boot)} byte khi khởi động: {text}]')
                except OSError as exc:
                    add(p, 'esp32', 'uart_probe', '', '', '', 'SKIP', True, f'Không nghe được {BASE_PORT}: {exc}')
            return False
        r.spin(12, lambda: r.t.get('imu') and r.t.get('joint'))  # IMU retries every 2 s; gyro bias needs ~2 s
        r.spin(3)
        r.reset()
        r.spin(duration)
        self.eval_base(p)
        for key in ('stop_reason', 'calibration', 'transport', 'imu_startup', 'imu_first_sample_ms',
                    'imu_i2c_detail', 'imu_i2c_errors', 'link_stats', 'publish_errors', 'encoder_available'):
            add(p, 'esp32', f'diag_{key}', r.diag.get(key, ''), '', '', 'INFO')
        return True

    def eval_base(self, p):
        r, ok, band = self.robot, self.rep.ok, self.rep.band
        d = r.diag
        band(p, 'esp32', 'diagnostics_rate', r.rate('diag'), 'Hz', (0.8, 1.3), (0.5, 2), note='UART mất gói.')
        band(p, 'esp32', 'diagnostics_max_gap', r.gap('diag'), 's', (0, 2.5), (0, 4), note='Kết nối ESP32 ngắt quãng.')
        ok(p, 'esp32', 'restarts', r.restarts == 0, r.restarts, '0',
           note='Bộ đếm mẫu bị lùi: ESP32 đã khởi động lại, nghi sụt nguồn.')
        ok(p, 'esp32', 'time_sync', d.get('time_sync') == 'synced', d.get('time_sync'), 'synced')
        ok(p, 'esp32', 'motor_enabled', d.get('motor_enabled') == 'true', d.get('motor_enabled'), 'true')
        pwm = max((float(np.abs(r.arr(f'diag.pwm_{w}')).max(initial=0)) for w in WHEELS))
        ok(p, 'motor', 'pwm_idle', pwm == 0, pwm, '0', note='PWM khác 0 khi không có lệnh. NGẮT NGUỒN MOTOR.')

        good = d.get('imu_initialized') == 'true' and d.get('imu_status') == 'OK'
        ok(p, 'imu', 'status', good, f"{d.get('imu_initialized')}/{d.get('imu_status')}", 'true/OK',
           note='Xem docs/microros_jetson.md, phần IMU mất phản hồi. PROBE_NACK_ADDR: kiểm tra VCC, GND, SDA16, SCL17.')
        band(p, 'imu', 'rate', r.rate('imu'), 'Hz', (15, 25), (10, 30), note='Danh định 20 Hz.')
        if len(r.t.get('imu', [])) >= 20:
            band(p, 'imu', 'max_gap', r.gap('imu'), 's', (0, 0.25), (0, 0.6), note='EKF timeout 0,25 s.')
            band(p, 'imu', 'latency_median', np.median(r.arr('imu.latency_s')), 's', (-0.02, 0.1), (-0.1, 0.25),
                 note='Lệch đồng bộ thời gian ESP32 và Jetson.')
            acc = np.stack([r.arr(f'imu.a{c}') for c in 'xyz'])
            gyr = np.stack([r.arr(f'imu.g{c}') for c in 'xyz'])
            mean = acc.mean(axis=1)
            band(p, 'imu', 'accel_norm', np.linalg.norm(mean), 'm/s2', (9.4, 10.2), (9.0, 10.6),
                 note='Trọng lực đo sai: thang đo hoặc cảm biến lỗi.')
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, mean[2] / max(np.linalg.norm(mean), 1e-6)))))
            band(p, 'imu', 'tilt_from_vertical', tilt, 'deg', (0, 5), (0, 12),
                 note='IMU lắp nghiêng hoặc ngược, hoặc xe không đặt trên mặt phẳng.')
            band(p, 'imu', 'accel_noise_std', acc.std(axis=1).max(), 'm/s2', (1e-4, 0.2), (1e-4, 0.6),
                 note='0 là dữ liệu đứng, lớn là rung hoặc xe bị chạm khi đo.')
            band(p, 'imu', 'gyro_noise_std', gyr.std(axis=1).max(), 'rad/s', (1e-6, 0.02), (1e-6, 0.06),
                 note='0 là dữ liệu đứng, lớn là rung hoặc xe bị chạm khi đo.')
            band(p, 'imu', 'gyro_bias', np.abs(gyr.mean(axis=1)).max(), 'rad/s', (0, 0.01), (0, 0.03),
                 note='Con quay còn trôi khi đứng yên.')

        enc = d.get('encoder_available', '')
        ok(p, 'encoder', 'ready', enc.startswith('ready'), enc.split(' ')[0], 'ready')
        band(p, 'encoder', 'rate', r.rate('joint'), 'Hz', (15, 25), (10, 30), note='Danh định 20 Hz.')
        if r.t.get('joint'):
            move = max(float(np.ptp(r.arr(f'joint.pos_{w}'))) for w in WHEELS)
            band(p, 'encoder', 'idle_motion', move, 'rad', (0, 0.03), (0, 0.1),
                 note='Encoder đếm khi bánh đứng yên: nhiễu, dây lỏng hoặc xe bị đẩy.')

    def lidar(self):
        self.launch('lidar', 'ros2', 'run', 'sllidar_ros2', 'sllidar_node', '--ros-args', '-r',
                    '__node:=sllidar_node', '--params-file', str(ROOT / 'ros2/dynamuhsim_lidar/config/c1.yaml'))
        r = self.robot
        r.spin(20, lambda: len(r.t.get('scan', [])) > 3)
        r.reset()
        r.spin(self.args.duration)
        self.eval_lidar('lidar')
        # The driver prints the numeric status (0 good, 1 warning, 2 error), then the word.
        health = re.findall(r'health status\s*:\s*(\w+)', self.log_text('lidar'), re.I)
        if health:
            good = all(x.lower() in ('0', 'ok') for x in health)
            self.rep.ok('lidar', 'lidar', 'driver_health', good, ' '.join(health), '0 / OK')

    def eval_lidar(self, p):
        r, band, ok = self.robot, self.rep.band, self.rep.ok
        band(p, 'lidar', 'rate', r.rate('scan'), 'Hz', (8.5, 12), (6, 15),
             note='Danh định 10 Hz. ' + self.log_tail('lidar'))
        if not r.t.get('scan'):
            return
        band(p, 'lidar', 'max_gap', r.gap('scan'), 's', (0, 0.35), (0, 0.8), note='Mất vòng quét.')
        band(p, 'lidar', 'beams', np.median(r.arr('scan.beams')), '', (300, 4000), (180, 4000))
        band(p, 'lidar', 'valid_ratio', r.arr('scan.valid_ratio').mean(), '', (0.6, 1), (0.3, 1),
             note='Ít tia hợp lệ: kính bẩn, bị che hoặc phòng quá rộng.')
        dead = [i * 30 for i in range(12) if np.mean(r.v.get(f'scan.sector_{i}', [0])) < 0.1]
        ok(p, 'lidar', 'dead_sectors_30deg', len(dead) <= 2, len(dead), '<= 2', False,
           f'Các cung không có tia (độ, tính từ tia đầu): {dead}', 'WARN')
        self.rep.add(p, 'lidar', 'returns_under_15cm', r.arr('scan.near_ratio').mean(), 'ratio', '', 'INFO', False,
                     'Tia chạm thân xe hoặc dây.')
        ok(p, 'lidar', 'frozen', r.arr('scan.frozen').mean() < 0.2, r.arr('scan.frozen').mean(), '< 0.2',
           note='Vòng quét lặp y hệt.')

    def camera(self):
        self.launch('camera', 'ros2', 'run', 'realsense2_camera', 'realsense2_camera_node', '--ros-args',
                    '-r', '__ns:=/camera', '-r', '__node:=camera', '--params-file',
                    str(ROOT / 'ros2/dynamuhsim_bringup/config/d435i.yaml'))
        r = self.robot
        r.images(True)
        r.spin(25, lambda: all(len(r.t.get(s, [])) > 3 for s in ('color', 'depth', 'aligned')))
        r.spin(2)  # auto exposure
        r.reset()
        r.spin(self.args.duration)
        self.eval_camera('camera')
        r.images(False)

    def eval_camera(self, p):
        r, band, ok = self.robot, self.rep.band, self.rep.ok
        for s in ('color', 'depth', 'aligned'):
            band(p, 'camera', f'{s}_frame_rate', r.rate(f'{s}_info'), 'Hz', (12, 17), (7, 32),
                 note='Đo theo camera_info, danh định 15 Hz. ' + self.log_tail('camera'))
            band(p, 'camera', f'{s}_max_gap', r.gap(f'{s}_info'), 's', (0, 0.5), (0, 1.5), note='Camera bị khựng.')
            got = bool(r.t.get(s))
            ok(p, 'camera', f'{s}_image_received', got, got, 'True', note='Có camera_info nhưng không nhận được ảnh.')
            self.rep.add(p, 'camera', f'{s}_image_received_rate', r.rate(s), 'Hz', '', 'INFO', False,
                         'Số ảnh script nhận được, có thể thấp hơn tốc độ camera do truyền DDS.')
            if not got:
                continue
            ok(p, 'camera', f'{s}_format', str(r.latest.get(s, '')).startswith('640x480'), r.latest.get(s), '640x480')
            ok(p, 'camera', f'{s}_frozen', r.arr(f'{s}.frozen').mean() < 0.2, r.arr(f'{s}.frozen').mean(), '< 0.2',
               note='Ảnh lặp y hệt.')
        if r.t.get('color'):
            band(p, 'camera', 'color_brightness', r.arr('color.brightness').mean(), '0-255', (30, 225), (10, 245),
                 note='Quá tối hoặc cháy sáng, kiểm tra nắp che và ánh sáng.')
            band(p, 'camera', 'color_contrast', r.arr('color.contrast').mean(), '', (10, 130), (4, 130),
                 note='Ảnh gần như một màu, có thể bị che.')
        if r.t.get('depth'):
            band(p, 'camera', 'depth_valid_ratio', r.arr('depth.valid_ratio').mean(), '', (0.5, 1), (0.2, 1),
                 note='Thiếu độ sâu: vật quá gần, tường trơn hoặc ống kính bẩn.')
            med = r.arr('depth.median_m')
            med = med[np.isfinite(med)]
            self.rep.add(p, 'camera', 'depth_median', np.median(med) if med.size else math.nan, 'm', '', 'INFO')
        fx = r.latest.get('fx', 0.0)
        band(p, 'camera', 'color_fx', fx, 'px', (400, 900), (300, 1200), note='Thiếu hoặc sai camera_info.')

    def webcam(self):
        self.eval_webcam('webcam', self.shoot())

    @staticmethod
    def shoot():
        started = time.monotonic()
        try:
            _, w, h, jpeg = room_camera.capture_webcam(room_camera.DEFAULT_CAMERA_NAME, 90, 12.0)
            import cv2
            gray = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)
            return w, h, float(gray.mean()), float(cv2.Laplacian(gray, cv2.CV_64F).var()), time.monotonic() - started
        except Exception as exc:  # any failure is a result to record
            return exc

    def eval_webcam(self, p, shot):
        failed = isinstance(shot, Exception)
        self.rep.ok(p, 'webcam', 'capture', not failed, not failed, 'True', False, shot, 'WARN')
        if failed:
            return
        w, h, bright, sharp, seconds = shot
        self.rep.add(p, 'webcam', 'resolution', f'{w}x{h}', '', '', 'INFO', False)
        self.rep.add(p, 'webcam', 'sharpness_laplacian', sharp, '', '', 'INFO', False, 'Thấp là mờ hoặc cảnh trơn.')
        self.rep.band(p, 'webcam', 'brightness', bright, '0-255', (30, 225), (0, 255), False, 'Quá tối hoặc cháy sáng.')
        self.rep.band(p, 'webcam', 'capture_time', seconds, 's', (0, 5), (0, 12), False,
                      'goal_snapshot chỉ chờ 5 s.')

    def system(self):
        """All sensors through the repo's own launch file, no command source, robot stationary."""
        import tf2_ros
        p, r = 'system', self.robot
        self.launch('system', 'ros2', 'launch', 'dynamuhsim_bringup', 'robot.launch.py', 'use_agent:=true',
                    'use_lidar:=true', 'use_camera:=true', 'use_ekf:=true', 'use_odom:=true',
                    'adaptive_odom_mode:=off', 'rviz:=false')
        buffer = tf2_ros.Buffer()
        listener = tf2_ros.TransformListener(buffer, r.node)
        r.images(True)
        needed = ('diag', 'imu', 'joint', 'scan', 'color', 'depth', 'aligned', 'wheel_odom', 'ekf_odom')
        up = r.spin(45, lambda: all(len(r.t.get(s, [])) > 3 for s in needed))
        missing = [s for s in needed if len(r.t.get(s, [])) <= 3]
        self.rep.ok(p, 'system', 'all_streams_up', up, up, 'True',
                    note=f'Thiếu: {missing}. ' + self.log_tail('system'))
        r.spin(4)
        r.reset()
        shots = []
        thread = threading.Thread(target=lambda: shots.append(self.shoot()), daemon=True)
        thread.start()
        r.spin(self.args.system_duration)
        self.eval_base(p)
        self.eval_lidar(p)
        self.eval_camera(p)
        self.rep.band(p, 'odometry', 'wheel_odom_rate', r.rate('wheel_odom'), 'Hz', (15, 25), (10, 30))
        self.rep.band(p, 'odometry', 'ekf_rate', r.rate('ekf_odom'), 'Hz', (25, 35), (15, 40))
        for s in ('wheel_odom', 'ekf_odom'):
            if r.t.get(s):
                x, y, yaw = (r.arr(f'{s}.{k}') for k in ('x', 'y', 'yaw'))
                self.rep.band(p, 'odometry', f'{s}_idle_drift', math.hypot(x[-1] - x[0], y[-1] - y[0]), 'm',
                              (0, 0.01), (0, 0.05), note='Vị trí trôi khi xe đứng yên.')
                dyaw = abs(math.degrees(math.atan2(math.sin(yaw[-1] - yaw[0]), math.cos(yaw[-1] - yaw[0]))))
                self.rep.band(p, 'odometry', f'{s}_idle_yaw_drift', dyaw * 60 / self.args.system_duration, 'deg/min',
                              (0, 1), (0, 5), note='Hướng trôi khi xe đứng yên.')
        for parent, child in (('odom', 'base_footprint'), ('base_link', 'laser_frame'), ('base_link', 'imu_link'),
                              ('base_link', 'camera_link'), ('camera_link', 'camera_color_optical_frame')):
            found = bool(buffer.can_transform(parent, child, Time()))
            self.rep.ok(p, 'tf', f'{parent}__{child}', found, found, 'True', note='Thiếu TF.')
        thread.join(15)
        self.eval_webcam(p, shots[0] if shots else RuntimeError('Webcam không trả kết quả'))
        self.eval_jetson(p)
        listener.unregister()
        r.images(False)

    def eval_jetson(self, p):
        r, band, ok = self.robot, self.rep.band, self.rep.ok
        band(p, 'jetson', 'ram_available_min', r.arr('jetson.mem_available_mib').min(), 'MiB', (1500, 1e6), (700, 1e6),
             note='YOLO và STGCNN cần thêm RAM.')
        band(p, 'jetson', 'cpu_mean', r.arr('jetson.cpu_percent').mean(), '%', (0, 70), (0, 90),
             note='Còn ít CPU cho Nav2.')
        temp, vdd = r.arr('jetson.temp_max_c'), r.arr('jetson.vdd_in_v')
        if temp.size:
            band(p, 'jetson', 'temp_max', temp.max(), 'C', (0, 75), (0, 88), note='Kiểm tra quạt.')
        else:
            self.rep.add(p, 'jetson', 'temp_max', '', 'C', '', 'SKIP', True, 'Không đọc được nhiệt độ.')
        if vdd.size:
            band(p, 'jetson', 'vdd_in_min', vdd.min(), 'V', (4.8, 5.25), (4.65, 5.35),
                 note='Đường nguồn module bị sụt.')
            self.rep.add(p, 'jetson', 'vdd_in_power_max', r.arr('jetson.vdd_in_w').max(), 'W', '', 'INFO')
        else:
            self.rep.add(p, 'jetson', 'vdd_in_min', '', 'V', '', 'SKIP', True, 'Không đọc được INA3221.')
        events = sum(int(a.max() - a.min()) for k in r.v if k.startswith('jetson.oc') for a in [r.arr(k)])
        ok(p, 'jetson', 'overcurrent_events', events == 0, events, '0', note='Bộ đếm quá dòng tăng khi đo.')
        ok(p, 'jetson', 'oom_kills', np.ptp(r.arr('jetson.oom_kill')) == 0, np.ptp(r.arr('jetson.oom_kill')), '0')

    # Motors ------------------------------------------------------------------------
    def motors(self):
        p, r = 'motors', self.robot
        self.rep.add(p, 'motor', 'stack', 'full sensor stack' if self.procs else 'agent only', '', '', 'INFO')
        if not self.procs:
            self.launch('agent', 'ros2', 'run', 'micro_ros_agent', 'micro_ros_agent', 'serial', '--dev', BASE_PORT,
                        '-b', str(ESP_BAUD))
            r.diag = {}
        ready = r.spin(25, lambda: r.diag.get('motor_enabled') == 'true' and r.diag.get('time_sync') == 'synced'
                       and r.diag.get('encoder_available', '').startswith('ready') and 'joint' in r.t)
        self.rep.ok(p, 'motor', 'precondition', ready, ready, 'True', note=f'ESP32 chưa sẵn sàng: {r.diag}')
        others = r.node.count_publishers(CMD_TOPIC)
        self.rep.ok(p, 'motor', 'no_other_publisher', others == 0, others, '0',
                    note=f'Có nguồn khác đang phát {CMD_TOPIC}. Không chạy motor.')
        if not ready or others:
            return
        print('\n*** THỬ ĐỘNG CƠ: CẢ 4 BÁNH SẼ QUAY ***\n'
              'Kê xe để cả 4 bánh rời mặt đất, dọn dây và tay khỏi bánh, giữ tay ở công tắc nguồn motor.\n'
              'Bật nguồn motor rồi gõ đúng chữ  KE XONG  để chạy, phím khác để bỏ qua.')
        if ask('> ').upper() != 'KE XONG':
            self.rep.add(p, 'motor', 'operator_confirm', 'declined', '', 'KE XONG', 'SKIP', True, 'Người vận hành bỏ qua.')
            return
        self.rep.add(p, 'motor', 'operator_confirm', 'wheels raised', '', 'KE XONG', 'PASS')
        self.pub = r.node.create_publisher(Twist, CMD_TOPIC, QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1))
        r.trace = Csv(self.out / 'motor_trace.csv',
                      ['elapsed_s', 'pulse', 't_pulse_s'] + [f'target_{w}' for w in WHEELS] +
                      [f'vel_{w}' for w in WHEELS] + [f'pwm_{w}_1hz' for w in WHEELS])
        # v is the rim speed of a driven wheel. The four pair pulses isolate each wheel.
        v, h = 0.2, 0.1
        turn = h / HALF_SUM
        pulses = [('pair_FL_RR', h, -h, 0, 'FL và RR quay TIẾN, hai bánh kia đứng yên'),
                  ('pair_FR_RL', h, h, 0, 'FR và RL quay TIẾN, hai bánh kia đứng yên'),
                  ('left_side', h, 0, -turn, 'FL và RL quay TIẾN, bên phải đứng yên'),
                  ('right_side', h, 0, turn, 'FR và RR quay TIẾN, bên trái đứng yên'),
                  ('forward', v, 0, 0, None), ('backward', -v, 0, 0, None),
                  ('strafe_left', 0, v, 0, None), ('rotate_left', 0, 0, v / HALF_SUM, None)]
        r.reset()
        try:
            r.spin(2)
            self.first_enc = self.ticks()
            for name, vx, vy, wz, seen in pulses:
                if not self.pulse(name, vx, vy, wz):
                    self.rep.add(p, 'motor', 'sequence_completed', False, '', 'True', 'FAIL', True,
                                 f'Dừng ở xung {name}. Ngắt nguồn motor rồi kiểm tra dây motor và encoder.')
                    return
                if seen:
                    answer = ask(f'  Có đúng là {seen}? [y/n] > ').lower()
                    self.rep.ok(p, 'motor', f'{name}_observed', answer == 'y', answer, 'y',
                                note=f'Mắt thường không thấy: {seen}. Kiểm tra mapping dây motor/encoder.')
                    if answer != 'y':
                        self.rep.add(p, 'motor', 'sequence_completed', False, '', 'True', 'FAIL', True, 'Sai mapping bánh.')
                        return
            self.deadman()
            self.rep.add(p, 'motor', 'sequence_completed', True, '', 'True', 'PASS')
        finally:
            self.zero(0.5)
        self.encoder_errors()
        self.rep.ok(p, 'esp32', 'restarts', r.restarts == 0, r.restarts, '0',
                    note='ESP32 khởi động lại khi motor chạy: sụt nguồn hoặc nhiễu.')
        if self.procs and self.procs[0][0] == 'system':
            self.eval_jetson(p)
            r.images(True)
            for s, limit in (('imu', 1.0), ('scan', 1.0), ('color', 2.0)):
                # input() pauses reception, so test the live streams once more instead of past gaps.
                r.t.pop(s, None)
                alive = r.spin(limit * 3, lambda s=s: len(r.t.get(s, [])) >= 3)
                self.rep.ok(p, 'system', f'{s}_alive_after_motors', alive, alive, 'True',
                            note='Cảm biến mất sau khi motor chạy.')

    def send(self, vx=0.0, vy=0.0, wz=0.0):
        m = Twist()
        m.linear.x, m.linear.y, m.angular.z = float(vx), float(vy), float(wz)
        self.pub.publish(m)

    def zero(self, seconds):
        """Zero command also opens the firmware latch (WAITING_ZERO_CMD)."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.send()
            self.robot.spin(0.05)

    @staticmethod
    def targets(vx, vy, wz):
        t = HALF_SUM * wz
        return [x / RADIUS for x in (vx - vy - t, vx + vy + t, vx + vy - t, vx - vy + t)]

    def pulse(self, name, vx, vy, wz, seconds=2.2, judge=True):
        r, target = self.robot, self.targets(vx, vy, wz)
        self.zero(0.8)
        r.spin(0.05)
        start, rows, abort = time.monotonic(), [], None
        pwm_from = {w: len(r.v.get(f'diag.pwm_{w}', [])) for w in WHEELS}

        def on_joint(vel):
            t = time.monotonic() - start
            rows.append((t, vel))
            r.trace.write([[round(time.monotonic() - r.start, 2), name, round(t, 3)] + [round(x, 3) for x in target] +
                           [round(x, 3) for x in vel] + [r.diag.get(f'applied_pwm_{w}', '') for w in WHEELS]])

        r.on_joint = on_joint
        print(f'  Xung {name}...')
        try:
            while (t := time.monotonic() - start) < seconds:
                self.send(vx, vy, wz)
                r.spin(0.05)
                if not rows:
                    if t > 0.6:
                        abort = 'mất dữ liệu encoder'
                elif time.monotonic() - start - rows[-1][0] > 0.4:
                    abort = 'mất dữ liệu encoder'
                elif max(abs(x) for x in rows[-1][1]) > MAX_WHEEL:
                    abort = f'bánh vượt {MAX_WHEEL} rad/s'
                elif t > 1.0 and any(abs(g) > 0.5 and abs(x) < 0.3 for g, x in zip(target, rows[-1][1])):
                    abort = 'bánh được lệnh nhưng encoder báo đứng yên (mất nguồn motor, đứt dây hoặc kẹt)'
                if abort:
                    break
        finally:
            if judge or abort:
                self.zero(0.6)
            r.on_joint = None
        if abort:
            self.rep.add('motors', 'motor', f'{name}_abort', abort, '', 'none', 'FAIL', True,
                         f'vận tốc cuối (FL,FR,RL,RR): {[round(x, 2) for x in rows[-1][1]] if rows else None}')
        if not judge:
            return not abort
        steady = np.array([vel for t, vel in rows if 0.9 <= t <= seconds])
        if not len(steady):
            return False
        for i, w in enumerate(WHEELS):
            mean = float(steady[:, i].mean())
            if abs(target[i]) > 0.5:
                self.rep.band('motors', f'wheel_{w}', f'{name}_speed_ratio', mean / target[i], 'x', (0.85, 1.15), (0.6, 1.4),
                              note=f'Đích {target[i]:.2f} rad/s, đo {mean:.2f}. Âm là ngược chiều.')
                pwm = np.abs(r.arr(f'diag.pwm_{w}')[pwm_from[w]:])
                if pwm.size and pwm.max() > 0:
                    self.rep.band('motors', f'wheel_{w}', f'{name}_pwm_max', pwm.max(), '0-255', (0, 200), (0, 240), False,
                                  'PWM cao bất thường khi không tải: ma sát, driver hoặc nguồn yếu.')
            else:
                self.rep.band('motors', f'wheel_{w}', f'{name}_should_be_still', abs(mean), 'rad/s', (0, 0.3), (0, 0.8),
                              note='Bánh không được lệnh mà quay: sai mapping motor/encoder.')
        return not abort

    def deadman(self):
        """Stop publishing without a zero command. Firmware must stop alone after 300 ms."""
        r = self.robot
        if not self.pulse('deadman', 0.2, 0, 0, 1.5, judge=False):
            return
        last = time.monotonic()
        r.latest.pop('joint', None)
        stopped = r.spin(3, lambda: 'joint' in r.latest and max(abs(x) for x in r.latest['joint'][1]) < 0.3)
        took = time.monotonic() - last if stopped else math.inf
        r.spin(1.5)  # diagnostics are 1 Hz
        reason = r.diag.get('stop_reason')
        self.zero(0.5)
        self.rep.band('motors', 'motor', 'deadman_stop_time', took, 's', (0, 0.9), (0, 1.3),
                      note='Xe không tự dừng kịp khi mất lệnh. KHÔNG chạy xe.')
        self.rep.ok('motors', 'motor', 'deadman_reason', reason == 'CMD_TIMEOUT', reason, 'CMD_TIMEOUT')

    def ticks(self):
        m = re.search(r'ticks=([-\d,]+) inv=([\d,]+)', self.robot.diag.get('encoder_available', ''))
        if not m:
            return None
        parts = [[int(x) for x in g.split(',') if x not in ('', '-')] for g in m.groups()]
        return parts if all(len(x) == 4 for x in parts) else None

    def encoder_errors(self):
        self.robot.spin(1.5)
        end = self.ticks()
        if not end or not self.first_enc:
            self.rep.add('motors', 'encoder', 'invalid_transitions', '', '', '', 'SKIP', False, 'Không đọc được bộ đếm.')
            return
        travelled = np.zeros(4)
        for i, w in enumerate(WHEELS):
            travelled[i] = np.abs(np.diff(self.robot.arr(f'joint.pos_{w}'))).sum() / (2 * math.pi) * 900.8
            bad = end[1][i] - self.first_enc[1][i]
            self.rep.band('motors', f'wheel_{w}', 'encoder_invalid_ratio', bad / max(travelled[i], 1), '', (0, 0.005),
                          (0, 0.03), note=f'{bad} chuyển trạng thái A/B sai: nhiễu, dây lỏng hoặc sai mức logic.')

    # Run -----------------------------------------------------------------------------
    def conflicts(self):
        found = set()
        for d in Path('/proc').glob('[0-9]*'):
            try:
                argv = (d / 'cmdline').read_bytes().decode(errors='replace').split('\0')
            except OSError:
                continue
            found |= {os.path.basename(a) for a in argv[:2]} & STACK
            if 'jetson_bridge' in ' '.join(argv[:4]) and 'python' in argv[0]:
                found.add('jetson_bridge')
        return sorted(found)

    def run(self):
        busy = [] if self.args.attach else self.conflicts()
        if busy:
            self.rep.add('static', 'software', 'no_running_stack', ' '.join(busy), '', 'none', 'FAIL', True,
                         'Đang có tiến trình robot giữ cổng. Dừng phiên cũ (bash stop_robot.sh) rồi chạy lại.')
            return
        for name in self.args.only:
            print(f'\n=== {name} ===')
            self.robot.phase = name
            self.robot.reset()
            self.robot.diag = {}
            self.guard(name, getattr(self, name))
            if self.args.motors and name == 'base' and any(x[2] == 'agent_connected' and x[3] == 'FAIL'
                                                            for x in self.rep.rows):
                print('\nESP32 chưa trả lời nên KHÔNG thể thử motor. Dừng sớm, sửa ESP32 rồi chạy lại.')
                self.stop_all()
                break
            keep = name == 'system' and self.args.motors
            if not keep:
                self.stop_all()
        if self.args.motors:
            print('\n=== motors ===')
            self.robot.phase = 'motors'
            fails = self.rep.critical_fails()
            if fails:
                self.rep.add('motors', 'motor', 'sequence_completed', False, '', 'True', 'SKIP', True,
                             'Còn lỗi quan trọng, không cho motor chạy: ' + ', '.join(f'{r[1]}.{r[2]}' for r in fails[:8]))
            else:
                self.guard('motors', self.motors)
            self.stop_all()
        self.kernel('final', self.kernel_start, 'kernel_errors_during_test')

    def guard(self, name, call):
        try:
            call()
            self.done.append(name)
        except Exception as exc:
            self.rep.add(name, 'checker', 'exception', type(exc).__name__, '', 'none', 'FAIL', True, exc)

    def verdict(self, interrupted):
        rows = self.rep.rows
        missing = [x for x in PHASES + ['motors'] if x not in self.done]
        skipped = [f'{r[1]}.{r[2]}' for r in rows if r[3] == 'SKIP' and r[4]]
        fails = [f'{r[1]}.{r[2]}' for r in self.rep.critical_fails()]
        warns = [f'{r[1]}.{r[2]}' for r in rows if r[3] == 'WARN' or (r[3] == 'FAIL' and not r[4])]
        if fails:
            result, note = 'NOT_READY', 'Lỗi: ' + ', '.join(dict.fromkeys(fails))
        elif interrupted or missing or skipped:
            result, note = 'INCOMPLETE', f'Chưa kiểm tra đủ. Pha thiếu: {missing}. Mục bỏ qua: {skipped}'
        elif warns:
            result, note = 'READY_WITH_WARNINGS', 'Cảnh báo: ' + ', '.join(dict.fromkeys(warns))
        else:
            result, note = 'READY', 'Đạt mọi mục đã đo.'
        self.rep.add('final', 'overall', 'verdict', result, '', 'READY', 'INFO', True, note)
        return result, note

    def close(self):
        self.stop_all()
        self.robot.node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--only', default=','.join(PHASES), help='Danh sách pha, vd. base,lidar')
    parser.add_argument('--motors', action='store_true', help='Thêm thử động cơ. PHẢI kê 4 bánh khỏi mặt đất')
    parser.add_argument('--duration', type=float, default=8, help='Giây đo mỗi thành phần')
    parser.add_argument('--system-duration', type=float, default=20, help='Giây đo tổng hợp')
    parser.add_argument('--attach', action='store_true', help='Đo hệ thống đang chạy, không tự mở driver')
    parser.add_argument('--out', type=Path, default=Path.home() / 'hw_check_logs')
    args = parser.parse_args()
    args.only = [x for x in args.only.split(',') if x]
    if set(args.only) - set(PHASES):
        parser.error(f'--only chỉ nhận: {",".join(PHASES)}')
    if args.duration < 5 or args.system_duration < 5:
        parser.error('Thời gian đo tối thiểu 5 giây')
    if args.motors and not sys.stdin.isatty():
        parser.error('--motors cần người vận hành ở terminal')

    def terminate(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, terminate)
    signal.signal(signal.SIGHUP, terminate)
    out = args.out.expanduser() / datetime.now().strftime('%Y%m%d_%H%M%S')
    out.mkdir(parents=True)
    print(f'Kết quả: {out}\nĐặt xe đứng yên trên mặt phẳng, không chạm vào xe khi đang đo.')
    checker, interrupted = Checker(args, out), False
    try:
        checker.run()
    except KeyboardInterrupt:
        interrupted = True
        print('\nĐã dừng theo yêu cầu.')
    finally:
        checker.close()
    result, note = checker.verdict(interrupted)
    shutil.copy(HERE / 'PROMPT_AI.md', out)
    bundle = out.with_suffix('.tar.gz')
    with tarfile.open(bundle, 'w:gz') as tar:
        for f in [*sorted(out.glob('*.csv')), out / 'PROMPT_AI.md']:
            tar.add(f, arcname=f'{out.name}/{f.name}')
    print(f'\n===== {result} =====\n{note}\nCSV: {out}\nGói gửi AI: {bundle}')
    return {'READY': 0, 'READY_WITH_WARNINGS': 0, 'NOT_READY': 1, 'INCOMPLETE': 3}[result]


if __name__ == '__main__':
    raise SystemExit(main())
