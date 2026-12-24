#!/usr/bin/env python3
"""Finite host policy tests and isolation checks; no ROS installation/hardware."""
import argparse
import configparser
import pathlib
import re
import subprocess
import tempfile

ROOT=pathlib.Path(__file__).resolve().parents[2]


def check_baud():
    """Firmware, Agent launches and host tools must agree, or every ESP32 topic is lost."""
    def rates(path, pattern):
        found=set(re.findall(pattern,(ROOT/path).read_text(encoding='utf-8')))
        assert found,f'{path}: baud not found'
        return found
    baud=rates('include/config/settings.h',r'SERIAL_BAUD = (\d+);')
    launch='ros2/dynamuhsim_bringup/launch/'
    for path,pattern in {
        'platformio.ini': r'monitor_speed = (\d+)',
        launch+'robot.launch.py': r'"agent_baud", default_value="(\d+)"',
        launch+'wheel_odom.launch.py': r'"agent_baud", default_value="(\d+)"',
        'microros/calibrate_encoders.py': r'"--baud", type=int, default=(\d+)',
        'hardware_tests/jetson_check/hw_check.py': r'ESP_BAUD = (\d+)',
        'docs/microros_jetson.md': r' -b (\d+) -v4',
        'config.md': r'SERIAL_BAUD = (\d+)',
    }.items():
        assert rates(path,pattern)==baud,f'{path}: {rates(path,pattern)} differs from firmware {baud}'
    for path in ('src/main.cpp','microros/src/main.cpp','hardware_tests/motor_sequence.cpp','hardware_tests/imu_accel.cpp'):
        assert not re.search(r'Serial0?\.begin\(\d',(ROOT/path).read_text(encoding='utf-8')),f'{path}: use Config::SERIAL_BAUD'
    print(f'PASS: every ESP32 serial user agrees on {baud.pop()} baud')


def main(baseline):
    check_baud()
    with tempfile.TemporaryDirectory(prefix='dynamuhsim-ros-test-') as directory:
        control = ['microros/src/control.cpp', 'src/communication/command_lease.cpp']
        encoder = ['microros/src/encoder.cpp']
        for name, sources in {
            'control': control,
            'encoder': encoder,
            'pid': control + encoder + ['microros/src/wheel_pid.cpp'],
            'telemetry': [],
        }.items():
            binary=pathlib.Path(directory)/name
            subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror','-pedantic',
                            '-DNDEBUG','-include',str(ROOT/'microros/ros_asserts.h'),
                            '-I'+str(ROOT/'include'),str(ROOT/f'microros/tests/{name}_test.cpp'),
                            *(str(ROOT/src) for src in sources),'-o',str(binary)],check=True,timeout=20)
            subprocess.run([str(binary)],check=True,timeout=5)
    before=configparser.ConfigParser(interpolation=None)
    before.read_string(subprocess.check_output(['git','show',f'{baseline}:platformio.ini'],cwd=ROOT,text=True,timeout=5))
    after=configparser.ConfigParser(interpolation=None)
    after.read(ROOT/'platformio.ini')
    for section in before.sections():
        assert dict(before[section])==dict(after[section]),section
    selection=after['env:esp32s3_microros']['build_src_filter']
    assert selection.startswith('-<*>') and '+<main.cpp>' not in selection
    assert 'device_client.cpp' not in selection and 'wifi_client.cpp' not in selection
    assert not (ROOT/'src/microros').exists()
    # The established application and backend are deliberately not edited.
    for directory in ('src','server'):
        modified=subprocess.check_output(['git','diff','--name-only',baseline,'--',directory],cwd=ROOT,text=True,timeout=5)
        assert not modified.strip(),modified
    print('PASS: original environments and all tracked web source/backend unchanged')


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--baseline', default='HEAD', help='Local revision to compare firmware isolation against')
    main(parser.parse_args().baseline)
