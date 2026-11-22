#!/usr/bin/env python3
"""Finite host policy tests and isolation checks; no ROS installation/hardware."""
import argparse
import configparser
import pathlib
import subprocess
import tempfile

ROOT=pathlib.Path(__file__).resolve().parents[2]


def main(baseline):
    with tempfile.TemporaryDirectory(prefix='dynamuhsim-ros-test-') as directory:
        binary=pathlib.Path(directory)/'policy'
        subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror','-pedantic',
                        '-DNDEBUG','-include',str(ROOT/'microros/ros_asserts.h'),
                        '-I'+str(ROOT/'include'),str(ROOT/'microros/tests/control_test.cpp'),
                        str(ROOT/'microros/src/control.cpp'),str(ROOT/'src/communication/command_lease.cpp'),
                        '-o',str(binary)],check=True,timeout=20)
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
    parser.add_argument('--baseline', default='2c08c1d', help='Local revision to compare firmware isolation against')
    main(parser.parse_args().baseline)
