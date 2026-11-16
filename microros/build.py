#!/usr/bin/env python3
"""Build/upload only micro-ROS in a space-free staging tree; never copy secrets.

Upstream library_builder.py interpolates unquoted paths into shell commands.
An isolated copy avoids changing upstream or any web environment setting.
"""
import argparse
import os
from pathlib import Path
import shutil
import subprocess

ROOT=Path(__file__).resolve().parents[1]


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--upload', action='store_true', help='Explicit operator upload only')
    parser.add_argument('--port')
    parser.add_argument('--distro', choices=['jazzy','humble','kilted'], default='jazzy')
    parser.add_argument('--stage', type=Path, default=Path('/tmp/dynamuhsim-microros'))
    args=parser.parse_args()
    stage=args.stage.resolve()
    if any(c.isspace() for c in str(stage)) or stage==ROOT:
        parser.error('Staging directory must be separate and contain no whitespace')
    if args.upload and not args.port:
        parser.error('--upload requires --port from the actual device list')
    stage.mkdir(parents=True,exist_ok=True)
    files=['platformio.ini','src/drivers/motor_driver.cpp','src/drivers/imu_driver.cpp',
           'src/communication/command_lease.cpp','include/config/pins.h','include/config/settings.h',
           'include/core/types.h','include/communication/types.h','include/communication/command_lease.h',
           'include/drivers/motor_driver.h','include/drivers/imu_driver.h','microros/colcon.meta',
           'microros/pio_compat.py','microros/ros_asserts.h']
    files += [str(p.relative_to(ROOT)) for directory in ('include/microros','microros/src')
              for p in (ROOT/directory).glob('*') if p.is_file()]
    for name in files:
        dest=stage/name
        dest.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(ROOT/name,dest)
    ini=stage/'platformio.ini'
    ini.write_text(ini.read_text().replace('board_microros_distro = jazzy',
                                         'board_microros_distro = '+args.distro))
    pio=Path.home()/'.platformio/penv/bin/pio'
    command=[str(pio),'run','--project-dir',str(stage),'-e','esp32s3_microros','-j','1']
    if args.upload: command += ['-t','upload','--upload-port',args.port]
    # Finite build. Does not source ROS or alter a Jetson installation.
    env=os.environ.copy()
    result=subprocess.run(command,env=env,timeout=1200)
    raise SystemExit(result.returncode)


if __name__=='__main__':
    main()
