#!/usr/bin/python3
"""Check installed ELF files before launch, with no ROS graph or hardware access."""

import argparse
import os
from pathlib import Path
import struct


def check_elf(path):
    path = Path(path)
    size = path.stat().st_size
    with path.open('rb') as source:
        header = source.read(64)
        if len(header) != 64 or header[:6] != b'\x7fELF\x02\x01':
            raise ValueError(f'{path}: invalid or empty ELF ({size} bytes)')
        # ELF64 little-endian program headers delimit loadable file segments.
        offset = struct.unpack_from('<Q', header, 32)[0]
        entry_size, count = struct.unpack_from('<HH', header, 54)
        if not count or entry_size < 56 or offset + entry_size * count > size:
            raise ValueError(f'{path}: truncated ELF program headers')
        for i in range(count):
            source.seek(offset + i * entry_size)
            segment = source.read(56)
            file_offset = struct.unpack_from('<Q', segment, 8)[0]
            file_size = struct.unpack_from('<Q', segment, 32)[0]
            if file_offset + file_size > size:
                raise ValueError(f'{path}: truncated ELF segment')
    return size


def required_files(workspace, backend, synthetic=False, social=True, geometry=False):
    install = Path(workspace) / 'install'
    files = [install / 'mecanum_social_grid/lib/libsocial_grid_critic.so'] if social else []
    if social and backend == 'tensorrt':
        files.append(install / 'mecanum_social_grid/lib/libsocial_raster_cuda.so')
    if not synthetic:
        nav = install / 'dynamuhsim_navigation'
        files += [nav / 'lib/dynamuhsim_navigation/rgbd_obstacle_cloud_node',
                  nav / 'lib/libtraversability_layer.so']
        if social and not geometry:
            files.append(install / 'dynamuhsim_perception/lib/dynamuhsim_perception/human_detector_node')
    return files


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', type=Path, required=True)
    parser.add_argument('--backend', choices=['tensorrt', 'cpu'], default='tensorrt')
    parser.add_argument('--synthetic', action='store_true')
    parser.add_argument('--no-social', action='store_true')
    parser.add_argument('--geometry', action='store_true')
    parser.add_argument('--durable', action='store_true', help='Flush validated native files to storage after a build')
    args = parser.parse_args()
    try:
        files = required_files(args.workspace, args.backend, args.synthetic, not args.no_social, args.geometry)
        for path in files:
            check_elf(path)
        if args.durable:
            for path in files:
                with path.open('rb') as source:
                    os.fsync(source.fileno())
        print(f'Native runtime ELF check OK ({len(files)} files)', flush=True)
    except (OSError, ValueError) as exc:
        parser.exit(1, f'Native runtime is incomplete: {exc}\nRebuild the affected package before launching the robot.\n')


if __name__ == '__main__':
    main()
