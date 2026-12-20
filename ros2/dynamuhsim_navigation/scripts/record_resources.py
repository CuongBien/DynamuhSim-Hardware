#!/usr/bin/python3
"""Record low-cost RAM samples while one setup/launch process exists."""
import argparse
import json
import os
from pathlib import Path
import time


def identity(pid):
    try:
        # comm may contain spaces or parentheses. Fields after it start at state.
        fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
        return None if fields[0] == 'Z' else fields[19]
    except (OSError, IndexError):
        return None


def power_and_temperature():
    result = {}
    for directory in Path('/sys/class/hwmon').glob('hwmon*'):
        try:
            if (directory / 'name').read_text().strip() != 'ina3221':
                continue
            rails = {}
            for label in directory.glob('in*_label'):
                if label.read_text().strip() not in ('VDD_IN', 'VDD_CPU_GPU_CV', 'VDD_SOC'):
                    continue
                channel = label.name[2:-6]
                voltage = int((directory / f'in{channel}_input').read_text())
                current = int((directory / f'curr{channel}_input').read_text())
                rails[label.read_text().strip()] = {
                    'millivolts': voltage, 'milliamps': current,
                    'milliwatts': voltage * current // 1000,
                }
            result['module_rails'] = rails
        except (OSError, ValueError):
            continue
    temperatures = {}
    for directory in Path('/sys/class/thermal').glob('thermal_zone*'):
        try:
            temperatures[(directory / 'type').read_text().strip()] = int((directory / 'temp').read_text())
        except (OSError, ValueError):
            continue
    if temperatures:
        result['temperature_millicelsius'] = temperatures
    return result


def sample():
    values = {}
    for line in Path('/proc/meminfo').read_text().splitlines():
        key, value = line.split(':', 1)
        if key in ('MemTotal', 'MemAvailable', 'MemFree', 'SwapTotal', 'SwapFree'):
            values[key + '_kib'] = int(value.split()[0])
    values['time'] = time.time()
    values['uptime_s'] = float(Path('/proc/uptime').read_text().split()[0])
    for line in Path('/proc/vmstat').read_text().splitlines():
        if line.startswith('oom_kill '):
            values['oom_kill'] = int(line.split()[1])
    values.update(power_and_temperature())
    return values


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--parent', type=int, required=True)
    parser.add_argument('--log', type=Path, required=True)
    args = parser.parse_args()
    original = identity(args.parent)
    if original is None:
        return
    try:
        with args.log.open('a', buffering=1) as output:
            context = {'parent_pid': args.parent,
                       'boot_id': Path('/proc/sys/kernel/random/boot_id').read_text().strip()}
            reset = Path('/sys/devices/platform/bus@0/c360000.pmc/reset_reason')
            try:
                context['reset_reason'] = reset.read_text().strip()
            except OSError:
                pass
            output.write(json.dumps(context) + '\n')
            while identity(args.parent) == original:
                output.write(json.dumps(sample()) + '\n')
                output.flush()
                os.fsync(output.fileno())
                time.sleep(1)
    except OSError as exc:
        # Diagnostics must never be a dependency for the control pipeline.
        print(f'Resource logging stopped: {exc}', flush=True)


if __name__ == '__main__':
    main()
