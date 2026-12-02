"""Replay 3330 controller ticks without ROS or a plant; not a simulation run."""

import argparse
import csv
import math
from pathlib import Path

from wbr_hal.delay_layer import DelayLayer
from wbr_hal.plot_command_ages import FIELDS, JOINTS, validate, write_svg


def run(output: Path, cycles: int = 3330) -> int:
    if cycles < 1:
        raise ValueError('cycles must be positive')
    schedule = {joint: index * 1_000_000 for index, joint in enumerate(JOINTS)}
    layer = DelayLayer(schedule)
    output.mkdir(parents=True, exist_ok=True)
    csv_path = output / 'command_ages.csv'
    with csv_path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(FIELDS)
        tick = 0
        while tick < cycles or layer.pending:
            now = tick * 1_000_000_000 // 333
            if tick < cycles:
                for index, joint in enumerate(JOINTS):
                    value = 0.1 * math.cos(math.pi * tick / 333 + index * math.pi / 6)
                    layer.submit(joint, value, now)
            for record in layer.apply(now):
                writer.writerow(getattr(record, field) for field in FIELDS)
            tick += 1
    points = validate(csv_path, cycles, schedule)
    write_svg(output / 'command_ages.svg', points, 'Timing replay (no ROS or MuJoCo)')
    return cycles * len(JOINTS)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, default=Path('results/replay'))
    args = parser.parse_args()
    print(f'Timing replay: {run(args.output_dir)} validated records in {args.output_dir}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
