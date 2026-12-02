"""Validate and plot the HAL CSV; no figure library is needed."""

import argparse
import csv
from html import escape
import math
from pathlib import Path
import time


JOINTS = (
    'hip_front_left', 'hip_front_right', 'hip_rear_left', 'hip_rear_right',
    'wheel_left', 'wheel_right',
)
FIELDS = ('sequence', 'joint', 'value', 'source_time_ns', 'apply_time_ns', 'age_ns')
COLORS = ('#0072b2', '#e69f00', '#009e73', '#d55e00', '#cc79a7', '#585895')


def validate(csv_path: Path, cycles: int, delay_ns: dict[str, int]):
    points = {joint: [] for joint in JOINTS}
    samples = {}
    last_apply = -1
    with csv_path.open(newline='', encoding='utf-8') as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != list(FIELDS):
            raise ValueError(f'Unexpected CSV header: {reader.fieldnames}')
        for row in reader:
            seq = int(row['sequence'])
            joint = row['joint']
            value = float(row['value'])
            source, apply, age = (int(row[key]) for key in FIELDS[3:])
            if (not 0 <= seq < cycles * len(JOINTS) or seq in samples or
                    joint != JOINTS[seq % len(JOINTS)] or not math.isfinite(value) or
                    source < 0 or apply < last_apply or age != apply - source or
                    age < delay_ns[joint]):
                raise ValueError(f'Invalid command record: {row}')
            last_apply = apply
            samples[seq] = source
            points[joint].append((apply, age))
    if len(samples) != cycles * len(JOINTS):
        raise ValueError(f'Expected {cycles * len(JOINTS)} records, got {len(samples)}')
    first_source = samples[0]
    for offset in range(0, len(samples), len(JOINTS)):
        if (offset and samples[offset] <= samples[offset - len(JOINTS)]) or any(
            samples[offset + index] != samples[offset] for index in range(len(JOINTS))
        ):
            raise ValueError(f'Inconsistent source timestamp at sequence {offset}')
    return {
        joint: [((apply - first_source) / 1e9, age / 1e6) for apply, age in values]
        for joint, values in points.items()
    }


def write_svg(path: Path, points, label: str) -> None:
    left, top, width, height = 74, 62, 862, 290
    span_s = max(1.0, max(elapsed for values in points.values() for elapsed, _ in values))
    max_ms = max(1, math.ceil(max(age for values in points.values() for _, age in values)))
    parts = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="1000" height="490" viewBox="0 0 1000 490">',
        '<rect width="100%" height="100%" fill="#fff"/>',
        '<g font-family="sans-serif" fill="#232a30">',
        f'<text x="74" y="33" font-size="21">Command age | {escape(label)}</text>',
        '<text x="505" y="408" text-anchor="middle">Elapsed since first HAL sample (s)</text>',
        '<text x="21" y="206" transform="rotate(-90 21 206)" text-anchor="middle">Age (ms)</text>',
    ]
    for tick in range(6):
        x = left + width * tick / 5
        y = top + height * (1 - tick / 5)
        parts.extend((
            f'<path d="M{x} {top}v{height} M{left} {y}h{width}" stroke="#dce2e8"/>',
            f'<text x="{x}" y="376" text-anchor="middle">{span_s * tick / 5:.2f}</text>',
            f'<text x="65" y="{y + 5}" text-anchor="end">{max_ms * tick / 5:g}</text>',
        ))
    for index, (joint, values) in enumerate(points.items()):
        color = COLORS[index]
        xy = ' '.join(
            f'{left + elapsed / span_s * width:.2f},{top + (1 - age / max_ms) * height:.2f}'
            for elapsed, age in values
        )
        x, y = left + index % 3 * 290, 439 + index // 3 * 27
        parts.extend((
            f'<polyline points="{xy}" fill="none" stroke="{color}" stroke-opacity="0.7"/>',
            f'<path d="M{x} {y - 5}h25" stroke="{color}" stroke-width="3"/>',
            f'<text x="{x + 33}" y="{y}">{escape(joint)}</text>',
        ))
    path.write_text('\n'.join([*parts, '</g></svg>']) + '\n', encoding='utf-8')


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv_path', type=Path)
    parser.add_argument('svg_path', type=Path)
    parser.add_argument('--cycles', type=int, default=3330)
    parser.add_argument('--schedule', type=Path, required=True)
    parser.add_argument('--wait', type=float, default=0)
    args = parser.parse_args()

    from decimal import Decimal, ROUND_HALF_UP
    import yaml

    schedule = yaml.safe_load(args.schedule.read_text(encoding='utf-8'))['delay_ms']
    delay_ns = {
        joint: int((Decimal(str(schedule[joint])) * 1_000_000).to_integral_value(ROUND_HALF_UP))
        for joint in JOINTS
    }
    deadline = time.monotonic() + args.wait
    while not args.csv_path.is_file() and time.monotonic() < deadline:
        time.sleep(0.1)
    points = validate(args.csv_path, args.cycles, delay_ns)
    write_svg(args.svg_path, points, 'Jazzy / MuJoCo HAL')
    print(f'Validated {args.cycles * len(JOINTS)} HAL records: {args.svg_path}')


if __name__ == '__main__':
    main()
