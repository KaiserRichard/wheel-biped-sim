import csv
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from wbr_hal.delay_layer import DelayLayer
from wbr_hal.demo_sim import run
from wbr_hal.plot_command_ages import FIELDS, JOINTS, validate


class TimingTest(unittest.TestCase):
    def test_exact_age_and_cutoff_with_large_timestamp(self):
        layer = DelayLayer({'hip': 1_000_000})
        source = 1_800_000_000_000_000_000
        layer.submit('hip', 2.5, source)
        self.assertEqual(layer.apply(source + 999_999), [])
        record, = layer.apply(source + 1_000_007)
        self.assertEqual(record.source_time_ns, source)
        self.assertEqual(record.apply_time_ns, source + 1_000_007)
        self.assertEqual(record.age_ns, 1_000_007)

    def test_ready_command_can_pass_delayed_command(self):
        layer = DelayLayer({'slow': 2_000_000, 'fast': 0})
        layer.submit('slow', 1, 0)
        layer.submit('fast', 2, 0)
        self.assertEqual([record.sequence for record in layer.apply(0)], [1])
        self.assertEqual([record.sequence for record in layer.apply(2_000_000)], [0])

    def test_replay_drains_all_commands_and_plots(self):
        with TemporaryDirectory(dir=Path.cwd()) as work:
            output = Path(work)
            self.assertEqual(run(output, cycles=4), 24)
            self.assertTrue((output / 'command_ages.svg').is_file())

    def test_validator_rejects_inexact_age_and_truncated_csv(self):
        with TemporaryDirectory(dir=Path.cwd()) as work:
            path = Path(work) / 'bad.csv'
            schedule = dict.fromkeys(JOINTS, 0)
            with path.open('w', newline='', encoding='utf-8') as stream:
                writer = csv.writer(stream)
                writer.writerow(FIELDS)
                writer.writerow((0, JOINTS[0], 0, 0, 0, 1))
            with self.assertRaisesRegex(ValueError, 'Invalid command record'):
                validate(path, 1, schedule)
            with path.open('w', newline='', encoding='utf-8') as stream:
                csv.writer(stream).writerow(FIELDS)
            with self.assertRaisesRegex(ValueError, 'Expected 6 records, got 0'):
                validate(path, 1, schedule)
