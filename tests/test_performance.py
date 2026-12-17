import tempfile
from pathlib import Path
import unittest
from visual_runtime.performance import PerformanceRecorder


class PerformanceTests(unittest.TestCase):
    def test_work_intervals_deadline_misses_and_virtual_frequency_are_distinct(self):
        with tempfile.TemporaryDirectory() as d:
            p = PerformanceRecorder(Path(d)/"performance.json", 3, .0025, .005)
            for i, seconds in enumerate([.001, .003, .007]):
                p.control_started(100.+i*.010)
                p.record("control_work", seconds, .005);p.finish_step((i+1)*.0025)
            report = p.close(stopped=p.started+.1)
            self.assertAlmostEqual(report["real_time_factor"], .075)
            self.assertEqual(report["configured_control_hz"], 200.)
            self.assertEqual(report["stages"]["control_work"]["deadline_exceedances"], 1)
            self.assertEqual(report["stages"]["control_start_interval"]["deadline_exceedances"], 2)
            self.assertEqual(report["stages"]["control_work"]["p50_ms"], 3.)

    def test_capacity_exhaustion_cannot_drop_measurements(self):
        with tempfile.TemporaryDirectory() as d:
            p = PerformanceRecorder(Path(d)/"performance.json", 1, .005, .005)
            p.record("work", .001);p.finish_step(.005)
            with self.assertRaises(RuntimeError): p.record("work", .001)
            p.close()
