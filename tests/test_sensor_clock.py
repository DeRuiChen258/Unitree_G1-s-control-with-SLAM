import unittest
import numpy as np
from visual_runtime.sensor_clock import SensorClock


class SensorClockTests(unittest.TestCase):
    def test_long_simulation_rounding_is_not_future_data(self):
        clock=SensorClock(.005);raw=np.float32(0.)
        for step in range(80000):
            if step%16==0:self.assertEqual(clock.observe(float(raw),step*.005),step*.005)
            raw=np.float32(raw+np.float32(.005));clock.advance()
        self.assertGreater(abs(float(raw)-400.),.01)
        with self.assertRaises(ValueError):clock.observe(float(raw)+.1,400.)
        with self.assertRaises(ValueError):clock.observe(float(raw),399.99)


if __name__=="__main__":unittest.main()
