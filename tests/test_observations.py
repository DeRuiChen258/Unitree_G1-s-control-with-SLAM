import unittest
import numpy as np
from visual_runtime.observations import Observation, ObservationClock


def packet():
    return dict(timestamp=1., sequence=1, rgb=np.zeros((12, 16, 3), np.uint8),
                depth_m=np.ones((12, 16), np.float32), imu_acc_b=np.zeros(3, np.float32),
                imu_gyro_b=np.zeros(3, np.float32), joint_pos=np.zeros(29, np.float32),
                joint_vel=np.zeros(29, np.float32), foot_contact=np.zeros(2, bool))


class BoundaryTests(unittest.TestCase):
    def test_privileged_fields_rejected(self):
        for name in ["root_pos_w", "object_pose", "scene_graph", "seed", "reward", "critic", "height_scanner"]:
            with self.assertRaises(ValueError):
                Observation.from_packet(packet() | {name: 0})

    def test_snapshot_ownership_and_dtype(self):
        p = packet();obs = Observation.from_packet(p)
        p["joint_pos"][0] = 1
        self.assertEqual(obs.joint_pos[0], 0)
        with self.assertRaises(ValueError):
            obs.joint_pos[0] = 1
        with self.assertRaises(ValueError):
            Observation.from_packet(packet() | {"depth_m": np.zeros((12, 16), np.float64)})
        with self.assertRaises(ValueError):
            Observation(**(packet() | {"depth_m": np.zeros((12, 16), np.float64)}))

    def test_future_stale_replay_and_nonfinite(self):
        obs = Observation.from_packet(packet())
        clock = ObservationClock(.1)
        clock.accept(obs, 1.05)
        with self.assertRaises(ValueError):
            clock.accept(obs, 1.05)
        for now in [.9, 1.2, np.nan]:
            with self.assertRaises(ValueError):
                ObservationClock(.1).accept(obs, now)


if __name__ == "__main__":
    unittest.main(verbosity=2)
