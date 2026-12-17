"""A sideways limit may reduce speed, but must not turn a clear route into a wall."""
import unittest
import numpy as np
from visual_runtime.g1_run_navigation import body_velocity


class NavigationVelocityTests(unittest.TestCase):
    def test_saturated_lateral_commands_preserve_the_planned_direction(self):
        for angle in np.deg2rad([-80.,-51.,-25.,0.,25.,51.,80.]):
            reference=np.array([np.cos(angle),np.sin(angle)])
            command=body_velocity(.7,angle)
            self.assertLessEqual(abs(command[1]),.15+1e-12)
            self.assertLessEqual(np.linalg.norm(command),.7+1e-12)
            self.assertAlmostEqual(command[0]*reference[1]-command[1]*reference[0],0.,places=12)
            self.assertGreater(command@reference,0.)


if __name__=='__main__':unittest.main()
