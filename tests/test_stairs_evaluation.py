import unittest
from scripts.evaluate_stairs import floor_descent_supported


class StairEvaluationTests(unittest.TestCase):
    def sample(self,**kwargs):
        return dict(a='/World/VisualMission/Arena/Floor',
            b='/World/envs/env_0/Robot/left_ankle_roll_link/collisions/mesh_2/sphere',
            allowed=True,force_world_N=[0.,0.,100.],position_world=[2.9,0.,.001],**kwargs)

    def test_loaded_rolling_sole_is_support_without_a_midfoot_height_proxy(self):
        step=dict(x_interval=[2.7,3.1],top_m=.001)
        self.assertTrue(floor_descent_supported([self.sample()],step))
        # No body/virtual-foot pose enters this decision. A central point can
        # remain above 25mm while an actual heel or toe bears the robot.
        c=self.sample();c['a'],c['b']=c['b'],c['a']
        self.assertTrue(floor_descent_supported([c],step))

    def test_airborne_forbidden_and_out_of_interval_contacts_are_rejected(self):
        step=dict(x_interval=[2.7,3.1],top_m=.001)
        for field,value in [('allowed',False),('force_world_N',[0.,0.,0.]),
                            ('position_world',[3.2,0.,.001]),('position_world',[2.9,0.,.1]),
                            ('b','/World/envs/env_0/Robot/left_knee_link/collisions/mesh')]:
            c=self.sample();c[field]=value
            self.assertFalse(floor_descent_supported([c],step))


if __name__=='__main__':unittest.main()
