import unittest
from types import SimpleNamespace
import numpy as np
import visual_control as native
from visual_runtime.hiking_policy import HikingBaseline,HikingWbc,goal_speed_scale


class Surface:
    def __init__(self,missing_after=None,step=None):self.missing_after=missing_after;self.step=step
    def surface(self,x,y,now):
        valid=self.missing_after is None or x<self.missing_after
        height=0. if self.step is None else (self.step if x>.4 else 0.)
        return SimpleNamespace(valid=valid,height=height,roughness=0.)


class HikingSupportGuardTests(unittest.TestCase):
    def test_new_measured_support_does_not_inherit_previous_foot_ground(self):
        from visual_runtime.gait_timing import MeasuredGaitClock
        c=HikingWbc.__new__(HikingWbc);c.period=.55;c.command=0.;c.nominal_com_height=.7
        c.gait_clock=MeasuredGaitClock();c.last_ground_height=0.
        c.support_points_world=np.array([[0.,0.,.15],[.3,-.2,.25]])
        c.model=SimpleNamespace(torso=lambda:0,rotation=lambda _:np.eye(3),angular_momentum=lambda:np.zeros(3))
        c.centroidal=None;c.last_centroidal=-1.;c.centroidal_contact=np.zeros(2,np.int32);c.plan_trace=[]
        c.dynamic_mpc=native.CentroidalMpc(12,.06);c.navigation_map=None
        s=SimpleNamespace(feet=c.support_points_world+[.04,0.,.025],com=np.array([0.,0.,.82]),velocity=np.zeros(3),mass=33.341142)
        c.centroidal_reference(s,np.array([1,0],np.int32),.06)
        np.testing.assert_allclose(c.plan_trace[-1]['ground_height_plan'],.15)

    def test_airborne_foot_is_not_predicted_to_support_before_observed_landing(self):
        for command,observed,patch_height in [(.25,True,.15),(.25,False,.15),(0.,True,-.15),(0.,True,.15),(0.,False,-.15),(.25,True,-.3)]:
            c=HikingWbc.__new__(HikingWbc);c.period=.55;c.period_samples=[.55]
            c.touchdown_times=np.zeros(2);c.command=command;c.nominal_com_height=.7
            from visual_runtime.gait_timing import MeasuredGaitClock
            c.gait_clock=MeasuredGaitClock()
            c.last_ground_height=0.;c.support_points_world=np.array([[0.,0.,0.],[.3,-.2,.25]])
            c.model=SimpleNamespace(torso=lambda:0,rotation=lambda _:np.eye(3),angular_momentum=lambda:np.zeros(3))
            c.centroidal=None;c.last_centroidal=-1.;c.centroidal_contact=np.zeros(2,np.int32);c.plan_trace=[]
            c.dynamic_mpc=native.CentroidalMpc(12,.06)
            def patch(point,*args):return SimpleNamespace(valid=observed,position=np.r_[point[:2],patch_height])
            c.navigation_map=SimpleNamespace(foothold=patch)
            # Mid-foot kinematic references are not the measured CAD patch.
            state=SimpleNamespace(feet=c.support_points_world+[.04,0.,.025],com=np.array([0.,0.,.7]),velocity=np.array([.25 if command==0 else 0.,0.,0.]),mass=33.341142)
            c.centroidal_reference(state,np.array([1,0],np.int32),.06)
            plan=c.plan_trace[-1];schedule=np.array(plan['contact_plan']);ground=np.array(plan['ground_height_plan'])
            np.testing.assert_allclose(plan['foot_plan'][0],c.support_points_world.ravel())
            self.assertTrue(np.all(schedule[:,0]==1))
            self.assertTrue(np.all(schedule[:3,1]==0))
            np.testing.assert_allclose(ground[:3],0.)
            if observed and abs(patch_height)<=.18:
                self.assertTrue(np.all(schedule[3:,1]==1))
                if patch_height<0:
                    self.assertAlmostEqual(plan['observed_target_ground_m'],patch_height)
                    self.assertAlmostEqual(plan['target_com_height_m'],patch_height+.7)
                    self.assertLess(plan['target_velocity'][2],0.)
                else:self.assertLessEqual(plan['target_com_height_m'],.775)
                np.testing.assert_allclose(ground[3:,1 if patch_height>0 else 0],patch_height)
                if command==0:self.assertEqual(plan['landing_timing_estimates'][0]['landing_velocity_source'],'estimated_motion_while_braking')
                c.support_points_world[0,0]+=.02
                c.centroidal_reference(state,np.array([1,0],np.int32),.065)
                self.assertEqual(c.last_centroidal,.065)
                self.assertAlmostEqual(c.plan_trace[-1]['foot_plan'][0][0],.02)
            else:self.assertTrue(np.all(schedule[:,1]==0));np.testing.assert_allclose(ground,0.)

    def test_goal_approach_retains_walkable_command_until_stopping_region(self):
        self.assertGreaterEqual(.25*goal_speed_scale(.805,.25),.15)
        self.assertEqual(goal_speed_scale(.64,.25),0.)
        self.assertEqual(goal_speed_scale(.4,.25),0.)
        self.assertEqual(goal_speed_scale(2.,.25),1.)
        self.assertEqual(goal_speed_scale(None,.25),1.)
        self.assertEqual(goal_speed_scale(.8,0.),0.)
        # An upstream depth/corridor safety stop must remain zero.
        self.assertEqual(0.*goal_speed_scale(.805,.25),0.)

    def subject(self,terrain):
        c=HikingBaseline.__new__(HikingBaseline);c.navigation_map=terrain
        c.measured_support=np.ones(2,np.int32);c.support_points_world=np.zeros((2,3))
        c.goal_distance=None;c.last_ground_height=None;c.last_ground_time=-1.
        return c

    def test_unknown_is_rejected_inside_the_braking_and_step_horizon(self):
        c=self.subject(Surface(missing_after=.45));s=SimpleNamespace(com=np.zeros(3),velocity=np.zeros(3))
        self.assertFalse(c.support_corridor(s,1.,np.array([1.,0.])))
        c.navigation_map=Surface(missing_after=.8)
        self.assertTrue(c.support_corridor(s,1.,np.array([1.,0.])))
        s.velocity=np.array([.8,0.,0.])
        self.assertFalse(c.support_corridor(s,1.,np.array([1.,0.])))

    def test_observed_fifteen_cm_step_and_large_drop_are_distinguished(self):
        s=SimpleNamespace(com=np.zeros(3),velocity=np.zeros(3))
        for rise in [.15,-.15]:self.assertTrue(self.subject(Surface(step=rise)).support_corridor(s,1.,np.array([1.,0.])))
        for rise in [.3,-.3]:self.assertFalse(self.subject(Surface(step=rise)).support_corridor(s,1.,np.array([1.,0.])))


if __name__=='__main__':unittest.main()
