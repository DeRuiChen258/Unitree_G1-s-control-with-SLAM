import unittest
import numpy as np
import visual_navigation as nav
from scipy.spatial.transform import Rotation
from visual_runtime.observed_treads import next_tread_centre


def observed_course(yaw=0.,translation=(0.,0.,0.),descent=False,far_edge=True):
    frame=Rotation.from_euler('z',yaw).as_matrix();origin=np.array(translation,float)
    terrain=nav.NavigationMap(-2.,-2.,.04,160,160)
    x,y=np.meshgrid(np.arange(0.,1.8,.005),np.arange(-.45,.45,.005))
    z=np.where(x<.72,0.,np.where(x<1.16,.15,.30))
    if descent:z=.30-z
    points=np.column_stack((x.ravel(),y.ravel(),z.ravel()))
    if not far_edge:points=points[points[:,0]<1.08]
    terrain.update(np.ascontiguousarray(points@frame.T+origin,dtype=np.float32),1.)
    return terrain,frame,origin


class ObservedTreadTests(unittest.TestCase):
    def test_case_midpoint_for_ascent_descent_and_rotated_observation(self):
        for yaw,translation,descent in [(0.,(0,0,0),False),(.27,(.2,-.3,.07),False),(-.21,(-.1,.2,.3),True)]:
            terrain,frame,origin=observed_course(yaw,translation,descent)
            goal,evidence=next_tread_centre(terrain,frame,origin,.085,.50,1.1)
            self.assertIsNotNone(goal,evidence);local=(goal-origin)@frame
            self.assertAlmostEqual(local[0],.94,delta=.025)
            self.assertAlmostEqual(local[1],.085,places=12)
            self.assertAlmostEqual(local[2],.15,delta=.001)
            self.assertEqual(evidence['position_formula'],'(front + back) / 2')

    def test_unseen_far_edge_and_stale_map_do_not_create_a_tread(self):
        for far_edge,now in [(False,1.1),(True,1.6)]:
            terrain,frame,origin=observed_course(far_edge=far_edge)
            goal,evidence=next_tread_centre(terrain,frame,origin,.085,.50,now)
            self.assertIsNone(goal,evidence)

    def test_source_visual_adapter_uses_observed_middle_and_original_height_offset(self):
        from types import SimpleNamespace
        from test_wbc_source_reference import WbcSourceTests
        from visual_runtime.terrain_task import TerrainTaskReference
        from visual_runtime.wbc_source_reference import SourceStairGait
        model,_=WbcSourceTests().model(True);state=model.state()
        task=TerrainTaskReference(.005,True,model.names)
        task.gait=SourceStairGait(state,0.,model.names)
        task.gait.completed=2
        # This fixture advances only the planner's measured starting feet;
        # it is not a physical motion test or source-gait modification.
        measured=SimpleNamespace(feet=np.array([[.28,.085,0.],[.50,-.085,0.]]),
            foot_rotation=state.foot_rotation,velocity=np.zeros(3),mass=state.mass)
        observed_model=SimpleNamespace(sole_candidates=lambda side:
            model.sole_candidates(side)-state.feet[side]+measured.feet[side])
        captured={}
        task.gait.update=lambda *a:SimpleNamespace(phase='READY',completed_steps=2,ready=True,failed=False,contacts=np.ones(2,np.int32))
        def accept(side,target,rotation,now,state):captured['target']=target.copy();return True
        task.gait.begin_step=accept
        terrain,_,_=observed_course()
        task.update(measured,observed_model,np.ones(2,np.int32),np.ones(2)*160.,terrain,1.1,True,np.array([1.,0.]),2.,measured.feet)
        self.assertTrue(task.decisions[-1]['accepted']);goal=captured['target']
        self.assertAlmostEqual(goal[0],.94,delta=.025)
        self.assertAlmostEqual(goal[1],.085,places=12)
        self.assertAlmostEqual(goal[2],.146,delta=.001)
        self.assertEqual(task.decisions[-1]['observed_tread']['position_formula'],'(front + back) / 2')
