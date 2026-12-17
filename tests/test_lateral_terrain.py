"""Measured side geometry, coordinate mapping and source-action invariants."""
import copy
from dataclasses import asdict
import unittest
import numpy as np
import visual_control as native
from visual_runtime.terrain_geometry import DepthEdge
from visual_runtime.lateral_terrain import extract_lateral_edges,observe_lateral_section
from visual_runtime.original_case_controller import OriginalCaseVisionController
from visual_runtime.wbc_source_reference import ROOT
import test_landing_position_calibration as landing_tests
import test_future_visual_position_refinement as future_tests


def sides(centre=.03,timestamp=1.,height=.3):
    return tuple(DepthEdge(timestamp,(.7,y,height),(1.2,y,height),0.,.006,70,1) for y in [centre-.9,centre+.9])


class LateralTerrainTests(unittest.TestCase):
    def test_paired_measured_sides_define_reference_without_extrapolating_lines(self):
        angle=.43;frame=np.array([[np.cos(angle),-np.sin(angle),0.],[np.sin(angle),np.cos(angle),0.],[0.,0.,1.]])
        origin=np.array([2.,-1.,.22]);edges=[]
        for e in sides():
            a=frame@e.endpoint_a_m+origin;b=frame@e.endpoint_b_m+origin
            edges.append(DepthEdge(1.,tuple(a),tuple(b),.22,.006,70,1))
        section=observe_lateral_section(edges,frame,origin,2.,1.1,.085)
        self.assertAlmostEqual(section.centre_case_y_m,.03)
        self.assertAlmostEqual(section.width_m,1.8)
        self.assertAlmostEqual(section.reference_case_x_m,1.2)
        self.assertAlmostEqual(section.uncertainty_m,.003)

    def test_unknown_stale_mismatched_or_unconnected_sides_are_rejected(self):
        a,b=sides()
        for edges in [(),(a,),sides(timestamp=0.),
            (a,DepthEdge(**{**asdict(b),'camera_id':0})),
            (a,DepthEdge(**{**asdict(b),'timestamp_s':1.01})),
            (a,DepthEdge(1.,(1.3,.93,.3),(1.6,.93,.3),0.,.006,70,1)),
            (a,DepthEdge(1.,(.7,.93,.45),(1.2,.93,.45),0.,.006,70,1))]:
            self.assertIsNone(observe_lateral_section(edges,np.eye(3),np.zeros(3),.9,1.1,.085))

    def test_conflicting_midlines_remain_unknown(self):
        edges=sides()+sides(centre=.15)
        self.assertIsNone(observe_lateral_section(edges,np.eye(3),np.zeros(3),.9,1.1,.085))

    def test_real_column_silhouettes_preserve_cropped_unknown_pixels(self):
        w,h=320,240;pitch=1.
        R=np.array([[0.,-np.sin(pitch),np.cos(pitch)],[-1.,0.,0.],[0.,-np.cos(pitch),-np.sin(pitch)]])
        u,v=np.meshgrid(np.arange(w),np.arange(h));rays=np.stack([(u-159.5)/200.,(v-119.5)/200.,np.ones_like(u)],axis=-1)@R.T
        eye=np.array([.3,0.,1.7]);distance=np.full(u.shape,np.inf)
        for z in [0.,.3]:
            t=(z-eye[2])/rays[:,:,2];ys=eye[1]+t*rays[:,:,1]
            allowed=(t>0)&((abs(ys-.027)<.9) if z else np.ones_like(t,dtype=bool))
            distance=np.minimum(distance,np.where(allowed,t,np.inf))
        points=np.ascontiguousarray((eye+distance[:,:,None]*rays).reshape(-1,3),np.float32)
        T=np.eye(4);T[:3,:3]=R;T[:3,3]=eye
        edges=extract_lateral_edges(points,w,h,T,1.,1)
        section=observe_lateral_section(edges,np.eye(3),np.zeros(3),1.5,1.1,.085)
        self.assertIsNotNone(section);self.assertAlmostEqual(section.centre_case_y_m,.027,delta=.003)
        cropped=points.copy();cropped[cropped[:,1]<0]=np.nan
        edges=extract_lateral_edges(cropped,w,h,T,1.,1)
        self.assertIsNone(observe_lateral_section(edges,np.eye(3),np.zeros(3),1.5,1.1,.085))

    def test_original_half_width_is_about_observed_midline_and_support_is_still_required(self):
        model,state,task,terrain=landing_tests.LandingPositionCalibrationTests().setup_geometry()
        task.lateral_terrain_alignment=True;task.lateral_depth_edges=sides()
        evidence={'source_descending_transition':True}
        left,ld=task._observed_goal(np.array([.85,.085,.3]),0,state,model,terrain,1.1,evidence)
        right,rd=task._observed_goal(np.array([.85,-.085,.3]),1,state,model,terrain,1.1,evidence)
        self.assertAlmostEqual(left[1],.115);self.assertAlmostEqual(right[1],-.055)
        self.assertAlmostEqual(left[1]-right[1],.17)
        self.assertAlmostEqual(ld['landing_position_compensation']['lateral_m'],.03)
        task.lateral_depth_edges=sides(centre=.6)
        self.assertIsNone(task._observed_goal(np.array([.85,.085,.3]),0,state,model,terrain,1.1,evidence))

    def test_numeric_y_reaches_original_event_and_base_y_without_changing_clock(self):
        task,model,state,terrain=future_tests.FutureVisualPositionTests().fixture()
        before=copy.deepcopy(task.gait.engine.events);epoch=task.gait.epoch
        goal=np.array([1.4,-.055,.296]);task._publish([(goal,{'accepted':True})],3.9,state)
        self.assertAlmostEqual(task.gait.engine.events[-1][3][1],-.055)
        self.assertAlmostEqual(task.gait.engine.base_goal_y[-1],-.055)
        self.assertEqual(task.gait.epoch,epoch)
        for old,new in zip(before,task.gait.engine.events):
            self.assertEqual(old[:3],new[:3]);np.testing.assert_array_equal(old[3],new[3])

    def test_receiving_side_edges_does_not_write_control_pose(self):
        model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'))
        c=OriginalCaseVisionController(model.names,np.max(abs(model.motor_limits()),axis=1),.005,lateral_terrain_alignment=True)
        before=c.estimator.state().position.copy()
        records=[asdict(e) for e in sides()]
        c.consume_vision({'timestamp':1.,'valid':True,'precise_terrain_edges':True,'terrain_depth_edges':[],
            'terrain_lateral_edges':records},1.1)
        records[0]['endpoint_a_m']=(99.,99.,99.)
        self.assertNotEqual(c.terrain_task.lateral_depth_edges[0].endpoint_a_m,(99.,99.,99.))
        np.testing.assert_array_equal(c.estimator.state().position,before)

    def test_next_lateral_refinement_updates_source_base_y_and_never_active_target(self):
        task,model,state,terrain=future_tests.FutureVisualPositionTests().fixture()
        task.lateral_terrain_alignment=True;task.lateral_depth_edges=sides(timestamp=3.89)
        task.gait.engine.events[1][3][2]=.296
        task.goals[1][2]=.296
        task.decisions[2]['observed_tread']['source_descending_transition']=True
        times=[e[:3] for e in task.gait.engine.events]
        self.assertTrue(task._refine_next_position(state,model,terrain,3.9))
        self.assertAlmostEqual(task.gait.engine.base_goal_y[2],.115)
        task.lateral_depth_edges=sides(centre=.04,timestamp=3.94)
        self.assertTrue(task._refine_next_position(state,model,terrain,3.95))
        self.assertAlmostEqual(task.gait.engine.base_goal_y[2],.125)
        task.gait.update(4.4,state,np.ones(2,np.int32),np.ones(2)*160.)
        self.assertAlmostEqual(task.gait.engine.events[2][3][1],.125)
        before=copy.deepcopy(task.gait.engine.events)
        self.assertFalse(task._refine_next_position(state,model,terrain,4.4))
        self.assertEqual([e[:3] for e in before],times)
        for old,new in zip(before,task.gait.engine.events):np.testing.assert_array_equal(old[3],new[3])


if __name__=='__main__':unittest.main()
