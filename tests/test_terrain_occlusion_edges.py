import unittest
import numpy as np
import visual_navigation as nav
import visual_control as native
from unittest.mock import patch
from visual_runtime.terrain_geometry import observe_terrain_bands
from visual_runtime.terrain_geometry import TerrainBand
from visual_runtime.original_case_sequence import OriginalCaseStairSequence
from visual_runtime.wbc_source_reference import SourceStairGait,source_posture,ROOT


class TerrainOcclusionEdgeTests(unittest.TestCase):
    def test_current_observed_prior_plane_can_reconcile_an_old_boundary_but_unknown_cannot(self):
        model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'))
        model.update(np.array([0.,0.,.77]),np.array([1.,0,0,0]),np.zeros(3),np.zeros(3),source_posture(model.names),np.zeros(29));state=model.state()
        for unknown in [False,True]:
            terrain=nav.NavigationMap(-1.,-1.,.02,330,100)
            x,y=np.meshgrid(np.arange(3.4,4.8,.003),np.arange(-.4,.4,.003))
            z=np.select([x<4.065,x<4.365],[1.5,1.35],1.2)
            visible=~((x>3.95)&(x<4.065)) if unknown else np.ones(x.shape,bool)
            terrain.update(np.ascontiguousarray(np.column_stack([x[visible],y[visible],z[visible]]),np.float32),1.)
            task=OriginalCaseStairSequence(.005,model.names,None);task.gait=SourceStairGait(state,0.,model.names)
            task.goals=[np.array([3.56,-.085,1.496]),np.array([3.8225,.085,1.496])]
            task.decisions=[{'observed_tread':{'front_case_x_m':3.69,'back_case_x_m':3.955,
                'observed_height_case_m':1.5,'edge_bracket_width_m':[.05,.05]}}]
            def geometry(*args):return (TerrainBand(1.,args[3],4.065,4.365,1.35,.05,.09),)
            with patch('visual_runtime.original_case_sequence.observe_terrain_bands',side_effect=geometry):
                new=task._new_treads(state,model,terrain,1.1,task.goals)
            self.assertEqual(bool(new),not unknown)
            if new:self.assertAlmostEqual(new[0][0][0],4.215,places=10)

    def test_descent_edges_do_not_move_into_occluded_lower_tread(self):
        terrain=nav.NavigationMap(-1.,-1.,.04,100,80)
        x,y=np.meshgrid(np.arange(0.,1.7,.002),np.arange(-.3,.3,.005))
        z=np.select([x<.72,x<1.04,x<1.36],[.45,.30,.15],0.)
        # A higher tread hides the near part of each lower plane in RGB-D.
        # Missing pixels are not a second observation of the boundary.
        visible=~(((x>=.72)&(x<.80))|((x>=1.04)&(x<1.12))|((x>=1.36)&(x<1.44)))
        terrain.update(np.ascontiguousarray(np.column_stack([x[visible],y[visible],z[visible]]),np.float32),1.)
        bands=observe_terrain_bands(terrain,np.eye(3),np.zeros(3),.085,1.1)
        first=next(b for b in bands if abs(b.height_m-.30)<.001)
        self.assertAlmostEqual(first.front_x_m,.72,delta=.02)
        self.assertAlmostEqual(first.back_x_m,1.04,delta=.02)
        self.assertAlmostEqual(.5*(first.front_x_m+first.back_x_m),.88,delta=.02)
        self.assertGreater(first.front_bracket_m,.06)

    def test_updated_flat_top_extent_keeps_previously_accepted_segment_boundary(self):
        terrain=nav.NavigationMap(-1.,-1.,.02,300,100)
        x,y=np.meshgrid(np.arange(3.25,4.1,.003),np.arange(-.4,.4,.003))
        terrain.update(np.ascontiguousarray(np.column_stack([x.ravel(),y.ravel(),np.full(x.size,1.5)]),np.float32),1.)
        model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'))
        model.update(np.array([0.,0.,.77]),np.array([1.,0,0,0]),np.zeros(3),np.zeros(3),source_posture(model.names),np.zeros(29))
        state=model.state();task=OriginalCaseStairSequence(.005,model.names,None)
        task.gait=SourceStairGait(state,0.,model.names)
        task.goals=[np.array([3.265,.085,1.346]),np.array([3.56,-.085,1.496])]
        task.decisions=[{'observed_tread':{'front_case_x_m':3.415,'back_case_x_m':3.705,
            'observed_height_case_m':1.5,'edge_bracket_width_m':[.05,.01]}}]
        def geometry(*args):return (TerrainBand(1.,args[3],3.275,3.995,1.5,.01,.01),)
        with patch('visual_runtime.original_case_sequence.observe_terrain_bands',side_effect=geometry):
            new=task._new_treads(state,model,terrain,1.1,task.goals)
        self.assertEqual(len(new),1)
        evidence=new[0][1]['observed_tread']
        self.assertAlmostEqual(evidence['front_case_x_m'],3.705,places=10)
        self.assertAlmostEqual(evidence['centre_case_x_m'],3.85,places=10)
