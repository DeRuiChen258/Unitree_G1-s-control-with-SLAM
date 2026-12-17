import unittest
import numpy as np
import visual_navigation as nav
import visual_control as native
from visual_runtime.original_case_controller import OriginalCaseVisionController
from visual_runtime.wbc_source_reference import ROOT


class TerrainSnapshotTests(unittest.TestCase):
    def test_received_edges_are_immutable_geometry_and_do_not_write_control_pose(self):
        from visual_runtime.terrain_geometry import DepthEdge
        model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'))
        controller=OriginalCaseVisionController(model.names,np.max(abs(model.motor_limits()),axis=1),.005)
        before=controller.estimator.state().position.copy()
        edge={'timestamp_s':1.,'endpoint_a_m':[1.,-.3,.3],'endpoint_b_m':[1.,.3,.3],
            'lower_height_m':.15,'position_bracket_m':.003,'support_pixels':80,'camera_id':1}
        controller.consume_vision({'timestamp':1.,'valid':True,'terrain_depth_edges':[edge],
            'precise_terrain_edges':True},1.)
        self.assertTrue(controller.terrain_task.require_depth_edges)
        measured=controller.terrain_task.depth_edges[0]
        self.assertIsInstance(measured,DepthEdge)
        edge['endpoint_a_m'][0]=99.
        self.assertEqual(measured.endpoint_a_m[0],1.)
        np.testing.assert_array_equal(controller.estimator.state().position,before)

    def geometry(self,height=.15):
        terrain=nav.NavigationMap(-1.,-1.,.02,100,100)
        x,y=np.meshgrid(np.arange(0.,.8,.003),np.arange(-.3,.3,.003))
        points=np.ascontiguousarray(np.column_stack([x.ravel(),y.ravel(),np.full(x.size,height)]),np.float32)
        terrain.update(points,1.)
        return terrain,points

    def test_native_snapshot_owns_cells_and_timestamps(self):
        writer,points=self.geometry();snapshot=writer.snapshot()
        points[:,2]=.3;writer.update(points,1.08)
        self.assertAlmostEqual(snapshot.surface(.4,.085,1.1).height,.15,places=6)
        self.assertAlmostEqual(writer.surface(.4,.085,1.1).height,.3,places=6)
        self.assertAlmostEqual(snapshot.surface(.4,.085,1.1).age,.1,places=8)

    def test_source_uses_completed_frame_snapshot_until_next_observation(self):
        writer,points=self.geometry();snapshot,_=self.geometry()
        model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'))
        controller=OriginalCaseVisionController(model.names,np.max(abs(model.motor_limits()),axis=1),.005)
        controller.navigation_map=writer;before=controller.estimator.state().position.copy()
        controller.consume_vision({'timestamp':1.,'valid':True,'terrain_map_snapshot':snapshot},1.)
        points[:,2]=.3;writer.update(points,1.08)
        self.assertAlmostEqual(controller.navigation_map.surface(.4,.085,1.1).height,.15,places=6)
        np.testing.assert_array_equal(controller.estimator.state().position,before)
