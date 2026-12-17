import tempfile
import unittest
from pathlib import Path
import numpy as np
import visual_navigation as nav
import visual_control as native
from scripts.run_original_case_visual import make_world,original_scene_options
import mujoco as mj
from visual_runtime.original_case_sequence import OriginalCaseStairSequence
from visual_runtime.wbc_source_reference import ROOT,source_posture


class SourceCourseTerrainTests(unittest.TestCase):
    def test_original_terrain_groups_are_visible_to_the_actual_camera_scene(self):
        with tempfile.TemporaryDirectory() as directory:
            _,model,data,_,_=make_world(Path(directory),702,True);mj.mj_forward(model,data)
            scene=mj.MjvScene(model,maxgeom=5000);camera=mj.MjvCamera()
            camera.type=mj.mjtCamera.mjCAMERA_FIXED;camera.fixedcamid=model.camera('visual_head').id
            mj.mjv_updateScene(model,data,original_scene_options(),None,camera,mj.mjtCatBit.mjCAT_ALL,scene)
            ids={int(scene.geoms[i].objid) for i in range(scene.ngeom) if scene.geoms[i].objtype==mj.mjtObj.mjOBJ_GEOM}
            self.assertIn(model.geom('stairs_0').id,ids);self.assertIn(model.geom('floor').id,ids)

    def test_original_world_builder_retains_ten_up_and_down_course_geometry(self):
        with tempfile.TemporaryDirectory() as directory:
            _,model,_,_,layout=make_world(Path(directory),702,True)
            self.assertTrue(layout['source_course']);self.assertEqual(len(layout['stairs']),20)
            self.assertAlmostEqual(layout['terrain_config']['stair_tread'],.3)
            self.assertAlmostEqual(max(x['top_m'] for x in layout['stairs']),1.5)
            self.assertAlmostEqual(float(model.body_mass.sum()),35.112142,places=5)
            self.assertAlmostEqual(model.opt.timestep,.005)

    def test_control_splits_flat_top_and_uses_original_collect_targets_on_observed_ground(self):
        terrain=nav.NavigationMap(-1.,-1.,.04,130,80)
        x,y=np.meshgrid(np.arange(0.,3.2,.005),np.arange(-.4,.4,.005))
        z=np.select([x<.7,x<1.,x<1.3,x<1.9,x<2.2,x<2.5],[0.,.15,.30,.45,.30,.15],0.)
        terrain.update(np.ascontiguousarray(np.column_stack([x.ravel(),y.ravel(),z.ravel()]),np.float32),1.)
        model=native.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'));q=source_posture(model.names)
        model.update(np.array([0.,0.,.77]),np.array([1.,0,0,0]),np.zeros(3),np.zeros(3),q,np.zeros(29));state=model.state()
        task=OriginalCaseStairSequence(.005,model.names,None)
        task.update(state,model,np.ones(2,np.int32),np.ones(2)*160.,terrain,1.1,True,np.array([1.,0.]),5.,state.feet)
        self.assertTrue(task.started);self.assertTrue(task.floor_tail_queued)
        self.assertEqual(len(task.goals),10)
        np.testing.assert_allclose([p[0] for p in task.goals],[.28,.5,.85,1.15,1.45,1.75,2.05,2.35,2.65,2.65],atol=.025)
        self.assertAlmostEqual(task.goals[-1][0],task.goals[-3][0]+.30)
        self.assertEqual(task.goals[-1][0],task.goals[-2][0])
        self.assertTrue(all(d['source_original_floor_collect'] for d in task.decisions[-2:]))
