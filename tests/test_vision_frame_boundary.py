"""Unit boundary fixture: a SLAM measurement may differ from the fused snapshot.

SLAM is mocked only for this regression; this is not real tracking acceptance.
The actual native CUDA projection and observed NavigationMap are exercised.
"""
import queue
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
import numpy as np
import visual_native as geometry
import visual_navigation as navigation
from visual_runtime.vision import VisionWorker


class FrameBoundaryTests(unittest.TestCase):
    @unittest.skipUnless(geometry.cuda_compiled,"Real CUDA projection required")
    def test_unfused_slam_measurement_does_not_shift_local_geometry(self):
        self.check_frame(False)

    @unittest.skipUnless(geometry.cuda_compiled,"Real CUDA projection required")
    def test_precise_edges_and_map_publish_the_same_completed_frame(self):
        self.check_frame(True)

    def check_frame(self,snapshot):
        with tempfile.TemporaryDirectory() as directory:
            worker=VisionWorker.__new__(VisionWorker);worker.output=Path(directory)
            worker.intrinsic=np.array([[100.,0,15.5],[0,100,11.5],[0,0,1.]])
            worker.camera=geometry.Camera(100.,100.,15.5,11.5,.08,15.,False)
            worker.gpu=geometry.GpuPipeline(32,24,geometry.Grid(-1000,-1000,1,1,1))
            worker.map=navigation.NavigationMap(-1,-1,.04,50,50)
            worker.free_space=navigation.DepthFreeSpace();worker.zero_miss=False;worker.depth_contract="generic_planar_v1"
            worker.snapshot_geometry=snapshot
            worker.stair_pitch_correction=snapshot
            worker.lateral_terrain_alignment=snapshot
            worker.jobs=queue.Queue(maxsize=1);worker.results=queue.Queue(maxsize=1);worker.stop_event=threading.Event();worker.stop_event.set()
            worker.trace=[];worker.failure=None;worker.dropped=0;worker.alignment=np.eye(4);worker.map_id=0;worker.big_change=0
            measurement=np.eye(4);measurement[2,3]=.05
            worker.slam=SimpleNamespace(track=lambda *args:{"valid":True,"T_map_camera":measurement,"map_id":0,"big_change_index":0,
                "tracking_state":2,"features":100,"tracked_map_points":80},close=lambda:None)
            worker.submit({"timestamp":1.,"sequence":1,"rgb":np.zeros((24,32,3),np.uint8),"depth":np.ones((24,32),np.float32),
                "T_odom_camera":np.eye(4),"T_odom_base":np.eye(4),"T_base_camera":np.eye(4),"self_geometry_boxes":np.empty((0,15))})
            worker.run();self.assertIsNone(worker.failure)
            surface=worker.map.surface(0.,0.,1.);self.assertTrue(surface.valid);self.assertAlmostEqual(surface.height,1.,places=5)
            output=worker.latest();self.assertAlmostEqual(output["T_odom_base_vision"][2,3],.05)
            if snapshot:
                self.assertTrue(output['precise_terrain_edges'])
                self.assertEqual(output['terrain_depth_edges'],[])
                self.assertEqual(output['terrain_lateral_edges'],[])
                self.assertEqual(output['terrain_snapshot_sequence'],output['sequence'])
                self.assertIsInstance(output['terrain_map_snapshot'],navigation.NavigationMap)
            self.assertEqual(output["T_odom_camera"][2,3],0.)
            view=output["depth_free_space_views"][0]
            self.assertEqual(view["T_odom_optical"][2][3],0.)
            self.assertEqual(view["zero_miss_ray_range_m"],0.)
            self.assertTrue(worker.free_space.box(np.array([-.02,-.02,.5]),np.array([.02,.02,.8]),1.).free)


if __name__=="__main__":unittest.main()
