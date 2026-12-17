"""The actual official Warp kernel must skip a near mesh and still see far geometry."""
import unittest
import numpy as np
import warp as wp
from simulation.hiking_official_depth import official_kernel,box_mesh


class OfficialRayKernelTests(unittest.TestCase):
    def test_near_self_mesh_does_not_mask_a_far_real_surface(self):
        wp.init();device='cpu';meshes=[]
        for x in [.012,1.]:
            points=np.array([[x,-2,-2],[x,2,-2],[x,2,2],[x,-2,2]],np.float32)
            meshes.append(wp.Mesh(points=wp.array(points,dtype=wp.vec3,device=device),
                indices=wp.array([0,1,2,0,2,3],dtype=wp.int32,device=device)))
        ids=wp.array([m.id for m in meshes],dtype=wp.uint64,device=device)
        transforms=wp.array([[0,0,0,0,0,0,1]]*2,dtype=wp.transform,device=device)
        distance=wp.full(1,float('inf'),dtype=wp.float32,device=device)
        kernel=official_kernel()
        wp.launch(kernel,1,[ids,transforms,transforms,wp.zeros(1,dtype=wp.int32,device=device),
            wp.array([0,1],dtype=wp.int32,device=device),wp.array([0,2],dtype=wp.int32,device=device),
            wp.zeros(1,dtype=wp.vec3,device=device),wp.array([[1,0,0]],dtype=wp.vec3,device=device),
            wp.empty(1,dtype=wp.vec3,device=device),distance,wp.empty(1,dtype=wp.vec3,device=device),
            wp.empty(1,dtype=wp.int32,device=device),wp.empty(1,dtype=wp.int16,device=device),2e6,.1,1,0,0,0],device=device)
        self.assertAlmostEqual(float(distance.numpy()[0]),1.,places=6)


if __name__=='__main__':unittest.main()
