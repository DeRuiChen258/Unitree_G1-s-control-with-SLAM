"""Analytic ray/plane geometry only; this fixture is not motion evidence."""
from dataclasses import asdict
import unittest
import numpy as np
import visual_navigation as nav
from visual_runtime.terrain_geometry import DepthEdge,extract_depth_edges,observe_terrain_bands


def ray_planes(yaw=0.,translation=None):
    width,height=320,240;pitch=1.0
    rotation=np.array([[0.,-np.sin(pitch),np.cos(pitch)],[-1.,0.,0.],[0.,-np.cos(pitch),-np.sin(pitch)]])
    u,v=np.meshgrid(np.arange(width),np.arange(height))
    rays=np.stack([(u-159.5)/200.,(v-119.5)/200.,np.ones_like(u)],axis=-1)@rotation.T
    eye=np.array([.3,0.,1.7]);distance=np.full(u.shape,np.inf)
    for lo,hi,z in [(-10.,.72,.45),(.72,1.04,.3),(1.04,1.36,.15),(1.36,10.,0.)]:
        t=(z-eye[2])/rays[:,:,2];x=eye[0]+t*rays[:,:,0]
        distance=np.minimum(distance,np.where((t>0)&(x>=lo)&(x<hi),t,np.inf))
    points=eye+distance[:,:,None]*rays
    frame=np.array([[np.cos(yaw),-np.sin(yaw),0.],[np.sin(yaw),np.cos(yaw),0.],[0.,0.,1.]])
    origin=np.zeros(3) if translation is None else np.asarray(translation)
    points=np.ascontiguousarray((points@frame.T+origin).reshape(-1,3),np.float32)
    transform=np.eye(4);transform[:3,:3]=frame@rotation;transform[:3,3]=frame@eye+origin
    return points,width,height,transform,frame,origin


class PixelTerrainEdgesTests(unittest.TestCase):
    def test_occluded_edges_and_centres_use_image_rays_in_translated_rotated_frame(self):
        for yaw,translation in [(0.,None),(.43,[2.,-1.,.22])]:
            points,w,h,T,frame,origin=ray_planes(yaw,translation)
            edges=extract_depth_edges(points,w,h,T,1.,1)
            self.assertGreaterEqual(len(edges),3)
            for z,x in [(.45,.72),(.3,1.04),(.15,1.36)]:
                edge=min(edges,key=lambda e:abs(e.endpoint_a_m[2]-origin[2]-z))
                local=(np.asarray([edge.endpoint_a_m,edge.endpoint_b_m])-origin)@frame
                np.testing.assert_allclose(local[:,0],x,atol=.005)
            terrain=nav.NavigationMap(-2.,-3.,.02,400,300);terrain.update(points,1.)
            bands=observe_terrain_bands(terrain,frame,origin,.085,1.1,edges,True)
            for z,centre in [(.3,.88),(.15,1.20)]:
                band=next(b for b in bands if abs(b.height_m-z)<.003)
                self.assertAlmostEqual((band.front_x_m+band.back_x_m)/2,centre,delta=.005)

    def test_missing_stale_and_laterally_unobserved_edges_cannot_close_a_tread(self):
        points,w,h,T,frame,origin=ray_planes();edges=extract_depth_edges(points,w,h,T,1.,1)
        terrain=nav.NavigationMap(-1.,-1.,.02,200,100);terrain.update(points,1.)
        for observed in [(),tuple(DepthEdge.from_record({**asdict(e),'timestamp_s':0.}) for e in edges),
                tuple(DepthEdge.from_record({**asdict(e),'endpoint_a_m':(e.endpoint_a_m[0],.3,e.endpoint_a_m[2]),
                    'endpoint_b_m':(e.endpoint_b_m[0],.5,e.endpoint_b_m[2])}) for e in edges)]:
            bands=observe_terrain_bands(terrain,frame,origin,.085,1.1,observed,True)
            self.assertFalse(any(b.back_is_boundary and abs(b.height_m-.3)<.003 for b in bands))

    def test_invalid_organized_cloud_and_flat_plane(self):
        points,w,h,T,_,_=ray_planes()
        flat=points.copy();flat[:,2]=.3
        self.assertEqual(nav.depth_edges(flat,w,h,T[:2,2]).shape,(0,9))
        empty=np.full_like(points,np.nan)
        self.assertEqual(nav.depth_edges(empty,w,h,T[:2,2]).shape,(0,9))
        for cloud,width,height,direction in [(points[:-1],w,h,T[:2,2]),(points,w,0,T[:2,2]),(points,w,h,np.zeros(2))]:
            with self.assertRaises(ValueError):nav.depth_edges(cloud,width,height,direction)
        with self.assertRaises(TypeError):nav.depth_edges(points.astype(np.float64),w,h,T[:2,2])

    def test_self_filter_holes_preserve_measured_line_without_filling_pixels(self):
        points,w,h,T,frame,origin=ray_planes()
        holes=points.reshape(h,w,3).copy();holes[:,140:180]=np.nan
        edges=extract_depth_edges(holes.reshape(-1,3),w,h,T,1.,0)
        self.assertTrue(edges)
        for e in edges:
            self.assertGreaterEqual(e.support_pixels,8)
            self.assertIsInstance(e.endpoint_a_m,tuple)
        with self.assertRaises(ValueError):DepthEdge.from_record({**asdict(edges[0]),'position_bracket_m':float('nan')})


if __name__=='__main__':unittest.main()
