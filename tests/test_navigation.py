"""Observed geometry drives paths/footholds; unknown space and raw semantics are tested."""
import unittest
import numpy as np
import visual_navigation as nav


def plane(x0=-1,x1=3,y0=-1,y1=1,z=0,spacing=.018):
    x,y=np.meshgrid(np.arange(x0,x1,spacing),np.arange(y0,y1,spacing))
    return np.ascontiguousarray(np.column_stack((x.ravel(),y.ravel(),np.full(x.size,z))),dtype=np.float32)


class NavigationTests(unittest.TestCase):
    def test_zero_search_radius_preserves_exact_visual_position(self):
        terrain=nav.NavigationMap(-1.,-1.,.04,100,100)
        terrain.update(plane(-.4,1.2,-.6,.6,z=.15,spacing=.006),0.)
        desired=np.array([.28,.085,.15])
        exact=terrain.foothold(desired,0.,radius=0.,length=.23,width=.11,yaw=.21)
        self.assertTrue(exact.valid)
        np.testing.assert_allclose(exact.position,desired,atol=1e-8)
        edge=nav.NavigationMap(-1.,-1.,.04,100,100)
        edge.update(np.r_[plane(-.4,.72,-.6,.6,spacing=.006),plane(.72,1.2,-.6,.6,z=.15,spacing=.006)],0.)
        self.assertFalse(edge.foothold(np.array([.70,.085,0.]),0.,radius=0.,length=.23,width=.11,height_tolerance=.18).valid)

    def test_frontier_ignores_visible_disconnected_islands(self):
        m=nav.NavigationMap(-2,-2,.04,150,100)
        m.update(np.ascontiguousarray(np.vstack([plane(-1,.7,-1,1),plane(1.,2.,-1,1,.5)])),0.)
        start=np.zeros(3);goal=m.frontier(start,0.,np.array([1.,0,0]))
        self.assertLess(goal[0],.85);self.assertTrue(m.plan(start,goal,0.).valid)
    def test_observed_subgoal_when_frontier_is_beyond_local_horizon(self):
        m=nav.NavigationMap(-5,-5,.05,200,200);m.update(plane(-4,4,-4,4),0.)
        start=np.zeros(3);goal=m.frontier(start,0.,np.array([1.,0,0]))
        self.assertGreater(goal[0],1.)
        self.assertTrue(m.plan(start,goal,0.).valid)
        reverse=m.frontier(start,0.,np.array([-1.,0,0]));self.assertLess(reverse[0],-1.)

    def test_obb_filter_preserves_floor_and_owns_result(self):
        rotation=np.array([[0.,-1,0],[1,0,0],[0,0,1]])
        box=np.concatenate(([0.,0,.5],rotation.ravel(),[.05,.12,.2]))[None,:]
        points=np.array([[0,0,.5],[.1,0,.5],[.2,0,.5],[0,0,0]],np.float32)
        result=nav.filter_self(points,box)
        self.assertTrue(np.isnan(result[:2]).all())
        np.testing.assert_array_equal(result[2:],points[2:])
        self.assertTrue(np.isfinite(points).all())
        with self.assertRaises(ValueError):nav.filter_self(points,np.zeros((1,4)))

    def test_unknown_refused_and_real_surface_support(self):
        m=nav.NavigationMap(-2,-2,.05,120,80)
        self.assertFalse(m.plan(np.array([0.,0,0]),np.array([1.,0,0]),0).valid)
        m.update(plane(),0.)
        self.assertTrue(m.plan(np.array([0.,0,0]),np.array([1.,0,0]),0).valid)
        f=m.foothold(np.array([.3,.1,0]),0)
        self.assertTrue(f.valid);self.assertGreater(f.support_fraction,.88)
        self.assertAlmostEqual(f.position[2],0,places=5)
        self.assertFalse(m.foothold(np.array([.3,.1,0]),5).valid)

    def test_changed_obstacle_changes_path(self):
        m=nav.NavigationMap(-2,-2,.05,120,80);base=plane()
        wall=plane(.7,.9,-.5,.5,.8)
        m.update(np.ascontiguousarray(np.vstack((base,wall)),dtype=np.float32),0)
        p=m.plan(np.array([0.,0,0]),np.array([1.5,0,0]),0)
        self.assertTrue(p.valid);self.assertGreater(max(abs(x[1]) for x in p.points),.6)
        m.update(base,1.)
        q=m.plan(np.array([0.,0,0]),np.array([1.5,0,0]),1.)
        self.assertTrue(q.valid);self.assertLess(max(abs(x[1]) for x in q.points),.1)

    def test_contact_start_prior_preserves_visual_source_and_its_original_age(self):
        m=nav.NavigationMap(-1,-1,.025,100,100);feet=np.array([[0.,.1,0.],[0.,-.1,0.]])
        m.update(plane(-.5,.8,-.5,.5,spacing=.006),0.)
        m.contact_support(feet,np.ones(2,np.int32),3.)
        self.assertFalse(m.foothold(np.array([0.,.1,0.]),3.).valid)
        self.assertTrue(m.foothold(np.array([0.,.1,0.]),3.,maximum_age=8.).valid)
        self.assertFalse(m.foothold(np.array([0.,.1,0.]),9.,maximum_age=8.).valid)
        empty=nav.NavigationMap(-1,-1,.025,100,100)
        empty.contact_support(feet,np.ones(2,np.int32),3.)
        self.assertFalse(empty.foothold(np.array([0.,.1,0.]),3.,maximum_age=8.).valid)
        m.update(plane(-.5,.8,-.5,.5,z=.8,spacing=.006),3.1)
        self.assertFalse(m.foothold(np.array([0.,.1,0.]),3.1,maximum_age=8.,height_tolerance=.025).valid)

    def test_step_patch_not_hardcoded_height(self):
        for height in [.08,.15,.18]:
            m=nav.NavigationMap(-2,-2,.025,240,160)
            m.update(plane(x0=0,x1=.65,z=height,spacing=.006),0)
            f=m.foothold(np.array([.3,.1,0]),0)
            self.assertTrue(f.valid);self.assertAlmostEqual(f.position[2],height,places=5)
        m=nav.NavigationMap(-2,-2,.025,240,160)
        m.update(plane(x0=0,x1=.65,z=.15,spacing=.06),0)
        self.assertFalse(m.foothold(np.array([.3,.1,0]),0).valid)

    def test_requested_support_height_does_not_select_a_nearer_wrong_level(self):
        m=nav.NavigationMap(-2,-2,.025,240,160)
        low=plane(x0=-.3,x1=.25,y0=-.3,y1=.3,z=0.,spacing=.006)
        high=plane(x0=.45,x1=.95,y0=-.3,y1=.3,z=.15,spacing=.006)
        m.update(np.ascontiguousarray(np.vstack([low,high]),dtype=np.float32),0.)
        desired=np.array([.3,0.,.15])
        near=m.foothold(desired,0.,radius=.4);self.assertTrue(near.valid);self.assertAlmostEqual(near.position[2],0.,places=5)
        raised=m.foothold(desired,0.,radius=.4,height_tolerance=.025)
        self.assertTrue(raised.valid);self.assertAlmostEqual(raised.position[2],.15,places=5)
        self.assertFalse(m.foothold(np.array([.3,0.,.35]),0.,radius=.4,height_tolerance=.025).valid)

    def test_semantic_position_is_from_rgbd(self):
        rgb=np.zeros((80,100,3),np.uint8);depth=np.zeros((80,100),np.float32)
        rgb[25:45,40:60,0]=220;depth[25:45,40:60]=1.
        k=np.array([[100.,0,50],[0,100,40],[0,0,1.]])
        a=nav.detect_red_object(rgb,depth,k,np.eye(4));self.assertTrue(a.valid)
        depth[25:45,40:60]=2.
        b=nav.detect_red_object(rgb,depth,k,np.eye(4));self.assertTrue(b.valid)
        self.assertAlmostEqual(b.position[2],2*a.position[2])
        self.assertFalse(nav.detect_red_object(np.zeros_like(rgb),depth,k,np.eye(4)).valid)

    def test_rgb_semantic_channels_are_distinct_and_validate_strides(self):
        k=np.array([[100.,0,50],[0,100,40],[0,0,1.]]);depth=np.ones((80,100),np.float32)
        for color in range(3):
            rgb=np.zeros((80,100,3),np.uint8);rgb[25:45,40:60,color]=220
            self.assertTrue(nav.detect_color_object(rgb,depth,k,np.eye(4),color).valid)
            self.assertFalse(nav.detect_color_object(rgb,depth,k,np.eye(4),(color+1)%3).valid)
            with self.assertRaises(ValueError):nav.detect_color_object(rgb[::-1],depth,k,np.eye(4),color)

    def test_rotated_sole_requires_observed_rotated_support(self):
        m=nav.NavigationMap(-1,-1,.01,200,200)
        m.update(plane(-.06,.06,-.2,.2,spacing=.004),0.)
        self.assertFalse(m.foothold(np.zeros(3),0.,.01,.19,.09,0.).valid)
        self.assertTrue(m.foothold(np.zeros(3),0.,.01,.19,.09,np.pi/2).valid)


if __name__=="__main__":unittest.main(verbosity=2)
