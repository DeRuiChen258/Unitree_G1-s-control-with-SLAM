"""Verify the map-path override against native geometry without a scripted detour."""
from types import SimpleNamespace
import unittest
import numpy as np
import visual_navigation as nav
from visual_runtime.hiking_policy import HikingBaseline


def route(side, enabled=True):
    terrain = nav.NavigationMap(-1,-2,.04,130,100)
    x,y = np.meshgrid(np.arange(-.7,3.5,.012), np.arange(-1.7,1.7,.012))
    z = np.where((x-1.3)**2+(y-side*.1)**2 < .21**2,1.3,0.)
    terrain.update(np.ascontiguousarray(np.c_[x.ravel(),y.ravel(),z.ravel()], np.float32),0.)
    com = np.array([0.,0.,.78])
    feet = np.array([[0.,.12,0.],[0.,-.12,0.]])
    state = SimpleNamespace(com=com, feet=feet, velocity=np.zeros(3))
    ctx = SimpleNamespace(model=SimpleNamespace(torso=lambda:1,rotation=lambda _:np.eye(3)),
                          vision={'goal_visible':True,'goal_position':[3.,0.,.8]},vision_timestamp=0.,
                          tracking_valid=True,navigation_map=terrain,measured_support=np.ones(2,np.int32),
                          last_navigation=-1.,navigation_radius=.4,prefer_map_route=enabled,
                          support_corridor=lambda *_:True,plan_trace=[])
    HikingBaseline.navigate(ctx,state,0.)
    return ctx


class RouteTests(unittest.TestCase):
    def test_observed_geometry_selects_opposite_detours(self):
        for side in (-1,1):
            ctx=route(side)
            plan=ctx.plan_trace[-1]
            self.assertTrue(ctx.navigation_valid)
            self.assertEqual(plan['kind'],'observed_goal_path')
            xy=np.asarray(plan['path'])[:,:2]
            self.assertGreater(np.linalg.norm(xy-[1.3,side*.1],axis=1).min(),.59)
            self.assertLess(side*xy[np.argmin(abs(xy[:,0]-1.3)),1],-.4)
            ctx.vision=None
            HikingBaseline.navigate(ctx,SimpleNamespace(com=np.zeros(3)),.4)
            self.assertFalse(ctx.navigation_valid)
            self.assertEqual(ctx.yaw_command,0.)

    def test_unmodified_short_range_profile(self):
        self.assertEqual(route(1,False).plan_trace[-1]['kind'],'observed_goal_corridor')


class ObservedTurnTests(unittest.TestCase):
    def test_fresh_full_width_required_for_adjacent_route(self):
        from visual_runtime.route_bearing import observed_turn
        terrain = nav.NavigationMap(-1,-2,.04,100,100)
        x,y=np.meshgrid(np.arange(-.8,2.,.012),np.arange(-1.,1.,.012))
        clear = ~((x>.36)&(x<.52)&(y>.25))
        points = np.c_[x[clear],y[clear],np.zeros(clear.sum())]
        terrain.update(np.ascontiguousarray(points,np.float32),0.)
        start=np.array([0.,0.,.7])
        forward=np.array([1.,0.])
        def turn(t):
            return observed_turn(terrain,start,forward,forward,t,0.,lambda _: .36,max_yaw=np.pi/6)
        self.assertIsNone(observed_turn(terrain,start,forward,forward,.1,0.,lambda _: .36))
        self.assertFalse(terrain.flat_corridor(start,forward,.1,0.,.36,.3,.5,.5).valid)
        tangent,report=turn(.1)
        self.assertLess(report['yaw_offset_deg'],0)
        self.assertTrue(terrain.flat_corridor(start,tangent,.1,0.,.36,.3,.5,.5).valid)
        self.assertIsNone(turn(.51))
        points[:,2]=.4
        terrain.update(np.ascontiguousarray(points,np.float32),.6)
        self.assertIsNone(turn(.6))

    def test_tangent_changes_by_at_most_original_mission_yaw(self):
        from visual_runtime.route_bearing import step_tangent
        forward=np.array([0.,1.])
        for angle in [-.6,-.03,0.,.03,.6]:
            tangent=step_tangent(forward,np.array([-np.sin(angle),np.cos(angle)]))
            self.assertAlmostEqual(np.linalg.norm(tangent),1.)
            self.assertAlmostEqual(np.arctan2(-tangent[0],tangent[1]),np.clip(angle,-.12,.12))

    def test_marker_stop_depends_on_closing_speed_and_releases_short_stop(self):
        from visual_runtime.route_bearing import stop_for_marker
        delta=np.array([1.2,0.])
        self.assertTrue(stop_for_marker(delta,[.45,0.],False))
        self.assertFalse(stop_for_marker(delta,[0.,.45],False))
        self.assertFalse(stop_for_marker(delta,[-.45,0.],False))
        self.assertTrue(stop_for_marker(delta,[.1,0.],True))
        self.assertFalse(stop_for_marker(delta,[.0,0.],True))
        self.assertTrue(stop_for_marker([.68,0.],[.0,0.],False))

    def test_fast_requires_an_observed_straight_route_through_braking_range(self):
        from visual_runtime.route_bearing import straight_route
        def check(points):
            return straight_route(points,np.zeros(3),np.array([1.,0.]),2.6)
        self.assertTrue(check([[0,0],[.42,.02],[2.62,.08],[3.,1.]]))
        self.assertFalse(check([[0.,0.],[.4,0.],[1.8,0.]]))
        self.assertFalse(check([[0.,0.],[.4,0.],[1.2,.4],[2.7,0.]]))
        self.assertFalse(check([[0.,0.],[.6,0.],[.4,0.],[2.7,0.]]))
        self.assertFalse(check(None))

