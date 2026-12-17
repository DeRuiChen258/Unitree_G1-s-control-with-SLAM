from types import SimpleNamespace

import numpy as np

from visual_runtime.pick_reference import CENTERS, PickReference


def test_distal_alignment_requires_two_sides_and_continuous_dwell():
    pos=np.array([.5,.02,.55])
    tips=pos+np.array([[0.,.075,0.],[0.,-.075,0.]])
    model=SimpleNamespace(body_id=lambda name:int(name.startswith("right")),
                          body_position=lambda i:tips[i]-CENTERS[i]-[.05,0,0],
                          rotation=lambda i:np.eye(3))
    pick=PickReference(model,pos,0.)
    pick.aligned=2.5
    assert pick.alignment(model)
    pick.update(model,5.)
    assert pick.lift_start is None
    tips[0,1]=tips[1,1]
    assert not pick.alignment(model)
    pick.update(model,5.1)
    tips[0,1]=pos[1]+.075
    pick.update(model,5.3)
    assert pick.lift_start is None
    pick.update(model,5.51)
    assert pick.lift_start==5.51


def test_distal_alignment_rejects_high_or_short_reach():
    pos=np.array([.5,.02,.55])
    tips=pos+np.array([[0.,.075,0.],[0.,-.075,0.]])
    model=SimpleNamespace(body_id=lambda name:int(name.startswith("right")),
                          body_position=lambda i:tips[i]-CENTERS[i]-[.05,0,0],
                          rotation=lambda i:np.eye(3))
    pick=PickReference(model,pos,0.)
    tips[1,2]+=.05
    assert not pick.alignment(model)
    tips[1,2]-=.05
    tips[0,0]-=.06
    assert not pick.alignment(model)


def test_alignment_loss_cancels_lift_and_retracts():
    pos=np.array([.5,.02,.55])
    tips=pos+np.array([[0.,.045,0.],[0.,-.045,0.]])
    model=SimpleNamespace(body_id=lambda name:int(name.startswith("right")),
                          body_position=lambda i:tips[i]-CENTERS[i]-[.05,0,0],
                          rotation=lambda i:np.eye(3))
    pick=PickReference(model,pos,0.)
    pick.lift_start=4.
    pick.initial[:,0]-=.2
    start=pick.squeeze_reference(model,np.zeros((2,3)),5.)
    assert pick.phase=='LOST_ALIGNMENT'
    opened=pick.update(model,5.8)
    assert opened[0,1]>start[0,1] and opened[1,1]<start[1,1]
    np.testing.assert_allclose(opened[:,2],start[:,2])
    end=pick.update(model,8.1)
    assert pick.phase=='GRASP_FAILED'
    np.testing.assert_allclose(end+pick.offsets(model),pick.initial)
    np.testing.assert_allclose(pick.squeeze_reference(model,end,8.1),end)


def test_fast_reach_preserves_path_and_real_time_alignment_dwell():
    pos=np.array([.5,.02,.55])
    tips=pos+np.array([[0.,.075,0.],[0.,-.075,0.]])
    model=SimpleNamespace(body_id=lambda name:int(name.startswith("right")),
                          body_position=lambda i:tips[i]-CENTERS[i]-[.05,0,0],
                          rotation=lambda i:np.eye(3))
    base=PickReference(model,pos,0.)
    fast=PickReference(model,pos,0.,rate=1.3)
    base.aligned=2.5
    fast.aligned=2.5/1.3
    for t in (2.7,3.5,4.7,5.01):
        np.testing.assert_allclose(base.update(model,t),fast.update(model,t/1.3))
    fast.update(model,5.01/1.3+.19)
    assert fast.lift_start is None
    fast.update(model,5.01/1.3+.21)
    assert fast.lift_start is not None


def test_cup_preload_requires_measured_load_and_releases_on_loss():
    pos=np.array([.5,.02,.55])
    centers=pos+np.array([[0.,.075,0.],[0.,-.075,0.]])
    model=SimpleNamespace(body_id=lambda name:int(name.startswith("right")),
                          body_position=lambda i:centers[i]-CENTERS[i],
                          rotation=lambda i:np.eye(3))
    pick=PickReference(model,pos,0.,centered=True)
    wrists=centers-CENTERS
    np.testing.assert_allclose(pick.squeeze_reference(model,wrists,3.),wrists)
    pick.lift_start=4.
    for t,offset in [(4.,0.),(4.8,.22),(6.,.22)]:
        delta=pick.squeeze_reference(model,wrists,t)-wrists
        np.testing.assert_allclose(delta,[[0.,-offset,0.],[0.,offset,0.]])
    for _ in range(400):
        pick.update_load(np.array([1.,1.]),.005,6.)
    assert np.isclose(pick.force_bias,.14)
    for _ in range(400):
        pick.update_load(np.array([0.,1.]),.005,6.)
    assert pick.force_bias==0.
    centers[:,1]=pos[1]+np.array([.05,-.05])
    np.testing.assert_allclose(pick.squeeze_reference(model,wrists,6.1),centers-CENTERS)
    assert pick.phase=='LOST_ALIGNMENT'


def test_lift_pose_requires_new_cup_observations_and_both_loads():
    pos=np.array([.5,.02,.55])
    raised=pos+[0.,0.,.07]
    centers=raised+np.array([[0.,.075,0.],[0.,-.075,0.]])
    model=SimpleNamespace(body_id=lambda name:int(name.startswith("right")),
                          body_position=lambda i:centers[i]-CENTERS[i],
                          rotation=lambda i:np.eye(3))
    pick=PickReference(model,pos,0.,centered=True)
    pick.lift_start=2.
    pick.phase='LIFT_POSE'
    pick.side_force=np.ones(2)*1.5
    for t in np.arange(4.,6.,.05):
        assert not pick.observe_cup(t,4.,raised,True,centers)
        assert not pick.observe_cup(t,t,pos,True,centers)
    for i in range(11):
        assert pick.observe_cup(6+i/10,6+i/10,raised,True,centers)==(i==10)
    pick.side_force[1]=.2
    assert not pick.observe_cup(7.01,7.,raised,True,centers)
    assert pick.observed_hold_s==0.
    pick.side_force[1]=1.5
    assert not pick.observe_cup(7.1,7.1,raised,False,centers)
    assert not pick.observe_cup(7.2,7.2,None,True,centers)


def test_balanced_height_and_continuous_load_loss():
    pos=np.array([.5,.02,.55])
    centers=pos+np.array([[0.,.075,.01],[0.,-.075,-.01]])
    model=SimpleNamespace(body_id=lambda name:int(name.startswith("right")),
                          body_position=lambda i:centers[i]-CENTERS[i],
                          rotation=lambda i:np.eye(3))
    pick=PickReference(model,pos,0.,centered=True)
    pick.lift_start=4.
    wrists=centers-CENTERS
    pick.side_force=np.array([.8,1.2])
    correction=pick.squeeze_reference(model,wrists,6.)-wrists
    np.testing.assert_allclose(correction[:,2],[-.02,.02])
    pick.side_force[:]=1.2
    pick.squeeze_reference(model,wrists,6.1)
    pick.side_force[0]=.8
    pick.squeeze_reference(model,wrists,6.2)
    pick.squeeze_reference(model,wrists,6.35)
    assert not hasattr(pick,'abort_time')
    np.testing.assert_allclose(pick.squeeze_reference(model,wrists,6.37),wrists)
    assert pick.phase=='LOST_LOAD'
    pick.update(model,9.4)
    assert pick.phase=='GRASP_FAILED'


def test_lift_mirrors_hand_rotation_without_moving_cup_target():
    pos=np.array([.1,.55,.56])
    rotation=np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]])
    model=SimpleNamespace(body_id=lambda name:int(name.startswith("right")),
                          body_position=lambda i:pos-rotation@CENTERS[i],
                          rotation=lambda i:rotation)
    pick=PickReference(model,pos,0.,centered=True)
    pick.aligned=2.5
    pick.lift_start=5.
    start=pick.update(model,5.85)
    end=pick.update(model,8.36)
    np.testing.assert_allclose(end-start,[[0.,0.,.12]]*2,atol=1e-10)
    np.testing.assert_allclose(pick.object,pos)

    assert pick.palm_yaw(0,5.)==0.
    assert pick.palm_yaw(0,5.3)==-pick.palm_yaw(1,5.3)
    assert pick.palm_yaw(0,8.)==-.35
    pick.abort_time=8.
    assert pick.palm_yaw(0,8.01)==0.


def test_loaded_stance_restores_forward_margin_and_withdraws_continuously():
    pick=PickReference.__new__(PickReference)
    pick.start=0.
    pick.rate=1.
    pick.centered=True
    pick.base=np.eye(3)
    pick.yaw=np.array([1.,0.])
    pick.shift=.05
    pick.lift_start=5.
    def position(t):
        return pick.stance(t,None,None,np.zeros(3))[2]
    assert np.isclose(position(5.)[0],.05)
    assert np.isclose(position(8.5)[0],.78*.03)
    pick.abort_time=8.5
    np.testing.assert_allclose(position(8.6),position(8.5))
    np.testing.assert_allclose(position(11.6),0.)


def test_cup_timer_excludes_motion_and_frames_captured_before_lift_pose():
    pos=np.array([.5,.02,.55])
    raised=pos+[0.,0.,.07]
    centers=raised+np.array([[0.,.075,0.],[0.,-.075,0.]])
    model=SimpleNamespace(body_id=lambda name:int(name.startswith("right")),
                          body_position=lambda i:centers[i]-CENTERS[i],
                          rotation=lambda i:np.eye(3))
    pick=PickReference(model,pos,0.,centered=True,rate=1.3)
    pick.lift_start=4.
    pick.phase='LIFT'
    pick.side_force=np.ones(2)*1.5
    for t in np.arange(5.,6.57,.08):
        assert not pick.observe_cup(t,t,raised,True,centers)
    pick.phase='LIFT_POSE'
    assert not pick.observe_cup(6.6,6.55,raised,True,centers)
    assert pick.observed_since is None
    assert not pick.observe_cup(6.7,6.7,raised,True,centers)
    assert pick.observed_hold_s==0.
