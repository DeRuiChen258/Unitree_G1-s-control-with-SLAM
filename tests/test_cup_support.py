from types import SimpleNamespace
import numpy as np
from visual_runtime.cup_support import CupSupport
from visual_runtime.pick_reference import CENTERS
from scripts.check_cup_support import support_forces


def setup():
    p=np.array([.5,0.,.57])
    centers=p+np.array([[0.,.07,.10],[0.,-.07,.10]])
    model=SimpleNamespace(body_id=lambda name:int(name.startswith("right")),
                          body_position=lambda i:centers[i]-CENTERS[i],
                          rotation=lambda i:np.eye(3))
    pick=CupSupport(model,p,0.,centered=True)
    pick.aligned=2.5
    pick.lift_start=5.
    pick.phase="LIFT"
    pick.side_force=np.ones(2)*1.5
    pick.side_force_since=6.9
    return model,pick,p,centers


def test_transfer_requires_distinct_clearance_observations():
    model,pick,p,centers=setup()
    for t in (7.,7.08):
        pick.observe_cup(t,t,p+[0,0,0.],True,centers)
    assert pick.transfer_start is None
    high=p+[0,0,.10]
    for t in (7.2,7.28):
        pick.observe_cup(t,7.2,high,True,centers)
    assert pick.transfer_start is None
    pick.observe_cup(7.3,7.3,high,True,centers)
    assert pick.transfer_start==7.3
    pick.lower_start=7.3
    end=pick.update(model,9.6)+CENTERS
    assert pick.phase=='BASE_SUPPORT'
    assert end[0,2]<high[2]-.07 and end[1,2]>high[2]-.04
    assert abs(end[0,1])<.02 and end[1,1]<0
    assert pick.palm_roll(0,9.)< -1.5 and pick.palm_roll(1,9.)==0.


def test_pinching_or_touching_base_edge_is_not_underside_support():
    def contact(hand,part,force,normal):
        return dict(a='/Robot/'+hand+'_rubber_hand/mesh',b='/TargetObject/'+part,
                    force_world_N=force,normal_world=normal,position_world=[0,0,.5])
    row=dict(object_pose_xyz_xyzw=[0,0,.57,0,0,0,1],contacts=[
        contact('right','Wall05',[0,1,0],[0,1,0]),
        contact('left','Wall15',[0,-1,2],[0,-1,0])])
    assert support_forces(row,.14)==(0.,1.)
    row['contacts'][1]['b']='/TargetObject/Base'
    assert support_forces(row,.14)==(0.,1.)
    row['contacts'][1]['normal_world']=[0,0,1]
    assert support_forces(row,.14)==(2.,1.)



def test_right_wall_preload_is_larger_than_left_support_hand():
    model,pick,p,centers=setup()
    pick.transfer_start=7.3
    pick.seat=p+[0.,0.,.1]
    pick.left_start=centers[0].copy()
    pick.current_cup=pick.seat.copy()
    pick.current_cup_timestamp=9.
    pick.support_load=2.
    pick.lower_start=7.3
    wrists=np.stack([model.body_position(i) for i in pick.ids])
    targets=pick.squeeze_reference(model,wrists,9.)
    # At the end of transfer, left hand becomes the cup base support and
    # right hand keeps the additional inward wall preload.
    assert np.linalg.norm(targets[1]-wrists[1])>np.linalg.norm(targets[0]-wrists[0])


def test_right_wall_preload_starts_during_lift_before_transfer():
    model,pick,p,centers=setup()
    wrists=np.stack([model.body_position(i) for i in pick.ids])
    plain=pick.squeeze_reference(model,wrists,5.75)
    # The right hand must already receive its extra inward bias before a
    # visually occluded cup can trigger the under-base transfer.
    baseline=PickReference_for_test(model,p,5.75,centers)
    expected=baseline.squeeze_reference(model,wrists,5.75)
    assert np.isclose((plain[1]-expected[1])@pick.axis,.045,atol=1e-6)
    assert np.isclose((plain[0]-expected[0])@pick.axis,0.,atol=1e-6)


def test_right_force_feedback_remains_active_while_left_hand_prepositions():
    model,pick,p,centers=setup()
    pick.transfer_start=7.3
    pick.lift_clearance=.02
    pick.phase='LIFT'
    wrists=np.stack([model.body_position(i) for i in pick.ids])
    expected=PickReference_for_test(model,p,8.,centers).squeeze_reference(model,wrists,8.)
    actual=pick.squeeze_reference(model,wrists,8.)
    assert np.allclose(actual[0],wrists[0])
    assert np.isclose((actual[1]-expected[1])@pick.axis,.045,atol=1e-6)


def PickReference_for_test(model,p,now,centers):
    from visual_runtime.pick_reference import PickReference
    ref=PickReference(model,p,now,centered=True)
    ref.lift_start=5.
    ref.phase='LIFT'
    return ref
