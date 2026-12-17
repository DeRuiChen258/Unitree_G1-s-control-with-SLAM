from pathlib import Path
import numpy as np
import visual_control as native
from visual_runtime.pick_reference import PickReference,WRISTS
from visual_runtime.controller import MODEL


def test_pick_cannot_lift_from_elapsed_time_alone():
    model=native.RigidModel(str(MODEL))
    q=np.zeros(29)
    model.update(np.array([0.,0.,.76]),np.array([1.,0.,0.,0.]),np.zeros(3),np.zeros(3),q,q)
    pick=PickReference(model,[.55,0.,.55],0.)
    np.testing.assert_allclose(pick.update(model,0.),[model.body_position(model.body_id(n)) for n in WRISTS],atol=1e-8)
    desired=pick.update(model,12.)
    assert pick.phase=='STAGE' and pick.lift_start is None
    posture=pick.arm_posture(model,q,desired,.005)
    np.testing.assert_array_equal(posture[:15],q[:15])
    assert 0<np.max(abs(posture[15:]))<=.007501


def test_observed_translation_moves_both_palm_targets():
    model=native.RigidModel(str(MODEL))
    q=np.zeros(29)
    model.update(np.array([0.,0.,.76]),np.array([1.,0.,0.,0.]),np.zeros(3),np.zeros(3),q,q)
    a=PickReference(model,[.55,0.,.55],0.)
    b=PickReference(model,[.55,.07,.55],0.)
    np.testing.assert_allclose(b.update(model,4.)-a.update(model,4.),[[0.,.07,0.]]*2,atol=1e-8)
