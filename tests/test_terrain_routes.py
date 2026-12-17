import numpy as np
from scripts.evaluate_terrain_profile import route_evidence


def audit(profile, names, loaded, last=3., y=0.):
    return route_evidence(profile,[dict(name='terrain_'+n,center=[1.5,.65],size=[1.,.1]) for n in names],
                          np.array([[0.,0.],[1.5,y],[last,0.]]),1.,2.,{k:{.5} for k in loaded})


def test_slope_both_faces_and_exit_required():
    names=['slope_0','slope_1']
    assert not audit('slope',names,names[:1])['through']
    assert not audit('slope',names,names,1.9)['through']
    assert audit('slope',names,names)['through']


def test_narrow_requires_exit_inside_walls():
    assert not audit('narrow',['wall'],[],1.9)['through']
    assert not audit('narrow',['wall'],[],y=.7)['through']
    assert audit('narrow',['wall'],[])['through']


def test_rubble_rows_allow_lateral_choice():
    names=['stone_0_0','stone_0_1','stone_1_0']
    assert not audit('rubble',names,names[:2])['through']
    assert audit('rubble',names,names[1:])['through']


def test_step_over_needs_clearance_evidence():
    a=audit('low_obstacles',['low_0'],[])
    assert a['clearance_review_required'] and not a['through']
