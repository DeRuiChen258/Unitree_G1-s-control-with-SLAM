import json
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from scripts.evaluate_pick import sample, score


def contact(name,force,reverse=False):
    a,b='/World/'+name+'/mesh','/World/TargetObject/Collision'
    return dict(a=b if reverse else a,b=a if reverse else b,
                force_world_N=(-np.array(force) if reverse else force).tolist() if reverse else force)


def held():
    return [contact('Robot/left_rubber_hand',[0,-2,1]),
            contact('Robot/right_rubber_hand',[0,2,1],True)]


def frame(t,z,contacts):
    return dict(timestamp=t,ncon=len(contacts),contacts=contacts,object_pose_xyz_xyzw=[0,0,z,0,0,0,1])


def test_push_throw_and_forearm_do_not_count():
    for contacts in [[],held()[:1],held()+[contact('PlatformTable',[0,0,.3])],
                     held()+[contact('Robot/left_wrist_yaw_link',[0,0,1])],
                     [contact('Robot/'+s+'_rubber_hand',[1,0,0]) for s in ('left','right')]]:
        assert not sample(frame(.01,.7,contacts),np.full(3,.1),.5,.2)[-1]


def test_lowest_rotated_vertex():
    r=frame(.1,.61,held())
    assert sample(r,np.full(3,.1),.5,.2)[-1]
    r['object_pose_xyz_xyzw'][3:]=Rotation.from_euler('x',45,degrees=True).as_quat().tolist()
    assert not sample(r,np.full(3,.1),.5,.2)[-1]


def test_hold_must_be_continuous(tmp_path):
    def save(name,obj):
        p=tmp_path/name
        p.parent.mkdir(exist_ok=True)
        p.write_text(json.dumps(obj))
    save('scene_evaluator_only/layout_evaluator_only.json',dict(task='task05',objects=[
        dict(name='TargetObject',mass_kg=.2,size=[.1]*3,dynamic=True),
        dict(name='PlatformTable',center=[0,0,.25],size=[.3,.3,.5])]))
    save('episode_config.json',dict(physics_dt_s=.0025))
    save('summary.json',dict(mission='task05',run_id=tmp_path.name,evaluation=dict(samples=402)))
    p=tmp_path/'physics_audit/contacts.jsonl'
    p.parent.mkdir()
    rows=[frame(.0025,.55,[contact('PlatformTable',[0,0,2])])]
    rows.extend(frame(i*.0025,.65,held()) for i in range(2,403))
    def write():
        p.write_text(''.join(json.dumps(r)+'\n' for r in rows))
    write()
    assert score(tmp_path)['physical_lift_observed']
    rows[200]=frame(.5025,.65,[])
    write()
    assert not score(tmp_path)['physical_lift_observed']
    del rows[200]
    write()
    with pytest.raises(ValueError):
        score(tmp_path)
