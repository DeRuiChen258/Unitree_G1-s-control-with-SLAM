import numpy as np
from visual_runtime.keyframe_memory import TerrainMemory


def frame(mem,t,z=1.,shift=0.,valid=True,changed=False,map_id=1):
    pose=np.eye(4)
    pose[1,3]=shift
    K=np.diag([10.,10.,1.])
    y,x=np.indices((8,8))
    depth=np.full((8,8),z)
    cloud=np.stack([x*z/10,y*z/10+shift,depth],axis=-1)
    return mem.update(t,round(t*100)+1,map_id,valid,changed,pose,K,depth,cloud,200)


def test_select_seconds_old_frame_without_refreshing_age():
    m=TerrainMemory(stride=1)
    frame(m,0.)
    for i in range(1,11):
        p,r=frame(m,i*.5,0.)
        assert r['selected']==1 and r['holes']==64 and (p[:,3]==0).all()
    p,r=frame(m,5.1,0.)
    assert not len(p) and not r['cached']


def test_current_occlusion_and_disproved_geometry():
    m=TerrainMemory(stride=1)
    frame(m,0.)
    p,r=frame(m,.1,.5)
    assert r['selected'] is None and (p[:,2]==.5).all()
    p,r=frame(m,.2,2.)
    assert r['rejected']==64 and (p[:,2]==2).all()
    assert not len(frame(m,.3,0.)[0])


def test_reset_and_bounded_storage():
    for kw in [dict(valid=False),dict(changed=True),dict(map_id=2),dict(shift=.5)]:
        m=TerrainMemory(stride=1)
        frame(m,0.)
        assert not len(frame(m,.2,0.,**kw)[0])
    m=TerrainMemory(stride=1)
    for i in range(80):frame(m,.1*i)
    assert len(m.frames)<=16


def test_camera_motion_preserves_old_points_below_view():
    m=TerrainMemory(stride=1)
    frame(m,0.)
    p,r=frame(m,.1,shift=-.2)
    assert r['below_view']==16 and r['holes']==0
    assert (p[:64,3]==.1).all() and (p[64:,3]==0.).all()
    assert (p[64:,1]>.59).all()


def test_local_orb_history_survives_odom_offset_without_moving_current_points():
    m=TerrainMemory(stride=1)
    frame(m,0.)
    T=np.eye(4)
    T[0,3]=.65
    depth=np.zeros((8,8))
    p,info=m.update(.1,11,1,True,False,T,np.diag([10.,10.,1.]),depth,
                    np.zeros((8,8,3)),100,np.linalg.inv(T))
    assert not info['reset'] and info['holes']==64
    assert np.isclose(p[:,0].min(),.65)
    assert np.all(p[:,3]==0.)


def test_rgb_disagreement_suppresses_hidden_depth_and_does_not_fill_it_later():
    m=TerrainMemory(stride=1)
    k=np.diag([10.,10.,1.])
    y,x=np.indices((8,8))
    cloud=np.stack([x*.1,y*.1,np.ones_like(x)],axis=-1)
    rgb=np.zeros((8,8,3),np.uint8)
    m.update(0.,1,1,True,False,np.eye(4),k,np.ones((8,8)),cloud,100,rgb=rgb)
    rgb[:4]=255
    p,r=m.update(.1,2,1,True,False,np.eye(4),k,np.zeros((8,8)),cloud,100,rgb=rgb)
    assert r['holes']==32 and np.all(p[:,1]>.39)
    assert len(m.frames)==1 and (p[:,3]==0.).all()


def test_dense_winner_recovers_pixels_without_covering_live_obstacle():
    m=TerrainMemory(stride=3)
    frame(m,0.)
    z=np.zeros((8,8))
    z[2:4,2:4]=.5
    y,x=np.indices(z.shape)
    cloud=np.stack((x*z/10,y*z/10,z),axis=-1)
    p,info=m.update(.1,2,1,True,False,np.eye(4),np.diag([10.,10.,1.]),z,cloud,200)
    assert info['holes']==60 and info['selected']==1
    old=p[p[:,3]==0.]
    uv=np.rint(old[:,:2]*10).astype(int)
    assert not np.any(np.all((uv>=2)&(uv<4),axis=1))
    assert len(m.frames)==1
