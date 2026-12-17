"""Observed stair-edge clearance; never supplies a missing contact surface.

This augments the 2.5D corridor guard, not the independent swept-CAD audit.
Both bordering sole patches must be measured. All upper-body column slices
must have real camera evidence. Unknown, expired or occupied space blocks.
"""
import numpy as np


def observed_edge_clearance(terrain,space,xy,forward,top,now):
    diagnostic={'pass':False,'reason':'missing_bounded_observed_step'}
    if terrain is None or space is None:return diagnostic
    xy=np.asarray(xy,float);forward=np.asarray(forward,float)
    endpoints=[]
    for direction in [-1.,1.]:
        found=None
        for distance in [.04,.08,.12]:
            point=xy+direction*distance*forward;s=terrain.surface(*map(float,point),now)
            if s.valid and 0<=s.age<=.5 and s.roughness<=.025:
                found=(point,s.height,distance);break
        if found is None:return diagnostic
        endpoints.append(found)
    if sum(p[2] for p in endpoints)>.16+1e-9:return diagnostic
    heights=np.array([p[1] for p in endpoints]);jump=float(abs(np.diff(heights)[0]))
    if not .06<=jump<=.18:return diagnostic
    diagnostic.update(observed_border_heights_m=heights.tolist(),gap_bound_m=sum(p[2] for p in endpoints))
    patches=[];yaw=float(np.arctan2(forward[1],forward[0]))
    for direction,(_,height,_) in zip([-1.,1.],endpoints):
        point=np.r_[xy+direction*.18*forward,height]
        patch=terrain.foothold(point,now,.04,.17,.085,yaw,np.empty((0,3)),.025,.5)
        if not patch.valid or abs(patch.position[2]-height)>.025:
            diagnostic['reason']='unobserved_border_sole_patch';return diagnostic
        patches.append(patch.position.tolist())
    diagnostic['border_sole_patches']=patches
    bottom=float(heights.max()+.03)
    if not np.isfinite(top) or top<=bottom or top-bottom>2.:
        diagnostic['reason']='invalid_own_body_envelope';return diagnostic
    for z in np.arange(bottom,top,.03):
        lo=np.r_[xy-.02,z];hi=np.r_[xy+.02,min(z+.03,top)]
        result=space.box(lo,hi,now,2.,.01)
        if not result.free:
            diagnostic.update(reason='body_column_occupied' if result.occupied else 'body_column_unobserved',
                blocked_lower=lo.tolist(),blocked_upper=hi.tolist(),camera_id=result.camera_id,
                source_timestamp=result.source_timestamp);return diagnostic
    diagnostic.update(pass_=True,reason='observed_step_and_clear_upper_body_column',envelope_top_m=float(top))
    diagnostic['pass']=diagnostic.pop('pass_')
    return diagnostic
