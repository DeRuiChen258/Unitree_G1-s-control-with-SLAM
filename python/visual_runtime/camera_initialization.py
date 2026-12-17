"""Encoder/CAD camera prior before the first physical motion tick.

The same upright contact-plane gauge as StandingController initialization;
no simulator pose, scene, state estimator write or control output is used.
"""
import numpy as np
from scipy.spatial.transform import Rotation


def initial_camera_geometry(own_model,q,dq,cameras):
    q=np.asarray(q,float);dq=np.asarray(dq,float)
    if q.shape!=(29,) or dq.shape!=(29,) or not np.isfinite(np.r_[q,dq]).all():raise ValueError('Initial encoder schema')
    zero=np.zeros(3);quaternion=np.array([1.,0,0,0])
    own_model.update(zero,quaternion,zero,zero,q,dq)
    height=-float(own_model.state().feet[:,2].min())
    position=np.array([0.,0.,height]);own_model.update(position,quaternion,zero,zero,q,dq)
    base=np.eye(4);base[:3,3]=position;views=[]
    for c in cameras:
        link=np.eye(4);body=own_model.body_id(c['body'])
        link[:3,:3]=own_model.rotation(body);link[:3,3]=own_model.body_position(body)
        optical=np.eye(4);optical[:3,3]=c['offset']
        optical[:3,:3]=Rotation.from_euler('y',c['pitch']).as_matrix()@np.array([[0,0,1],[-1,0,0],[0,-1,0.]])
        views.append(link@optical)
    return base,tuple(views),own_model.self_geometry_boxes()
