"""Local route search on the existing observed map, independent of actuator control."""
import math
import numpy as np


def straight_route(points, start, forward, horizon):
    """Require an observed path within the fast selector's heading envelope."""
    if points is None or len(points)<2:
        return False
    delta=np.asarray(points)[:,:2]-np.asarray(start)[:2]
    longitudinal=delta@forward
    lateral=delta@np.array([-forward[1],forward[0]])
    ends=np.flatnonzero(longitudinal>=horizon)
    if not len(ends):
        return False
    last=ends[0]+1
    # One grid cell accounts for quantization. Reject hairpins and routes
    # leaving the 0.10 rad fast heading cone before reaching the horizon.
    return bool(np.all(np.diff(longitudinal[:last])>=-.04)
                and np.all(np.abs(lateral[:last])<=.04+np.maximum(0.,longitudinal[:last])*math.tan(.10)))


def stop_for_marker(delta, velocity, holding):
    """Reserve the observed coast distance before a static marker.

    v150 moved about 0.60 m from a closing speed of 0.45 m/s after
    requesting HOLD. Use closing speed only. Arrival is verified separately.
    """
    distance=float(np.linalg.norm(delta))
    if distance<=.68:
        return True
    closing=max(0.,float(np.dot(velocity,delta))/distance)
    if holding and np.linalg.norm(velocity)>.08:
        return True
    return distance<=.68+min(1.45,closing*(.90/.45))


def step_tangent(forward, desired):
    """Apply the original MissionController per-step yaw envelope to the route tangent."""
    angle = math.atan2(forward[0]*desired[1]-forward[1]*desired[0], forward@desired)
    angle = float(np.clip(angle,-.12,.12))
    c,s=math.cos(angle),math.sin(angle)
    return np.array([c*forward[0]-s*forward[1],s*forward[0]+c*forward[1]])


def observed_turn(terrain, origin, forward, desired, now, ground, width_for, near=.30, far=.50, max_yaw=.12):
    """Choose a short fully observed flat segment closest to the map tangent.

    This is for stationary double support only. The caller independently checks
    the selected corridor and any prospective sole patch before the next step.
    """
    desired_yaw = math.atan2(forward[0]*desired[1]-forward[1]*desired[0], forward@desired)
    candidates = sorted(range(-30,31,3), key=lambda d: abs(math.radians(d)-desired_yaw))
    for degrees in candidates:
        yaw = math.radians(degrees)
        if abs(yaw)>max_yaw or abs(yaw-desired_yaw)>math.pi/4:
            continue
        c,s = math.cos(yaw),math.sin(yaw)
        direction = np.array([c*forward[0]-s*forward[1], s*forward[0]+c*forward[1]])
        width = width_for(direction)
        corridor = terrain.flat_corridor(origin,direction,now,ground,width,near,far,.5)
        if not corridor.valid:
            continue
        return direction,dict(yaw_offset_deg=degrees,body_half_width_m=float(width),
                              checked_cells=int(corridor.checked_cells),near_m=near,far_m=far)
    return None
