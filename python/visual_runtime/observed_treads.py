"""Case-frame tread centres from fresh RGB-D map cells only.

The original case uses (front + back) / 2. Unknown map boundaries are not
riser detections. This module provides positions, never gait timing or torque.
"""
import numpy as np


def next_tread_centre(terrain, frame, origin, lane, stance_x, now):
    cells=np.asarray(terrain.export_cells(now))
    if cells.ndim!=2 or cells.shape[1]!=7 or not len(cells):
        return None,{'reason':'NO_OBSERVED_CELLS'}
    fresh=(cells[:,6]>=0)&(cells[:,6]<.5)&(cells[:,4]<.025)
    local=(cells[:,:3]-origin)@frame
    ahead=local[fresh&(abs(local[:,1]-lane)<.10)&(local[:,0]>stance_x)]
    if not len(ahead):return None,{'reason':'NO_FRESH_LANE'}
    # Sampling finer than the existing 4cm map retains exact case lane XY.
    # Surface queries must satisfy the same map quality/age gates.
    samples=[]
    for x in np.arange(max(0.,stance_x-.20),float(ahead[:,0].max())+.011,.01):
        heights=[]
        for y in [lane-.02,lane,lane+.02]:
            p=frame@np.array([x,y,0.])+origin
            s=terrain.surface(float(p[0]),float(p[1]),now)
            if s.valid and 0<=s.age<.5 and s.roughness<.025:
                heights.append(float(s.height-origin[2]))
        if len(heights)>=2 and np.ptp(heights)<.025:
            samples.append((float(x),float(np.median(heights))))
    groups=[]
    for x,z in samples:
        if not groups or x-groups[-1][-1][0]>.12 or abs(z-np.median([p[1] for p in groups[-1]]))>.025:
            groups.append([])
        groups[-1].append((x,z))
    for i in range(1,len(groups)-1):
        before,current,after=groups[i-1:i+2]
        z=float(np.median([p[1] for p in current]))
        dz=[z-float(np.median([p[1] for p in before])),float(np.median([p[1] for p in after]))-z]
        gaps=[current[0][0]-before[-1][0],after[0][0]-current[-1][0]]
        # Both bounding height transitions must be observed. A missing region,
        # occlusion, stale strip or flat crop edge cannot create a tread.
        if min(abs(v) for v in dz)<.08 or max(gaps)>.12:continue
        front=.5*(before[-1][0]+current[0][0]);back=.5*(current[-1][0]+after[0][0])
        x=.5*(front+back)
        if front<=stance_x+.04 or back-front<.23:continue
        return frame@np.array([x,lane,z])+origin,{'reason':'OBSERVED_TREAD_CENTRE',
            'front_case_x_m':front,'back_case_x_m':back,'centre_case_x_m':x,
            'case_lane_y_m':float(lane),'observed_height_case_m':z,
            'edge_bracket_width_m':gaps,'position_formula':'(front + back) / 2'}
    return None,{'reason':'WAIT_TWO_OBSERVED_TREAD_EDGES'}
