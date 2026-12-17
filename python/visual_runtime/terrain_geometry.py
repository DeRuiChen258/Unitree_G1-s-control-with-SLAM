"""Geometry observations only: no skill, foot selection, clock or command."""
from dataclasses import dataclass
import numpy as np


def correct_stair_camera(points,width,height,T_odom_optical,timestamp,camera_id):
    """Source staircase only: pitch from measured horizontal support normals.

    The camera origin and body estimate stay fixed. This is a visual geometry
    calibration, never an estimator measurement or action parameter.
    """
    import visual_navigation as navigation
    corrected=navigation.correct_stair_pitch(np.ascontiguousarray(points,np.float32),int(width),int(height),
        np.asarray(T_odom_optical,dtype=float))
    record={'timestamp_s':float(timestamp),'camera_id':int(camera_id),'applied':bool(corrected.valid),
        'pitch_correction_rad':float(corrected.delta_rad),'normal_support_pixels':int(corrected.support_pixels),
        'normal_dispersion_rad':float(corrected.dispersion_rad),'measured_normal_odom':corrected.measured_normal.tolist(),
        'assumption':'SOURCE_STAIRCASE_HORIZONTAL_SUPPORT_PLANES','method':'MEASURED_PLANE_NORMAL_TO_GRAVITY_PITCH',
        'camera_origin_changed':False,'control_pose_changed':False}
    return np.array(corrected.points,dtype=np.float32,copy=True,order='C'),np.array(corrected.transform,copy=True),record


@dataclass(frozen=True)
class DepthEdge:
    timestamp_s: float
    endpoint_a_m: tuple
    endpoint_b_m: tuple
    lower_height_m: float
    position_bracket_m: float
    support_pixels: int
    camera_id: int

    @classmethod
    def from_record(cls,record):
        edge=cls(float(record['timestamp_s']),tuple(record['endpoint_a_m']),tuple(record['endpoint_b_m']),
            float(record['lower_height_m']),float(record['position_bracket_m']),
            int(record['support_pixels']),int(record['camera_id']))
        values=np.r_[edge.timestamp_s,edge.endpoint_a_m,edge.endpoint_b_m,edge.lower_height_m,edge.position_bracket_m]
        if len(edge.endpoint_a_m)!=3 or len(edge.endpoint_b_m)!=3 or not np.isfinite(values).all():
            raise ValueError('Depth edge finite 3D geometry required')
        if edge.position_bracket_m<=0 or edge.support_pixels<8 or edge.camera_id not in (0,1):
            raise ValueError('Depth edge support schema')
        return edge


def extract_depth_edges(points,width,height,T_odom_optical,timestamp,camera_id):
    """Measured upper-plane silhouettes from organized, self-filtered RGB-D."""
    import visual_navigation as navigation
    transform=np.asarray(T_odom_optical,dtype=float)
    if transform.shape!=(4,4) or not np.isfinite(transform).all():raise ValueError('Depth edge camera transform')
    forward=transform[:2,2]
    # A vertical optical axis has no horizontal heading. Image-down still
    # supplies a measured in-plane direction for deterministic line ordering.
    if np.linalg.norm(forward)<1e-6:forward=-transform[:2,1]
    rows=navigation.depth_edges(np.ascontiguousarray(points,np.float32),int(width),int(height),forward)
    return tuple(DepthEdge.from_record({'timestamp_s':timestamp,'endpoint_a_m':r[:3],
        'endpoint_b_m':r[3:6],'lower_height_m':r[6],'position_bracket_m':r[7],
        'support_pixels':r[8],'camera_id':camera_id}) for r in rows)


@dataclass(frozen=True)
class TerrainBand:
    timestamp_s: float
    section_y_m: float
    front_x_m: float
    back_x_m: float
    height_m: float
    front_bracket_m: float
    back_bracket_m: float
    back_is_boundary: bool = True


def observed_plane_interval(terrain,frame,origin,section_y,start,end,height,now):
    """Check a currently observed plane interval; never fill missing cells."""
    if end<=start:return False
    # The boundary itself belongs to the height transition. Sample the
    # preceding plane through the final half-sample, excluding the edge.
    for x in np.arange(start,end-.005+1e-9,.01):
        heights=[]
        for y in [section_y-.02,section_y,section_y+.02]:
            point=frame@np.array([x,y,0.])+origin
            sample=terrain.surface(float(point[0]),float(point[1]),now)
            if sample.valid and 0<=sample.age<.5 and sample.roughness<.025:
                heights.append(float(sample.height-origin[2]))
        if len(heights)<2 or max(abs(z-height) for z in heights)>=.025:return False
    return True


def observe_terrain_bands(terrain,frame,origin,section_y,now,depth_edges=(),require_depth_edges=False):
    cells=np.asarray(terrain.export_cells(now))
    if cells.ndim!=2 or cells.shape[1]!=7 or not len(cells):return ()
    fresh=(cells[:,6]>=0)&(cells[:,6]<.5)&(cells[:,4]<.025)
    local=(cells[:,:3]-origin)@frame
    stripe=local[fresh&(abs(local[:,1]-section_y)<.10)]
    if not len(stripe):return ()
    samples=[]
    for x in np.arange(max(0.,float(stripe[:,0].min())-.02),float(stripe[:,0].max())+.011,.01):
        heights=[]
        for y in [section_y-.02,section_y,section_y+.02]:
            p=frame@np.array([x,y,0.])+origin
            sample=terrain.surface(float(p[0]),float(p[1]),now)
            if sample.valid and 0<=sample.age<.5 and sample.roughness<.025:
                heights.append(float(sample.height-origin[2]))
        if len(heights)>=2 and np.ptp(heights)<.025:samples.append((float(x),float(np.median(heights))))
    groups=[]
    for x,z in samples:
        if not groups or x-groups[-1][-1][0]>.12 or abs(z-np.median([p[1] for p in groups[-1]]))>.025:groups.append([])
        groups[-1].append((x,z))
    def edge(before,after):
        if np.median([p[1] for p in before])>np.median([p[1] for p in after]):
            high=float(np.median([p[1] for p in before]));candidates=[]
            for observed in depth_edges:
                if not 0<=now-observed.timestamp_s<.5:continue
                a,b=(np.asarray([observed.endpoint_a_m,observed.endpoint_b_m])-origin)@frame
                if max(abs(a[2]-high),abs(b[2]-high))>=.025:continue
                # Intersect only the measured lateral span; never extend a
                # short visible edge across an occluded or unobserved lane.
                if abs(b[1]-a[1])<1e-6 or not min(a[1],b[1])<=section_y<=max(a[1],b[1]):continue
                x=float(a[0]+(section_y-a[1])*(b[0]-a[0])/(b[1]-a[1]))
                if before[-1][0]-.04<=x<=after[0][0]+.04:
                    candidates.append((observed.position_bracket_m,x))
            if candidates:
                bracket,x=min(candidates)
                return x,bracket
            if require_depth_edges:return None
            # A descending upper edge hides part of the lower plane. Its
            # first visible pixel is not the lower tread's front boundary.
            # Use the observed upper extent at this .01 m sampling scale;
            # retain the entire visibility gap as boundary uncertainty.
            return before[-1][0]+.005,after[0][0]-before[-1][0]
        return .5*(before[-1][0]+after[0][0]),after[0][0]-before[-1][0]
    result=[]
    for i in range(1,len(groups)-1):
        before,current,after=groups[i-1:i+2];height=float(np.median([p[1] for p in current]))
        changes=[height-float(np.median([p[1] for p in before])),float(np.median([p[1] for p in after]))-height]
        gaps=[current[0][0]-before[-1][0],after[0][0]-current[-1][0]]
        if min(abs(v) for v in changes)<.08 or max(gaps)>.12:continue
        front=edge(before,current);back=edge(current,after)
        if front is None or back is None or back[0]<=front[0]:continue
        result.append(TerrainBand(float(now),float(section_y),front[0],back[0],height,front[1],back[1]))
    # A trailing visible plane has a measured front edge but no observed far
    # edge. Report that distinction; perception must not invent a closing riser.
    if len(groups)>=2:
        before,current=groups[-2:];height=float(np.median([p[1] for p in current]))
        gap=current[0][0]-before[-1][0]
        if gap<=.12 and abs(height-float(np.median([p[1] for p in before])))>=.08:
            front=edge(before,current);back=current[-1][0]+.005
            if front is not None and back>front[0]:
                result.append(TerrainBand(float(now),float(section_y),front[0],back,height,front[1],0.,False))
    return tuple(result)
