"""Measured lateral terrain reference; no pose, skill or action-clock output."""
from dataclasses import asdict,dataclass
import numpy as np
from .terrain_geometry import extract_depth_edges


def extract_lateral_edges(points,width,height,transform,timestamp,camera_id):
    """Use column silhouettes, preserving invalid pixels and metric geometry."""
    organized=np.asarray(points).reshape(height,width,3)
    transposed=np.ascontiguousarray(organized.transpose(1,0,2).reshape(-1,3),np.float32)
    return extract_depth_edges(transposed,height,width,transform,timestamp,camera_id)


@dataclass(frozen=True)
class LateralSection:
    timestamp_s: float
    reference_case_x_m: float
    measured_x_interval_m: tuple
    height_case_m: float
    left_case_y_m: float
    right_case_y_m: float
    centre_case_y_m: float
    width_m: float
    uncertainty_m: float
    camera_id: int
    support_pixels: int

    def record(self):return asdict(self)


def observe_lateral_section(edges,frame,origin,desired_x,now,half_width):
    """Find a current, actually measured cross-section of a straight stair.

    Reference x is INSIDE both observed line segments. The resulting lateral
    reference supplies a numeric lane origin; it neither fills unknown cells
    nor claims that unobserved future side boundaries have been measured.
    The destination still requires the existing full footprint validation.
    """
    lines=[]
    for edge in edges:
        if not 0<=now-edge.timestamp_s<.5 or edge.position_bracket_m>.025 or edge.support_pixels<16:continue
        a,b=(np.asarray([edge.endpoint_a_m,edge.endpoint_b_m])-origin)@frame
        if a[0]>b[0]:a,b=b,a
        if b[0]-a[0]<.12 or abs((b[1]-a[1])/(b[0]-a[0]))>.1:continue
        if min(a[2],b[2])<.08 or abs(a[2]-b[2])>.015:continue
        if .5*(a[2]+b[2])+origin[2]-edge.lower_height_m<.08:continue
        lines.append((a,b,edge))
    pairs=[]
    for i,(a,b,e) in enumerate(lines):
        for c,d,f in lines[i+1:]:
            if e.camera_id!=f.camera_id or abs(e.timestamp_s-f.timestamp_s)>1e-5:continue
            if abs(.5*(a[2]+b[2]-c[2]-d[2]))>.015:continue
            lo=max(a[0],c[0]);hi=min(b[0],d[0])
            if hi-lo<.12:continue
            x=float(np.clip(desired_x,lo,hi))
            slopes=[(b[1]-a[1])/(b[0]-a[0]),(d[1]-c[1])/(d[0]-c[0])]
            if abs(slopes[0]-slopes[1])>.04:continue
            ys=sorted([a[1]+slopes[0]*(x-a[0]),c[1]+slopes[1]*(x-c[0])])
            width=float(ys[1]-ys[0]);centre=float(.5*sum(ys))
            # The measured corridor must contain both original source lanes.
            if not ys[0]<-half_width<half_width<ys[1] or width<4*half_width:continue
            section=LateralSection(e.timestamp_s,x,(float(lo),float(hi)),float(.25*(a[2]+b[2]+c[2]+d[2])),
                float(ys[1]),float(ys[0]),centre,width,float(.25*(e.position_bracket_m+f.position_bracket_m)),
                e.camera_id,e.support_pixels+f.support_pixels)
            pairs.append((abs(x-desired_x),section.uncertainty_m,-section.support_pixels,section))
    if not pairs:return None
    pairs.sort(key=lambda p:p[:3]);best=pairs[0][3]
    # Conflicting cross-sections at the same measured station remain unknown.
    for distance,_,_,other in pairs[1:]:
        if distance>pairs[0][0]+.02:continue
        if abs(other.centre_case_y_m-best.centre_case_y_m)>max(.015,other.uncertainty_m+best.uncertainty_m):return None
    return best
