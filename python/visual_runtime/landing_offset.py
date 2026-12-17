"""Measured camera/encoder landing geometry; no action or controller output."""
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class LandingResidual:
    timestamp_s: float
    foot_case_x_m: float
    centre_case_x_m: float
    far_edge_case_x_m: float
    previously_observed_width_m: float
    centre_minus_foot_m: float
    edge_bracket_m: float
    camera_id: int


@dataclass(frozen=True)
class LateralLandingResidual:
    timestamp_s: float
    foot_case_y_m: float
    measured_midline_case_y_m: float
    original_signed_lane_m: float
    desired_minus_foot_m: float
    uncertainty_m: float


def observe_lateral_landing_residual(edges,frame,origin,foot_odom,foot_up,load_N,half_width,side,timestamp):
    from .lateral_terrain import observe_lateral_section
    if side not in [0,1] or not np.isfinite(np.r_[foot_odom,foot_up,load_N,half_width,timestamp]).all():return None
    if foot_up<.99 or load_N<20. or half_width<=0:return None
    foot=(np.asarray(foot_odom)-origin)@frame
    section=observe_lateral_section(edges,frame,origin,float(foot[0]),timestamp,half_width)
    # A clipped station on a different step cannot calibrate this foot.
    if (section is None or abs(section.timestamp_s-timestamp)>1e-5
            or abs(section.reference_case_x_m-foot[0])>1e-5
            or abs(section.height_case_m-foot[2])>.025):return None
    lane=half_width*(1 if side==0 else -1)
    error=section.centre_case_y_m+lane-float(foot[1])
    if abs(error)>half_width:return None
    return LateralLandingResidual(float(timestamp),float(foot[1]),section.centre_case_y_m,lane,error,section.uncertainty_m)


def observe_landing_residual(edges,frame,origin,foot_odom,foot_up,load_N,width_m,timestamp):
    """Use a current far edge and the SAME tread's earlier measured width.

    This does not fill occluded map cells or invent a new terrain boundary.
    A synchronized own-CAD sole is required, flat and actually loaded.
    """
    if not np.isfinite(np.r_[foot_odom,foot_up,load_N,width_m,timestamp]).all():return None
    if foot_up<.99 or load_N<20. or not .23<=width_m<=.4:return None
    foot=(np.asarray(foot_odom)-origin)@frame;candidates=[]
    for edge in edges:
        if abs(edge.timestamp_s-timestamp)>1e-5 or edge.position_bracket_m>.025:continue
        a,b=(np.asarray([edge.endpoint_a_m,edge.endpoint_b_m])-origin)@frame
        if max(abs(a[2]-foot[2]),abs(b[2]-foot[2]))>.025:continue
        if abs(b[1]-a[1])<1e-6 or not min(a[1],b[1])<=foot[1]<=max(a[1],b[1]):continue
        x=float(a[0]+(foot[1]-a[1])*(b[0]-a[0])/(b[1]-a[1]))
        if .07<=x-foot[0]<=.3:candidates.append((edge.position_bracket_m,x,edge.camera_id))
    if not candidates:return None
    bracket,far,camera=min(candidates);centre=far-.5*width_m;residual=centre-float(foot[0])
    if abs(residual)>.08:return None
    return LandingResidual(float(timestamp),float(foot[0]),centre,far,float(width_m),residual,bracket,camera)


def same_foot_lane_bias(samples,index,side,current_midline,half_width):
    """Translate a same-foot touchdown prediction into the current RGB-D frame.

    Samples contain (observed midline, command minus measured sole) in the
    fixed source frame. Accept only the immediately preceding same-foot event.
    A stale or implausible prediction cannot override normal calibration.
    """
    if index<2 or side not in (0,1) or index%2!=side:return None
    prior=samples.get((index-2,side))
    if not prior:return None
    pairs=np.asarray(list(prior.values()),float)
    if pairs.shape!=(len(prior),2) or not np.isfinite(pairs).all():return None
    if not np.isfinite([current_midline,half_width]).all() or half_width<=0:return None
    midline,tracking=np.median(pairs,axis=0)
    delta=float(midline-current_midline)
    bias=float(delta+tracking)
    if max(abs(delta),abs(tracking),abs(bias))>half_width:return None
    return {'prior_event':index-2,'prior_side':side,'samples':len(prior),
            'predicted_midline_m':float(midline),'midline_delta_m':delta,
            'command_minus_sole_m':float(tracking),'bias_m':bias}
