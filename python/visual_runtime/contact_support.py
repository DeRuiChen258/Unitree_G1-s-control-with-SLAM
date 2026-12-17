"""Select contact features using observed terrain and own estimated CAD only."""
import numpy as np


def observed_support_mask(points, terrain, now, previous=0):
    points=np.asarray(points);scores=np.full(len(points),np.inf)
    for i,p in enumerate(points):
        cell=terrain.surface(float(p[0]),float(p[1]),now)
        if cell.valid and cell.roughness<.025:scores[i]=abs(float(p[2])-float(cell.height))
    best=float(scores.min(initial=np.inf))
    if best>.035:return 0,{"reason":"no_near_observed_support","minimum_gap_m":best if np.isfinite(best) else None}
    possible=np.flatnonzero(scores<=best+.003)
    lowest=np.flatnonzero(points[:,2]<=points[:,2].min()+.00075)
    minimum_low=float(scores[lowest].min(initial=np.inf))
    multiple_levels=np.ptp(points[possible,2])>.025
    if not multiple_levels and minimum_low<=best+.02:
        return 0,{"reason":"gravity_lowest_patch_consistent"}
    prior=[i for i in range(len(points)) if previous&(1<<i)]
    if prior and all(scores[i]<=best+.004 for i in prior):possible=np.array(prior)
    mask=sum(1<<int(i) for i in possible)
    return mask,{"reason":"observed_multilevel_support","mask":mask,"minimum_gap_m":best,
                 "selected_world_points":points[possible].tolist()}
