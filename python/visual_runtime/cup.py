"""Upright cup localization from the visible RGB-D rim, in odometry coordinates."""
import numpy as np


def rim_center(points, height=.14, *, with_diameter=False):
    points=np.asarray(points,float)
    if len(points)<40 or not np.isfinite(points).all():
        return None
    top=np.percentile(points[:,2],98)
    rim=points[np.abs(points[:,2]-top)<.006,:2]
    if len(rim)<20:
        return None
    origin=rim.mean(axis=0)
    xy=rim-origin
    if np.linalg.eigvalsh(xy.T@xy/len(xy))[0]<(.00005 if with_diameter else .00012):
        return None
    a=np.column_stack((2*xy,np.ones(len(xy))))
    center=origin+np.linalg.lstsq(a,(xy*xy).sum(axis=1),rcond=None)[0][:2]
    radii=np.linalg.norm(rim-center,axis=1)
    if with_diameter:
        # Estimate the outer edge of the annulus, excluding isolated depth outliers.
        radius=float(np.percentile(radii,95))
        if not .028<=radius<=.053 or np.percentile(abs(radii-radius),85)>.008:
            return None
        return np.r_[center,top-height/2],float(np.clip(2*radius,.06,.10))
    if not .042<np.median(radii)<.055 or np.percentile(abs(radii-.0475),85)>.008:
        return None
    return np.r_[center,top-height/2]


def cup_from_depth(rgb,depth,k,pose,detected,*,with_diameter=False):
    r,g,b=np.moveaxis(rgb.astype(float),2,0)
    y,x=np.nonzero((r>80)&(r>1.6*g)&(r>1.6*b)&np.isfinite(depth)&(depth>.08)&(depth<15))
    z=depth[y,x]
    cloud=np.column_stack(((x-k[0,2])*z/k[0,0],(y-k[1,2])*z/k[1,1],z))
    cloud=cloud@pose[:3,:3].T+pose[:3,3]
    return rim_center(cloud[np.linalg.norm(cloud-detected,axis=1)<.16],with_diameter=with_diameter)
