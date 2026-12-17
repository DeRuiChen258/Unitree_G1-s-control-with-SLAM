"""Causal, two-view terrain observation. Historical samples never refresh live rays."""
from collections import deque
from dataclasses import dataclass
import numpy as np


@dataclass
class Keyframe:
    time: float
    seq: int
    pose: np.ndarray
    points: np.ndarray
    quality: float
    colors: np.ndarray | None
    dense: np.ndarray | None
    rgb: np.ndarray | None
    cells: np.ndarray


class TerrainMemory:
    """Select one previous RGB-D geometry frame from a bounded time window.

    cloud is an organized, self-filtered optical depth cloud already in odom.
    The returned rows are x,y,z in odom and original observation time.
    Missing depth and points below the new image are separate from free space.
    """
    def __init__(self,seconds=5.,interval=.32,stride=3):
        if not (0<seconds<=10 and .1<=interval<=seconds and isinstance(stride,int) and stride>0):
            raise ValueError('Invalid memory bounds')
        self.seconds=seconds
        self.interval=interval
        self.stride=stride
        self.frames=deque(maxlen=int(np.ceil(seconds/interval))+1)
        self.last=None
        self.dy,self.dx=np.indices((stride,stride)).reshape(2,-1)

    def update(self,t,seq,map_id,valid,changed,pose,K,depth,cloud,tracked,map_from_odom=None,rgb=None):
        t=float(t)
        pose=np.asarray(pose,float)
        K=np.asarray(K,float)
        h,w=depth.shape
        # Align only the visual history. The estimator and live map retain
        # their own odometry frame and independent measurement gates.
        M=np.eye(4) if map_from_odom is None else np.asarray(map_from_odom,float)
        pose=M@pose
        if not np.isfinite(t) or not np.isfinite(pose).all() or not np.isfinite(K).all():
            self.frames.clear()
            raise ValueError('Nonfinite camera input')
        if self.last is not None:
            ts,s,m,T=self.last
            changed=(changed or t<=ts or seq<=s or map_id!=m or t-ts>.5
                     or np.linalg.norm(pose[:3,3]-T[:3,3])>.35
                     or np.trace(pose[:3,:3].T@T[:3,:3])<2.4)
        self.last=(t,seq,map_id,pose.copy())
        if changed or not valid:
            self.frames.clear()
        while self.frames and t-self.frames[0].time>self.seconds:
            self.frames.popleft()
        p=np.asarray(cloud).reshape(h,w,3)[::self.stride,::self.stride].reshape(-1,3)
        z=depth[::self.stride,::self.stride].ravel()
        keep=np.isfinite(p).all(1)&(z>.08)&(z<4.)
        current=p[keep].astype(np.float32)
        colors=None if rgb is None else rgb[::self.stride,::self.stride,:3].reshape(-1,3)[keep].copy()
        live_points=current
        current=(current@M[:3,:3].T+M[:3,3]).astype(np.float32)
        info=dict(current=len(current),selected=None,age_s=None,holes=0,below_view=0,
                  rejected=0,reset=bool(changed or not valid),window_s=self.seconds)
        best=0.
        winner=None
        history=np.empty((0,3),np.float32)
        source_time=t
        R=pose[:3,:3].astype(np.float32)
        origin=pose[:3,3].astype(np.float32)
        if valid:
            for f in self.frames:
                if not len(f.points):continue
                camera=(f.points-origin)@R
                iz=camera[:,2]
                uv=camera[:,:2]/np.maximum(iz[:,None],.08)
                x=np.rint(uv[:,0]*K[0,0]+K[0,2]).astype(int)
                y=np.rint(uv[:,1]*K[1,1]+K[1,2]).astype(int)
                front=(iz>.08)&(iz<4.)&(x>=0)&(x<w)&(y>=0)
                inside=front&(y<h)
                below=front&(y>=h)&(y<2*h)
                live=np.zeros_like(iz)
                live[inside]=depth[y[inside],x[inside]]
                known=inside&np.isfinite(live)&(live>.08)
                # A nearer surface occludes the old point. A farther surface
                # disproves it, so remove that point for future frames too.
                removed=known&(live>iz+.055)
                info['rejected']+=int(removed.sum())
                # Near-field terrain only. Long background rays through a
                # missing region are particularly ambiguous at stair edges.
                eligible=((inside&~known)|below)&(iz<=2.)
                # For a missing depth measurement with available RGB, require
                # similar appearance. Off-screen evidence remains historical.
                if rgb is not None and f.colors is not None:
                    test=np.flatnonzero(inside&eligible)
                    delta=rgb[y[test],x[test],:3].astype(np.int16)-f.colors[test]
                    eligible[test]=np.max(abs(delta),axis=1,initial=0)<=36
                idx=np.flatnonzero(eligible)
                if len(idx):
                    # Z-buffer repeated projections before scoring coverage.
                    pixels=y[idx]*w+x[idx]
                    order=np.argsort(iz[idx])
                    _,nearest=np.unique(pixels[order],return_index=True)
                    idx=idx[order[nearest]]
                    motion=min(1.,np.linalg.norm(f.pose[:3,3]-origin)/.35+
                               np.linalg.norm(f.pose[:3,:3]-R)/.6)
                    score=len(idx)*f.quality*(1+.20*motion)/(1+.07*(t-f.time))
                    if score>best:
                        winner=f
                        best=score
                        source_time=f.time
                        history=f.points[idx]
                        info.update(selected=int(f.seq),age_s=t-f.time,
                                    holes=int(inside[idx].sum()),below_view=int(below[idx].sum()))
                if removed.any():
                    if f.dense is not None:
                        rows,cols=np.unravel_index(f.cells[removed],depth[::self.stride,::self.stride].shape)
                        f.dense[np.minimum(h-1,rows[:,None]*self.stride+self.dy),
                                np.minimum(w-1,cols[:,None]*self.stride+self.dx)]=np.nan
                    f.cells=f.cells[~removed]
                    f.points=f.points[~removed]
                    if f.colors is not None:f.colors=f.colors[~removed]
            if tracked>=20 and len(current) and (not self.frames or t-self.frames[-1].time>=self.interval-1e-8):
                dense=None
                if self.stride>1:
                    dense=np.array(cloud,dtype=np.float32,copy=True).reshape(h,w,3)
                    dense[~((depth>.08)&(depth<4.))]=np.nan
                    if not np.array_equal(M,np.eye(4)):
                        dense=(dense@M[:3,:3].T+M[:3,3]).astype(np.float32)
                self.frames.append(Keyframe(t,seq,pose.copy(),current.copy(),.5+.5*min(1.,tracked/250.),
                                            colors,dense,None if rgb is None else rgb.copy(),np.flatnonzero(keep)))
        if winner is not None and winner.dense is not None and info['holes']:
            # Reproject original measurements only for the winning keyframe.
            # Do not interpolate across edges, or write through a live obstacle.
            old=winner.dense.reshape(-1,3)
            camera=(old-origin)@R
            ids=np.flatnonzero(np.isfinite(camera).all(1)&(camera[:,2]>.08)&(camera[:,2]<=2.))
            uv=camera[ids,:2]/camera[ids,2,None]
            x,y=np.rint(uv*K.diagonal()[:2]+K[:2,2]).astype(int).T
            ok=(x>=0)&(x<w)&(y>=0)&(y<h)
            ids,x,y=ids[ok],x[ok],y[ok]
            gaps=~(np.isfinite(depth[y,x])&(depth[y,x]>.08))
            ids,x,y=ids[gaps],x[gaps],y[gaps]
            order=np.argsort(camera[ids,2])
            _,nearest=np.unique((y*w+x)[order],return_index=True)
            choice=order[nearest]
            if rgb is not None and winner.rgb is not None:
                diff=rgb[y[choice],x[choice],:3].astype(np.int16)-winner.rgb.reshape(-1,3)[ids[choice]]
                choice=choice[np.max(abs(diff),axis=1,initial=0)<=36]
            local=(history-origin)@R
            offscreen=np.rint(local[:,1]/local[:,2]*K[1,1]+K[1,2])>=h
            history=np.vstack((history[offscreen],old[ids[choice]]))
            info['holes']=len(choice)
        info['cached']=len(self.frames)
        out=np.empty((len(current)+len(history),4),float)
        out[:len(current),:3]=live_points
        out[:len(current),3]=t
        out[len(current):,:3]=(history-M[:3,3])@M[:3,:3]
        out[len(current):,3]=source_time
        return out,info
