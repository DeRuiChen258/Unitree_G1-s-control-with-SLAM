"""Wrist and finger references for a measured upright cup, in its approach frame."""
import numpy as np
from .inspire_wrap import solve


def ramp(t, start, duration):
    s = min(1.,max(0.,(t-start)/duration))
    return s*s*(3.-2*s)


class InspireGrip:
    """Pure references. Touch inputs are four proximal/distal sensor pairs."""
    def __init__(self, diameter, finger_names, left_weight, *, trim_xy=(.002,.002),
                 thumb=.06, curl=.06, inner=.06, force=None, gain=.1,
                 left_x=None, left_y=None, support=.058):
        pose = solve(diameter)
        if not pose['geometry_ok']:
            raise ValueError('No collision-free candidate')
        self.right = np.r_[-np.array(pose['center_xy_m']),.011]
        self.right[:2] -= trim_xy
        if left_x is None:
            left_x = .23*diameter
        if left_y is None:
            left_y = .158+diameter/2
        self.left = np.array([left_x,.36,-.008])
        self.left_y = left_y
        self.support = support
        self.offset = np.array([-.065,-.06,0.])
        self.angles = pose['angles_rad']
        self.targets = np.array([self.angles[name] for name in finger_names])
        self.squeeze = np.array([0.,thumb,curl,inner,inner,curl])
        # Cap the inverse-radius preload to avoid overloading narrow cups.
        self.force = min(2., .08/(diameter/2)) if force is None else force
        self.gain = gain
        self.left_weight = left_weight
        self.trim = self.sensed = 0.
        self.corrections = np.zeros(4)
        self.pads = np.zeros(4)

    def update(self,t,dt,touch,left_effort):
        if not 0 < dt <= .01 or not np.isfinite(np.r_[touch,left_effort]).all():
            raise ValueError('Invalid grip feedback')
        z = .13*ramp(t,2.65,1.)
        right = self.right + self.offset*(1.-ramp(t,.1,.75)) + [0,0,z]
        fingers = self.targets.copy()
        fingers[2:] *= ramp(t,.51,1.40)
        fingers += ramp(t,1.91,.5)*self.squeeze
        if t>1.91:
            self.pads += dt/(.019+dt)*(touch.reshape(4,2).sum(1)-self.pads)
            self.corrections += dt*np.clip(self.gain*(self.force-self.pads),-.15,.15)
            self.corrections = np.clip(self.corrections,-.12,.38)
            fingers[2:] += self.corrections
        if t>4.95:
            self.sensed += dt/(.047/3+dt)*(left_effort-self.left_weight-self.sensed)
            self.trim += dt*np.clip(.008*(1.65-self.sensed),-.04,.04)
            self.trim = np.clip(self.trim,-.02,.025)
        left = self.left+[0,(self.left_y-.36)*ramp(t,3.75,1.1),self.support*ramp(t,4.95,.7)+self.trim]
        return right, fingers, left
