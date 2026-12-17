"""Two measured entrance treads for the original straight stair case."""
from collections import deque
import numpy as np


class FrameRelease:
    """Release completed RGB-D snapshots at a common acquisition-time offset.

    Never wait for an unfinished worker. A late frame cannot replace a newer one.
    This does not change the source gait clock or simulation timestep.
    """
    def __init__(self,delay=.105):
        self.delay=delay
        self.pending=deque()
        self.newest=0.

    def poll(self,frame,now):
        if frame is not None:
            ts=frame['timestamp']
            if not np.isfinite(ts) or ts>now:raise ValueError('Invalid camera timestamp')
            if ts>self.newest:
                self.pending.append(frame)
                self.newest=ts
        ready=None
        while self.pending and self.pending[0]['timestamp']+self.delay<=now+1.e-9:
            ready=self.pending.popleft()
        return ready if ready is not None and now-ready['timestamp']<.5 else None


def entrance_indices(decisions):
    """Locate consecutive descending treads by the observed surface transitions."""
    for i,d in enumerate(decisions):
        if (d.get('observed_tread') or {}).get('source_descending_transition'):
            return i,i+1
    return None


def repeat_position(decisions,goals,index,side,gait):
    pair=entrance_indices(decisions)
    if pair is None or index<=pair[1]:return None
    first,second=pair
    a,b=[decisions[i]['observed_tread'] for i in pair]
    if not b.get('source_descending_transition') or side!=index%2:
        raise ValueError('Expected consecutive alternating descent')
    stride=float(gait.forward_stride)
    widths=[t['back_case_x_m']-t['front_case_x_m'] for t in (a,b)]
    if not all(np.isfinite(w) and abs(w-stride)<=.025 for w in widths):
        raise ValueError('Observed treads incompatible with the original regular stair stride')
    drop=float(a['observed_height_case_m']-b['observed_height_case_m'])
    if not np.isfinite(drop) or drop<=.08:raise ValueError('Missing measured descent height')
    n=index-second
    # Anchor once. Never multiply a tracking bias by the number of treads.
    x,_,z=goals[second]
    lane=gait.cfg['half_width_m']*(1 if side==0 else -1)
    return np.array([x+n*stride,lane,z-n*drop]),dict(anchor_event=second,
        stride_m=stride,measured_drop_m=drop,repetitions=n,visual_correction=False)


def observed_return_plane(bands,stride,step_height):
    """A measured long plane adjoining a measured final-height tread."""
    return next((b for b in bands if not b.back_is_boundary and abs(b.height_m)<.08
        and b.back_x_m-b.front_x_m>=stride
        and any(u.back_is_boundary and abs(u.back_x_m-b.front_x_m)<.04
            and abs(u.height_m-b.height_m-step_height)<.025 for u in bands)),None)
