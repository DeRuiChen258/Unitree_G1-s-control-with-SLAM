"""Simulator-only head RGB signal interruption. No event flag or schedule reaches the actor."""
import hashlib
import json
import numpy as np


class ColorInterruption:
    def __init__(self, directory, start_s=16., duration_s=.64):
        if not np.isfinite([start_s, duration_s]).all() or start_s <= 0 or duration_s <= 0:
            raise ValueError('Invalid color interruption interval')
        self.start = start_s
        self.end = start_s + duration_s
        self.path = directory/'head_rgb_interruption.jsonl'
        if self.path.exists():
            raise FileExistsError(self.path)

    def apply(self, packet):
        # Preserve the raw camera recording and depth. Only the front-end RGB input changes.
        t = packet['timestamp']
        if self.start <= t < self.end:
            original = packet['rgb']
            packet['rgb'] = np.zeros_like(original)
            event = dict(sequence=packet['sequence'], timestamp=t, start_s=self.start, end_s=self.end,
                         raw_sha256=hashlib.sha256(original.tobytes()).hexdigest(),
                         delivered_sha256=hashlib.sha256(packet['rgb'].tobytes()).hexdigest())
            with self.path.open('a') as f:
                f.write(json.dumps(event)+'\n')

