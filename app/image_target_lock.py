"""Associate image regions across frames without scene coordinates or truth IDs."""
import math
import threading


class ImageTargetLock:
    def __init__(self, max_jump=.45, misses_before_release=3):
        self.max_jump, self.misses_before_release = max_jump, misses_before_release
        self.lock = threading.Lock()
        self.target = None
        self.misses = 0

    def reset(self):
        with self.lock:
            self.target = None
            self.misses = 0

    def select(self, candidates, usable=True):
        with self.lock:
            if not usable:
                return None
            selected = None
            if self.target:
                near = [c for c in candidates if math.hypot(c['x']-self.target['x'],c['y']-self.target['y']) <= self.max_jump
                        and .15 <= c['area']/self.target['area'] <= 6.]
                if near:
                    selected = min(near,key=lambda c: math.hypot(c['x']-self.target['x'],c['y']-self.target['y']))
                else:
                    self.misses += 1
                    if self.misses < self.misses_before_release:
                        return None
                    self.target = None
            if selected is None and candidates:
                selected = max(candidates,key=lambda c:c['area'])
            if selected:
                self.target = dict(selected)
                self.misses = 0
            return selected
