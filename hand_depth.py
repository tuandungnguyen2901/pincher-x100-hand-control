"""Monocular hand depth from MediaPipe Hands landmarks (apparent hand size).

depth01: 0 = hand far from camera (arm retracted), 1 = hand close (arm extended).

Cue: palm segments (wrist-index MCP, wrist-middle MCP, wrist-pinky MCP, index MCP-pinky MCP),
each measured in pixels with a 3D-ish norm (MediaPipe z, which shares x's scale, is added),
then the MAX over segments is used: whichever segment is not foreshortened by hand rotation
dominates, so the value is nearly invariant to in-plane rotation, and mostly to pitch/yaw.
Finger tips are not used, so open/closed fist barely matters.
Pixel size s ~ 1/distance, so we interpolate in 1/s (linear in metres, matches hand motion).
Pure python/math: no numpy/mediapipe import needed.
"""
import math
import time

SEGMENTS = ((0, 9), (0, 5), (0, 17), (5, 17))
Z_WEIGHT = 0.5      # z is a weak, non-metric cue: down-weight it


def hand_size_px(lm, w, h, z_weight=Z_WEIGHT):
    """lm: sequence of 21 objects with .x .y .z (normalised). Returns palm size in pixels."""
    best = 0.0
    for a, b in SEGMENTS:
        dx = (lm[a].x - lm[b].x) * w
        dy = (lm[a].y - lm[b].y) * h
        dz = (lm[a].z - lm[b].z) * w * z_weight
        best = max(best, math.sqrt(dx * dx + dy * dy + dz * dz))
    return best


class OneEuro:
    def __init__(self, min_cutoff=1.0, beta=0.05, d_cutoff=1.0):
        self.min_cutoff, self.beta, self.d_cutoff = min_cutoff, beta, d_cutoff
        self.x = self.dx = self.t = None

    @staticmethod
    def _alpha(cutoff, dt):
        tau = 1.0 / (2 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def __call__(self, x, t):
        if self.x is None:
            self.x, self.dx, self.t = x, 0.0, t
            return x
        dt = max(t - self.t, 1e-3)
        dx = (x - self.x) / dt
        self.dx += self._alpha(self.d_cutoff, dt) * (dx - self.dx)
        cutoff = self.min_cutoff + self.beta * abs(self.dx)
        self.x += self._alpha(cutoff, dt) * (x - self.x)
        self.t = t
        return self.x

    def reset(self):
        self.x = self.dx = self.t = None


class HandDepth:
    """Stable depth estimator.

    est = HandDepth()                      # defaults: far~1.1 m, near~0.28 m (assumption, see below)
    d = est.update(landmarks, w, h)        # smoothed 0..1, or None if no hand
    est.calibrate_begin('near'); feed update() for ~2 s; est.calibrate_end()   # likewise 'far'
    Defaults: size as a fraction of image width; 0.07 (far, ~1.1 m) and 0.28 (near), assuming ~65 deg hfov.
    """

    def __init__(self, size_far=0.07, size_near=0.28, deadzone=0.03, edge=0.04):
        self.size_far, self.size_near = size_far, size_near  # fractions of image width
        self.deadzone = deadzone    # output hysteresis: ignore changes smaller than this
        self.edge = edge            # inputs within this of 0/1 snap to the end (reach limits easy to hit)
        self._f = OneEuro(min_cutoff=0.8, beta=0.5)
        self._out = None
        self._cal = None            # (which, [samples])
        self.last_size = None       # smoothed size (frac of width)

    def reset(self):
        """Call when the hand is lost, so smoothing restarts on re-entry."""
        self._f.reset(); self._out = None

    def raw_size(self, lm, w, h):
        return hand_size_px(lm, w, h) / float(w)

    def calibrate_begin(self, which):
        assert which in ('near', 'far')
        self._cal = (which, [])

    def calibrate_end(self):
        """Median of collected samples becomes size_near / size_far. Returns the value or None."""
        if not self._cal or len(self._cal[1]) < 5:
            self._cal = None
            return None
        which, s = self._cal; self._cal = None
        s = sorted(s); v = s[len(s) // 2]
        if which == 'near': self.size_near = v
        else: self.size_far = v
        if self.size_near < self.size_far * 1.15:   # degenerate: keep a usable span
            if which == 'near': self.size_near = self.size_far * 1.15
            else: self.size_far = self.size_near / 1.15
        self._out = None
        return v

    def update(self, lm, w, h, t=None):
        if lm is None:
            self.reset(); return None
        t = time.time() if t is None else t
        s = self.raw_size(lm, w, h)
        if s <= 1e-6:
            return self._out
        if self._cal:
            self._cal[1].append(s)
        # smooth in log space (size ratio is the natural scale)
        s_f = math.exp(self._f(math.log(s), t))
        self.last_size = s_f
        return self._map(s_f)

    def _map(self, s):
        u, uf, un = 1.0 / s, 1.0 / self.size_far, 1.0 / self.size_near
        d = (uf - u) / (uf - un)
        d = max(0.0, min(1.0, d))
        if d < self.edge: d = 0.0
        elif d > 1 - self.edge: d = 1.0
        if self._out is None or abs(d - self._out) > self.deadzone or d in (0.0, 1.0):
            self._out = d
        return self._out


def depth01_to_reach_x(depth01, x_min=0.10, x_max=0.22):
    """Forward reach (m) for set_ee_pose_components(x=...). 0 -> x_min (retracted), 1 -> x_max."""
    d = max(0.0, min(1.0, float(depth01)))
    return x_min + d * (x_max - x_min)


def parse_line(line):
    """Backward-compatible parser for tracker lines 'x y open' or 'x y open depth'.
    Returns (x, y, open, depth_or_None) or None for 'none'/garbage."""
    v = line.split()
    if len(v) not in (3, 4):
        return None
    try:
        f = [float(a) for a in v]
    except ValueError:
        return None
    return (f[0], f[1], f[2], f[3] if len(f) == 4 else None)
