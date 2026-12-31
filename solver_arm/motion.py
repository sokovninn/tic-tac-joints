"""Draw strokes with live correction from the measured joint positions.

Why: measured on 29 Dec 2026, the pen lagged 6-12 mm behind its command while dragging on the paper, and on
every lift it stayed down for the first 10-30 mm of commanded lift while sliding toward the base, which
drew a tail on the end of each line. Both show in the measured joints.

What this does differently from draw_strokes.plan + SegmentRunner:
- Sideways (x, y): every tick the measured pen position is compared with where it should be and the
  command is shifted to close the gap. On top of that, a fixed outward shift is added as the pen is
  lifted, because the slide toward the base during a lift repeated in every recorded stroke and the live
  correction alone reacts too late.
- Speed: strokes and travel moves start and end gently instead of at full speed.
- Up and down: heights stay commanded (the arm is soft and the paper stops the pen), but a lift starts
  with a quick hop, ends as soon as the pen is measured clear of where it was drawing, and a descent is
  fast until the measured height is close to the paper.

Heights are millimetres above the calibrated paper plane, by the kinematic model. The pen on the paper
measures a few millimetres BELOW zero, so "clear" is judged against the height measured while drawing.
Every tick is recorded and saved to runs/<name>_<time>_track.npz (t, seg, kind, cmd, meas).
"""

import time
from pathlib import Path

import numpy as np

from arm import RATE_HZ, PenArm, log
from paper import PaperMap

OUT = Path(__file__).parent / "runs"
DRAW_MM_S = 30.0
TRAVEL_MM_S = 140.0
RAMP_TICKS = 6  # ticks to reach drawing speed, and to slow down at the end of a stroke
HOP_MM, HOP_TICKS = 12.0, 3  # quick first part of a lift
LIFT_MM_S = 45.0
FAST_DOWN_MM_S, SLOW_DOWN_MM_S = 70.0, 20.0
SLOW_BELOW_MM = 8.0  # measured height above the paper at which a descent slows down
CLEAR_MM = 14.0  # measured rise above the drawing height that counts as off the paper. The arm flexes: on 30 Dec
# 2026, with 5 here, moves measured 5.5-6.1 mm up still left faint lines; those above 7.5 mm did not.
MAX_LIFT_MM = 80.0  # commanded lift at which the pen is declared stuck
GAIN_DRAW, GAIN_LIFT = 0.10, 0.15  # share of the sideways error corrected per tick
MAX_SHIFT_MM = 35.0
# Outward (away from the base) shift added as the pen rises, to cancel the slide toward the base.
# From tails_test_195003: the correction settled 10-13 mm further out after a lift than on the paper.
OUT_PER_MM, OUT_MAX_MM = 0.5, 11.0
SETTLE_TICKS, SETTLE_MM = 8, 1.0  # hover just above the paper until the pen is this close to the start point
MAX_JOINT_STEP_DEG = 8.0
TRAVEL_H_MM = 35.0  # highest commanded height for moves between strokes


class PenNotLifted(RuntimeError):
    """The measured joints say the pen is still at the paper after the largest allowed lift."""


def eased(n: int) -> np.ndarray:
    """Fractions 0..1 for n ticks of a move that starts and ends at rest (smooth S-curve)."""
    u = np.arange(1, n + 1) / n
    return u * u * (3 - 2 * u)


class Tracker:
    def __init__(self, arm: PenArm, paper: PaperMap, realtime: bool = True):
        self.arm, self.paper, self.realtime = arm, paper, realtime
        self.shift = np.zeros(2)  # live sideways correction added to the command, metres
        self.xy = None  # current target in drawing millimetres
        self.h = None  # current commanded height above the paper plane, mm
        self.paper_level = -5.0  # measured height while drawing, mm (updated after every stroke)
        self.xy_error_mm = 0.0
        self.seg = 0
        self.t0 = time.perf_counter()
        self.rows = []

    # -- one control tick -------------------------------------------------------------------------
    def height_mm(self, q) -> float:
        tip, _ = self.arm.kin.fk(q)
        return float((tip - self.paper.corners[0]) @ self.paper.normal * 1000)

    def _outward(self, target) -> np.ndarray:
        """Fixed shift away from the base that grows with the commanded height above the drawing height."""
        rise = max(0.0, self.h - self.paper.pen_z_mm)
        r = target[:2] / max(np.linalg.norm(target[:2]), 1e-6)
        return r * min(OUT_MAX_MM, OUT_PER_MM * rise) / 1000

    def tick(self, kind: str, gain: float) -> float:
        """Send the command for the current target, read back, update the correction. Returns the
        measured height in mm (NaN if the read failed)."""
        t0 = time.perf_counter()
        target = self.paper.to_base(self.xy, self.h)
        fixed = self._outward(target)
        scale, ok = 1.0, False
        while not ok:  # near the edge of reach: use as much of the correction as fits
            q, ok = self.arm.kin.ik(target + [*(fixed + self.shift) * scale, 0.0], self.arm.tilt, self.arm.q_cmd)
            if not ok:
                if scale < 0.1:
                    raise RuntimeError(f"drawing point {np.round(self.xy)} mm is out of reach")
                scale = scale / 2 if scale > 0.13 else 0.0
        step = float(np.abs(np.asarray(q) - self.arm.q_cmd).max())
        if step > MAX_JOINT_STEP_DEG:
            raise RuntimeError(f"refusing a {step:.0f} degree joint jump in one tick near {np.round(self.xy)} mm")
        self.arm._send(q)
        try:
            meas = self.arm.read()
        except ConnectionError:
            meas = np.full(5, np.nan)
        height = float("nan")
        if np.isfinite(meas).all():
            tip, _ = self.arm.kin.fk(meas)
            err = target[:2] - tip[:2]
            self.xy_error_mm = float(np.linalg.norm(err) * 1000)
            if scale == 1.0:  # do not wind the correction up against the edge of reach
                self.shift += gain * err
                n = np.linalg.norm(self.shift)
                if n > MAX_SHIFT_MM / 1000:
                    self.shift *= MAX_SHIFT_MM / 1000 / n
            height = float((tip - self.paper.corners[0]) @ self.paper.normal * 1000)
        self.rows.append((time.perf_counter() - self.t0, self.seg, kind, np.array(q), meas))
        if self.realtime:
            time.sleep(max(0.0, 1 / RATE_HZ - (time.perf_counter() - t0)))
        return height

    # -- moves ------------------------------------------------------------------------------------
    def start_at_ready(self, ready_tip_m):
        """Call once the arm is at the ready pose: sets the current target from where it is."""
        bl, br, _, tl = self.paper.corners
        ex, ey = (br - bl) / np.dot(br - bl, br - bl), (tl - bl) / np.dot(tl - bl, tl - bl)
        d = np.asarray(ready_tip_m) - bl
        u, v = d @ ex, d @ ey
        s = self.paper.stretch
        self.xy = np.array([(0.5 + (u - 0.5) / s) * 100, (0.5 + (v - 0.5) / s) * 100])
        self.h = float(d @ self.paper.normal * 1000)
        self.shift[:] = 0

    def _line(self, kind, xy_to, h_to, speed, gain, stop=None, guard=False, until=None):
        """Eased straight move. `until(measured_height)` may end it early. False if stopped."""
        xy0, h0 = self.xy.copy(), self.h
        dist = max(np.linalg.norm(np.asarray(xy_to) - xy0) * self.paper.stretch, abs(h_to - h0))
        n = max(2, int(np.ceil(1.4 * dist / (speed / RATE_HZ))))  # 1.4: the S-curve peaks above its mean speed
        extra = 0.0
        for f in eased(n):
            if stop and stop():
                return False
            self.xy = xy0 + (np.asarray(xy_to) - xy0) * f
            self.h = h0 + (h_to - h0) * f + extra
            height = self.tick(kind, gain)
            if guard and height < self.paper_level + CLEAR_MM and self.h < MAX_LIFT_MM:
                extra += 1.0  # sagging toward the paper on the way: climb
            if until and until(height):
                break
        self.seg += 1
        return True

    def lift(self):
        """Raise the pen until it is measured clear of the drawing height, holding its sideways position."""
        top = self.paper.pen_z_mm + MAX_LIFT_MM
        clear, n, height = 0, 0, float("nan")
        try:
            while clear < 2:
                n += 1
                self.h += HOP_MM / HOP_TICKS if n <= HOP_TICKS else LIFT_MM_S / RATE_HZ
                height = self.tick("up", GAIN_LIFT)
                if np.isfinite(height):  # a lost reading neither counts nor resets the count
                    clear = clear + 1 if height >= self.paper_level + CLEAR_MM else 0
                if self.h > top:
                    raise PenNotLifted(f"pen measured {height:.0f} mm above the paper plane after a {MAX_LIFT_MM:.0f} mm lift")
        except RuntimeError as e:
            if isinstance(e, PenNotLifted):
                raise
            raise PenNotLifted(f"could not lift the pen: {e}") from e
        self.seg += 1

    def stroke(self, points_mm, stop=None) -> bool:
        """Travel to the start of the stroke, pen down, draw, pen up. False if stopped (pen lifted)."""
        z = self.paper.pen_z_mm
        pts = np.asarray(points_mm, float)
        # Coming from the high ready pose, sink to travel height on the way: the far corners of the
        # drawing area are out of reach that high up.
        if not self._line("travel", pts[0], min(self.h, z + TRAVEL_H_MM), TRAVEL_MM_S, GAIN_DRAW, stop, guard=True):
            return False
        near = self.paper_level + SLOW_BELOW_MM
        if not self._line("down", pts[0], z + 2.0, FAST_DOWN_MM_S, GAIN_DRAW, stop, until=lambda height: height <= near):
            self.lift()
            return False
        for _ in range(SETTLE_TICKS):  # still in the air: let the correction bring the pen over the start point
            self.tick("down", GAIN_LIFT)
            if self.xy_error_mm < SETTLE_MM:
                break
        self._line("down", pts[0], z, SLOW_DOWN_MM_S, GAIN_DRAW)
        # Distance along the stroke for every tick: speed ramps up, holds, ramps down.
        along = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))])
        step = DRAW_MM_S / RATE_HZ / self.paper.stretch  # drawing mm per tick at full speed
        r = max(1, min(RAMP_TICKS, int(along[-1] / step / 2)))
        up = step * np.arange(1, r + 1) / (r + 1)
        cruise = max(0, int(round((along[-1] - 2 * up.sum()) / step)))
        speeds = np.concatenate([up, np.full(cruise, step), up[::-1]])
        dist = np.cumsum(speeds) * along[-1] / speeds.sum()
        heights, stopped = [], False
        for d in dist:
            if stop and stop():
                stopped = True
                break
            self.xy = np.array([np.interp(d, along, pts[:, 0]), np.interp(d, along, pts[:, 1])])
            heights.append(self.tick("draw", GAIN_DRAW))
        self.seg += 1
        tail = [x for x in heights[-5:] if np.isfinite(x)]
        if tail:
            self.paper_level = float(np.median(tail))
        self.lift()
        return not stopped

    def draw(self, strokes, stop=None) -> bool:
        for s in strokes:
            if not self.stroke(s, stop):
                return False
        return True

    def save(self, name: str):
        if not self.rows:
            return None
        t, seg, kind, cmd, meas = (np.array(c) for c in zip(*self.rows))
        OUT.mkdir(exist_ok=True)
        path = OUT / f"{name}_{time.strftime('%H%M%S')}_track.npz"
        np.savez(path, t=t, seg=seg, kind=kind, cmd=cmd, meas=meas)
        log(f"saved {path}")
        return path
