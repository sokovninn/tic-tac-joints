"""Draw a stroke file on the calibrated paper.

    python draw_strokes.py strokes/square.json --dry        # plan only, no arm; writes a preview
    python draw_strokes.py strokes/square.json --air 20     # same motion 20 mm above the paper
    python draw_strokes.py strokes/square.json              # draw

The whole joint trajectory is planned and checked before the arm moves. Ctrl-C lifts the pen and returns
the arm to its rest pose. After every pen lift the measured joints must show the pen clear of the paper
before it moves sideways. Commanded and measured joint positions of the whole run, lifts and travel moves
included, are saved next to the preview.
"""

import argparse
import time
from pathlib import Path

import numpy as np

from arm import RATE_HZ, READY_TIP, PenArm, log
from paper import PaperMap, load_strokes, render, resample

OUT = Path(__file__).parent / "runs"
LIFT_MM = 40.0  # commanded pen lift between strokes; at 25 the pen sometimes stayed on the paper
CLEAR_MM = 15.0  # measured pen height above the paper needed before a sideways move
CLEAR_WAIT_S = 2.0  # how long the arm may take to get there after a lift


class PenNotLifted(RuntimeError):
    """The measured joints say the pen is still at or near the paper after a lift."""


class SegmentRunner:
    """Runs planned segments on the arm, records them, and checks that the pen really came up.

    Heights come from the measured joints through the kinematic model, so bending of the marker or its
    mount is not seen.
    """

    def __init__(self, arm: PenArm, paper: PaperMap, lift_mm: float = LIFT_MM):
        self.arm, self.paper = arm, paper
        self.clear_mm = min(CLEAR_MM, lift_mm / 2)
        self.t0 = time.perf_counter()
        self.rows = []  # (time, segment index, kind, commanded joints, measured joints)

    def _measure(self):
        """Measured joints, or NaN if this one read failed: a lost sample must not stop a drawing."""
        try:
            return self.arm.read()
        except ConnectionError:
            return np.full(5, np.nan)

    def _record(self, seg, kind):
        meas = self._measure()
        self.rows.append((time.perf_counter() - self.t0, seg, kind, self.arm.q_cmd.copy(), meas))
        return meas

    def run(self, seg: int, kind: str, waypoints):
        for q in waypoints:
            t0 = time.perf_counter()
            self.arm._send(q)
            self._record(seg, kind)
            time.sleep(max(0.0, 1 / RATE_HZ - (time.perf_counter() - t0)))

    def height_mm(self, q) -> float:
        """Pen tip height above the calibrated paper for joint positions `q`."""
        tip, _ = self.arm.kin.fk(q)
        return float((tip - self.paper.corners[0]) @ self.paper.normal * 1000)

    def wait_clear(self, seg: int):
        """Hold still until the pen is measured clear of the paper. Raises PenNotLifted if it never is."""
        end = time.perf_counter() + CLEAR_WAIT_S
        height = float("nan")
        while True:
            meas = self._record(seg, "check")
            if np.isfinite(meas).all():
                height = self.height_mm(meas)
                if height >= self.clear_mm:
                    return
            if time.perf_counter() > end:
                raise PenNotLifted(
                    f"pen not clear of the paper after a lift: measured height {height:.0f} mm, "
                    f"need {self.clear_mm:.0f} mm"
                )
            time.sleep(1 / RATE_HZ)

    def lift(self):
        """Raise the pen 30 mm from the last command, if that is within reach."""
        tip, _ = self.arm.kin.fk(self.arm.q_cmd)
        wps = self.arm.plan_line(tip, tip + [0, 0, 0.03])
        if wps:
            self.arm.run(wps)

    def save(self, name: str):
        """Write runs/<name>_<time>_track.npz (t, seg, kind, cmd, meas) and log a summary."""
        if not self.rows:
            return None
        t, seg, kind, cmd, meas = (np.array(c) for c in zip(*self.rows))
        OUT.mkdir(exist_ok=True)
        path = OUT / f"{name}_{time.strftime('%H%M%S')}_track.npz"
        np.savez(path, t=t, seg=seg, kind=kind, cmd=cmd, meas=meas)
        good = np.isfinite(meas).all(axis=1)
        err = [np.linalg.norm(self.arm.kin.fk(c)[0] - self.arm.kin.fk(m)[0]) * 1000
               for c, m in zip(cmd[good & (kind == "draw")], meas[good & (kind == "draw")])]
        if err:
            log(f"tip tracking error while drawing (commanded vs measured, by model): "
                f"mean {np.mean(err):.1f} mm, max {np.max(err):.1f} mm")
        lows = [min(self.height_mm(m) for m in meas[good & (seg == s)])
                for s in np.unique(seg[kind == "travel"]) if (good & (seg == s)).any()]
        if len(lows) > 1:  # the first travel starts at the ready pose
            log(f"lowest measured pen height during moves between strokes: {min(lows[1:]):.1f} mm")
        log(f"saved {path}")
        return path


def plan(arm: PenArm, paper: PaperMap, strokes, speed_mm_s, lift_mm, z_mm):
    """List of (kind, joint waypoints) segments, kind in travel/down/draw/up. Raises if out of reach."""
    step = speed_mm_s / RATE_HZ
    travel_step = 2 * step
    q, ok = arm.kin.ik(READY_TIP, arm.tilt, [0.0, 0.0, 30.0, 60.0, 0.0])
    if not ok:
        raise RuntimeError("ready pose out of reach")
    q_ready, tip, segs = q, READY_TIP, []

    def line(kind, target, step_mm):
        nonlocal q, tip
        wps = arm.plan_line(tip, target, step_m=step_mm / 1000, seed=q)
        if wps is None:
            raise RuntimeError(f"out of reach during '{kind}' near drawing point {np.round(target * 1000)} mm (base)")
        segs.append((kind, wps))
        q, tip = wps[-1], np.asarray(target)

    for s in strokes:
        pts = resample(s, step)
        line("travel", paper.to_base(pts[0], z_mm + lift_mm), travel_step)
        line("down", paper.to_base(pts[0], z_mm), step / 2)
        wps = []
        for p in pts[1:]:
            q, ok = arm.kin.ik(paper.to_base(p, z_mm), arm.tilt, q)
            if not ok:
                raise RuntimeError(f"drawing point {np.round(p)} mm is out of reach")
            wps.append(q)
        if wps:
            segs.append(("draw", wps))
        tip = paper.to_base(pts[-1], z_mm)
        line("up", paper.to_base(pts[-1], z_mm + lift_mm), step)
    line("travel", READY_TIP, travel_step)
    return q_ready, segs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("strokes")
    ap.add_argument("--dry", action="store_true", help="plan and preview only; do not connect to the arm")
    ap.add_argument("--air", type=float, default=0.0, help="draw this many mm above the paper")
    ap.add_argument("--z", type=float, default=None, help="pen height above the probed paper in mm (default: pen_z_mm from the calibration; lower presses harder)")
    ap.add_argument("--speed", type=float, default=20.0, help="drawing speed in mm/s")
    ap.add_argument("--lift", type=float, default=LIFT_MM, help="pen lift between strokes in mm")
    args = ap.parse_args()

    strokes = load_strokes(args.strokes)
    paper = PaperMap.load()
    arm = PenArm(tilt_deg=paper.tilt_deg)  # same pen angle as during calibration
    name = Path(args.strokes).stem
    OUT.mkdir(exist_ok=True)

    z = paper.pen_z_mm if args.z is None else args.z
    q_ready, segs = plan(arm, paper, strokes, args.speed, args.lift, z + args.air)
    all_q = np.array([q for _, wps in segs for q in wps])
    jump = np.abs(np.diff(np.vstack([q_ready, all_q]), axis=0)).max()
    # Re-plot what the planned joints draw, mapped back to paper millimetres, as a check on the planner.
    bl, br, _, tl = paper.corners
    ex, ey = (br - bl) / np.dot(br - bl, br - bl), (tl - bl) / np.dot(tl - bl, tl - bl)
    replot = []
    for kind, wps in segs:
        if kind == "draw":
            tips = np.array([arm.kin.fk(q)[0] for q in wps])
            replot.append(np.clip(np.column_stack([(tips - bl) @ ex, (tips - bl) @ ey]) * 100, 0, 100))
    render(strokes, OUT / f"{name}_preview.png", extra=replot)
    log(f"{len(strokes)} strokes, {len(all_q)} waypoints, about {len(all_q) / RATE_HZ:.0f} s; "
        f"largest joint step {jump:.2f} deg per tick; preview {OUT / f'{name}_preview.png'}")
    if jump > 3.0:
        raise SystemExit("joint step too large (IK branch jump); not drawing")
    if args.dry:
        return

    mode = f"{args.air:g} mm ABOVE the paper" if args.air > 0 else "ON the paper"
    input(f"Will draw '{name}' {mode}. Arm resting, cap off? ENTER to start, Ctrl-C to abort ")
    arm.connect()
    runner = SegmentRunner(arm, paper, args.lift)
    try:
        arm.move_joints(q_ready)
        for i, (kind, wps) in enumerate(segs):
            runner.run(i, kind, wps)
            if kind == "up":
                runner.wait_clear(i)
        log("done")
    except KeyboardInterrupt:
        log("interrupted: lifting pen")
        runner.lift()
    except PenNotLifted as e:
        log(f"stopped: {e}")
        runner.lift()
    finally:
        try:
            arm.release()
        finally:
            runner.save(name)


if __name__ == "__main__":
    main()
