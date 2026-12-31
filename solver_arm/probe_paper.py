"""Find the paper automatically: the pen is lowered at four corners until it touches, no key presses.

    python probe_paper.py [--tilt 40] [--sim]

At each corner of a 100 x 100 mm square in the arm's comfortable zone the pen comes down at a few
millimetres per second. In the air the load on the wrist and elbow motors is steady; once the tip
presses on the paper it falls. The command height where that starts is the paper height at that corner. The result is written to paper_calibration.json, the same file calibrate_paper.py writes,
and each probe leaves a dot on the paper.

Before running: paper in place (30 to 40 cm in front of the base), arm resting, marker cap off, a hand
near the power supply. Ctrl-C lifts the pen and returns the arm to rest.
"""

import argparse
import json
import time
from collections import deque
from pathlib import Path

import numpy as np

from arm import RATE_HZ, PenArm, log
from calibrate_paper import SUGGESTED
from paper import CALIB_FILE, CORNER_NAMES, PaperMap

HOVER_Z = 0.06  # commanded start height of each probe, metres in the base frame
FLOOR_Z = -0.06  # give up below this: no paper found
DESCENT_MM_S = 6.0
BASE_FROM_MM, BASE_TO_MM = 15.0, 30.0  # free-air load is taken over this stretch of the descent
SMOOTH_TICKS = 15
DROP = 30.0  # contact: the smoothed load is this far under its free-air value (raw motor units)
BACK_MM = 5.0  # the saved height is this far above where the drop is detected (it starts ~8 mm earlier)
LOAD_JOINTS = ["wrist_flex", "elbow_flex"]
RUNS = Path(__file__).parent / "runs"


def arm_load(arm: PenArm) -> float:
    """Sum of the wrist-flex and elbow motor loads, raw units."""
    v = arm.robot.bus.sync_read("Present_Load", LOAD_JOINTS, normalize=False)
    return float(sum(v.values()))


def probe_down(arm: PenArm, xy, load=None, trace=None):
    """Lower the pen at `xy` from HOVER_Z until contact. Returns the paper height as a commanded z (metres).

    Position does not show contact on this arm: after the tip touches, the joints keep following the
    command for centimetres. Motor load does: in the air the wrist-flex plus elbow load is steady (about
    45 units), and from contact on it falls by about 6 units per millimetre (measured 29 Dec 2026).
    `load` returns that load (the real arm by default; a stand-in for simulation).
    The pen must already be hovering at (x, y, HOVER_Z). It is left where contact was detected.
    """
    load = load or (lambda: arm_load(arm))
    x, y = xy
    q = arm.q_cmd.copy()
    z = HOVER_Z
    time.sleep(1.0)  # let the arm and the loads settle at the hover point
    recent = deque(maxlen=SMOOTH_TICKS)
    free = []
    base = None
    under = 0
    try:
        while z > FLOOR_Z:
            t0 = time.perf_counter()
            z -= DESCENT_MM_S / 1000 / RATE_HZ
            q, ok = arm.kin.ik([x, y, z], arm.tilt, q)
            if not ok:
                raise RuntimeError(f"out of reach while probing at height {z * 1000:.0f} mm")
            arm._send(q)
            recent.append(load())
            smooth = float(np.median(recent))
            gone = (HOVER_Z - z) * 1000
            if BASE_FROM_MM <= gone < BASE_TO_MM:
                free.append(recent[-1])
            elif gone >= BASE_TO_MM and base is None:
                base = float(np.median(free))
            if trace is not None:
                trace.append((z * 1000, recent[-1], smooth, base if base is not None else np.nan))
            if base is not None:
                under = under + 1 if smooth < base - DROP else 0
                if under >= 3:
                    return z + BACK_MM / 1000
            time.sleep(max(0.0, 1 / RATE_HZ - (time.perf_counter() - t0)))
        raise RuntimeError(f"no contact down to {FLOOR_Z * 1000:.0f} mm: is the paper under the pen?")
    finally:
        arm.tip_cmd = np.array([x, y, z])


def simulated_load(arm: PenArm, surface_z: float, noise=12.0):
    """Stand-in for the motor load: steady in the air, falling 6 units per mm once the command is below
    `surface_z`."""
    rng = np.random.default_rng(0)

    def load():
        z = arm.kin.fk(arm.q_cmd)[0][2]
        return 45.0 + rng.normal(0, noise) - 6.0 * max(0.0, (surface_z - z) * 1000)

    return load


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tilt", type=float, default=None, help="pen angle from vertical in degrees (default 40)")
    ap.add_argument("--sim", action="store_true", help="no arm: test the detection on a simulated table")
    args = ap.parse_args()

    arm = PenArm(tilt_deg=args.tilt)
    RUNS.mkdir(exist_ok=True)
    traces = {}
    corners = []

    if args.sim:
        from arm import READY_SEED, READY_TIP

        arm.q_cmd, _ = arm.kin.ik(READY_TIP, arm.tilt, [*READY_SEED[:4], 0.0])
        arm._send = lambda q: setattr(arm, "q_cmd", np.array(q, dtype=float))
        true_z = [-0.020, -0.012, 0.004, 0.0]  # command height at which the tip first touches
        for i, xy in enumerate(SUGGESTED):
            arm.q_cmd, _ = arm.kin.ik([*xy, HOVER_Z], arm.tilt, arm.q_cmd)
            traces[i] = []
            z = probe_down(arm, xy, simulated_load(arm, true_z[i]), traces[i])
            print(f"corner {i + 1}: found {z * 1000:6.1f} mm, first touch at {true_z[i] * 1000:6.1f} mm")
        return

    input("Paper in place, arm resting, cap off? ENTER to connect and probe four corners (Ctrl-C to abort) ")
    arm.connect()
    try:
        arm.go_ready()
        for i, xy in enumerate(SUGGESTED):
            arm.move_tip([*xy, HOVER_Z], speed_mm_s=40)
            traces[i] = []
            z = probe_down(arm, xy, trace=traces[i])
            corners.append([xy[0], xy[1], z])
            log(f"corner {i + 1} ({CORNER_NAMES[i]}): paper at {z * 1000:.1f} mm")
            arm.move_tip([*xy, HOVER_Z], speed_mm_s=30)
        old = json.loads(CALIB_FILE.read_text()) if CALIB_FILE.exists() else {}
        data = {
            "corners_m": corners,
            "stretch": old.get("stretch", 1.0),
            "pen_z_mm": old.get("pen_z_mm", 0.0),  # size correction from a ruler measurement, kept across probes
            "tilt_deg": arm.tilt,
            "method": "touch probe",
            "time": time.strftime("%Y-%m-%d %H:%M:%S"),
        }
        CALIB_FILE.write_text(json.dumps(data, indent=1))
        print("saved", CALIB_FILE)
        print(PaperMap(corners).report())
    except KeyboardInterrupt:
        log("interrupted")
    except RuntimeError as e:
        log("stopped:", e)
    finally:
        if traces:
            np.savez(RUNS / f"probe_{time.strftime('%H%M%S')}.npz", **{f"corner{i + 1}": np.array(t) for i, t in traces.items()})
        if arm.tip_cmd is not None:
            arm.move_tip(arm.tip_cmd + [0, 0, 0.03])
        arm.release()


if __name__ == "__main__":
    main()
