"""Record where the four corners of the drawing square are, by steering the pen tip with the keyboard.

Two ways to use it:
  * Let the arm choose (easiest): press g, the pen glides to a point above the next corner of a square in
    the arm's comfortable zone. Lower the pen with F / f until it just leaves a dot, press the corner's
    number, press g again. No marks on the paper are needed beforehand.
  * Your own corners: steer the tip onto each of four dots you marked, and press the corner's number.

Before running: rest the arm in a stable pose with the marker cap off, and keep a hand near the power supply.

    python calibrate_paper.py [--tilt 40]

Keys (hold a key to glide; tap for one small step):
    w / s   pen away from / toward the robot base      tap = 1 mm
    a / d   pen to the robot's left / right            tap = 1 mm
    r / f   pen up / down                              tap = 0.5 mm
    W S A D R F   the same, fast (tap = 5 mm)
    space   stop where the pen is now
    g       glide to a point above the next suggested corner (1, 2, 3, 4 in turn)
    1 2 3 4 record corner: 1 bottom-left, 2 bottom-right, 3 top-right, 4 top-left
            ("bottom" and "left" as the finished picture should be viewed)
    h       lift the pen 30 mm
    q       save (if all four corners are recorded), return to the rest pose and quit

Touch each dot with the tip so that it just leaves ink, then press the corner's number.
"""

import argparse
import json
import select
import sys
import termios
import time
import tty

import numpy as np

from arm import RATE_HZ, PenArm, log
from paper import CALIB_FILE, CORNER_NAMES, PaperMap

DIRECTION = {"w": (1, 0, 0), "s": (-1, 0, 0), "a": (0, 1, 0), "d": (0, -1, 0), "r": (0, 0, 1), "f": (0, 0, -1)}
# (step per key press in mm, top speed in mm/s, how far the target may run ahead of the pen in mm)
SLOW = {"xy": (1.0, 12.0, 3.0), "z": (0.5, 6.0, 1.5)}
FAST = {"xy": (5.0, 45.0, 12.0), "z": (5.0, 30.0, 10.0)}
ACCEL = 120.0  # mm/s^2
# Suggested square in the base frame (metres): 30 to 40 cm in front of the base, where the arm is neither
# folded up (the marker's back end then hits the arm) nor stretched out. Order as CORNER_NAMES.
SUGGESTED = [(0.30, 0.08), (0.30, -0.02), (0.40, -0.02), (0.40, 0.08)]
HOVER_Z = 0.04


def pending_keys(timeout: float) -> str:
    keys = ""
    while select.select([sys.stdin], [], [], timeout)[0]:
        keys += sys.stdin.read(1)
        timeout = 0
    return keys


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tilt", type=float, default=None, help="pen angle from vertical in degrees (default 40)")
    args = ap.parse_args()

    arm = PenArm(tilt_deg=args.tilt)
    corners = {}
    if CALIB_FILE.exists():
        log(f"existing {CALIB_FILE.name} will be replaced when you save")
    input("Arm resting, cap off, area clear? Press ENTER to connect and move above the paper (Ctrl-C to abort) ")
    arm.connect()
    fd = sys.stdin.fileno()
    old_term = termios.tcgetattr(fd)
    try:
        arm.go_ready()
        print(__doc__.split("Keys")[1].split("Touch")[0])
        tty.setcbreak(fd)
        tip = arm.tip_cmd.copy()  # where the pen is commanded now
        target = tip.copy()  # where the keys have asked it to go
        speed, vmax, message = 0.0, SLOW["xy"][1], "press g to go to the first corner"
        next_corner = 0
        last_status = None
        while True:
            t0 = time.perf_counter()
            quit_now = False
            for key in pending_keys(0):
                if key == "q":
                    quit_now = True
                elif key == " ":
                    target = tip.copy()
                elif key == "g":
                    x, y = SUGGESTED[next_corner]
                    target = np.array([x, y, HOVER_Z])
                    vmax = FAST["xy"][1]
                    message = f"above corner {next_corner + 1} ({CORNER_NAMES[next_corner]}): lower with F / f, then press {next_corner + 1}"
                    next_corner = (next_corner + 1) % 4
                elif key == "h":
                    target = tip + [0, 0, 0.03]
                    vmax = FAST["z"][1]
                elif key.lower() in DIRECTION:
                    d = np.array(DIRECTION[key.lower()], dtype=float)
                    step, vmax, lead = (FAST if key.isupper() else SLOW)["z" if d[2] else "xy"]
                    target = target + d * step / 1000
                    ahead = (target - tip) @ d  # keep the target close so the pen stops soon after release
                    target = target - d * max(0.0, ahead - lead / 1000)
                    message = ""
                elif key in "1234" and np.linalg.norm(target - tip) < 1e-4:
                    corners[int(key) - 1] = tip.tolist()
                    message = f"recorded corner {key} ({CORNER_NAMES[int(key) - 1]})"
                elif key in "1234":
                    message = "wait until the pen has stopped, then record"
            if quit_now:
                break

            # Glide toward the target with limited speed and acceleration.
            gap = target - tip
            dist = np.linalg.norm(gap) * 1000
            if dist > 1e-3:
                speed = min(speed + ACCEL / RATE_HZ, vmax, np.sqrt(2 * ACCEL * dist) + 1.0)
                move = min(dist, speed / RATE_HZ)
                new_tip = tip + gap / dist * move
                q, ok = arm.kin.ik(new_tip, arm.tilt, arm.q_cmd)
                if ok:
                    arm._send(q)
                    tip = new_tip
                else:
                    target, speed, message = tip.copy(), 0.0, "out of reach, stopped\a"
            else:
                speed = 0.0
            arm.tip_cmd = tip.copy()

            done = "".join(str(i + 1) if i in corners else "-" for i in range(4))
            x, y, z = tip * 1000
            status = f"tip x={x:6.1f} y={y:6.1f} z={z:6.1f} mm   corners [{done}]   {message}"
            if status != last_status:
                print("\r" + status.ljust(100), end="", flush=True)
                last_status = status
            time.sleep(max(0.0, 1 / RATE_HZ - (time.perf_counter() - t0)))

        print()
        if len(corners) == 4:
            data = {
                "corners_m": [corners[i] for i in range(4)],
                "tilt_deg": arm.tilt,
                "time": time.strftime("%Y-%m-%d %H:%M:%S"),
            }
            CALIB_FILE.write_text(json.dumps(data, indent=1))
            print("saved", CALIB_FILE)
            print(PaperMap(data["corners_m"]).report())
        else:
            print("fewer than four corners recorded; nothing saved")
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_term)
        if arm.tip_cmd is not None:
            arm.move_tip(arm.tip_cmd + [0, 0, 0.03])
        arm.release()


if __name__ == "__main__":
    main()
