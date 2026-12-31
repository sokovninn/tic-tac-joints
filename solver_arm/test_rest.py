"""Try a higher sleep pose on the real arm: raise only the wrist, switch the motors off, and watch whether it
stays there. Asks for a click first. If the marker sinks too far, the arm goes back to where it lay.

  python test_rest.py [wrist angle in degrees, default 55; the old rest is about 64, smaller is higher]
"""
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from arm import PenArm, log
from paper import PaperMap

HERE = Path(__file__).parent
WATCH_S, MIN_HEIGHT_MM, MAX_SAG_DEG = 15.0, 15.0, 6.0


def main():
    wrist = float(sys.argv[1]) if len(sys.argv) > 1 else 55.0
    if not 35 <= wrist <= 64:
        sys.exit("the wrist angle must be between 35 and 64")
    img = Image.new("RGB", (500, 500), "white")
    ImageDraw.Draw(img).multiline_text((40, 170), "No drawing.\n\nThe wrist tilts up a little,\nthe motors switch off for 15 s,\nand the arm may sink back down.\n\nHands off, please.",
                                       fill="black", font_size=26, spacing=8)
    with tempfile.NamedTemporaryFile(suffix=".png") as f:
        img.save(f.name)
        ok = subprocess.run([sys.executable, str(HERE / "approve_dialog.py"), f.name,
                             "Claude wants to test a higher sleep position (about 25 s, no drawing)."]).returncode == 0
    if not ok:
        print("REJECTED: the arm was not moved")
        return
    paper = PaperMap.load()
    arm = PenArm(tilt_deg=paper.tilt_deg)
    height = lambda q: float((arm.kin.fk(q)[0] - paper.corners[0]) @ paper.normal * 1000)
    arm.connect()
    kept = False
    try:
        old = arm.q_rest.copy()
        print("lay at     ", np.round(old, 1), f"tip {height(old):.0f} mm")
        if abs(old[1] + 97) > 15 or abs(old[2] - 92) > 15:
            print("not in its usual sleep pose; nothing tried")
            return
        goal = old.copy()
        goal[3] = wrist
        arm.move_joints(goal, 15.0)
        time.sleep(0.7)
        up = arm.read_surely()
        print("raised to  ", np.round(up, 1), f"tip {height(up):.0f} mm")
        arm.robot.bus.disable_torque(num_retry=5)
        t0, q = time.time(), up
        while time.time() - t0 < WATCH_S:
            time.sleep(0.25)
            q = arm.read_surely()
            if height(q) < MIN_HEIGHT_MM or np.abs(q - up).max() > MAX_SAG_DEG:
                break
        else:
            kept = True
        print(f"motors off {time.time() - t0:4.1f} s", np.round(q, 1), f"tip {height(q):.0f} mm", "STAYED" if kept else "SANK")
        if not kept:
            arm._send(arm.read_surely())
            arm.robot.bus.enable_torque(num_retry=5)
    finally:
        if kept:
            arm.robot.disconnect()
        else:
            arm.release(15.0)


if __name__ == "__main__":
    main()
