"""Follower arm driver for drawing: slow, interpolated moves of the pen tip.

The arm must be resting in a stable pose when `connect()` is called, because LeRobot switches torque
off for a moment while it writes the motor settings. That pose is remembered and `release()` returns
to it before torque is switched off again.
"""

import os
import sys
import time

import numpy as np

from kin import ARM_JOINTS, PenKinematics

FOLLOWER_PORT = os.environ.get("ARM_PORT", "/dev/ttyACM0")  # a /dev/serial/by-id/... path survives reboots
FOLLOWER_ID = "lerobot_follower"
RATE_HZ = 30
CONNECT_TRIES = 4
# Optional position gain per joint, written at connect (LeRobot sets 16 on every connect). Tried 32 on
# shoulder_pan, shoulder_lift, elbow_flex and wrist_flex on 29 Dec 2026: no buzz, but the arm still hung
# 4-15 mm below its command (6-15 mm at 16) and drawings looked no better, so it is left at LeRobot's
# value. The paper calibration depends on this: after changing it, run probe_paper.py again.
P_GAIN = {}
TILT_DEG = 40.0  # default pen angle from vertical; steeper angles reach further out, shallower ones closer in
READY_TIP = np.array([0.35, 0.03, 0.08])  # metres in the base frame: above the middle of the drawing zone
READY_SEED = [0.0, 0.0, 30.0, 60.0, 0.0]


def log(*args):
    print(*args, file=sys.stderr, flush=True)


class PenArm:
    def __init__(self, tilt_deg: float | None = None):
        self.kin = PenKinematics()
        self.tilt = TILT_DEG if tilt_deg is None else tilt_deg
        from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig  # here: the tests run without it

        self.robot = SO101Follower(SO101FollowerConfig(port=FOLLOWER_PORT, id=FOLLOWER_ID))
        self.q_cmd = None  # last commanded arm joints, LeRobot degrees
        self.q_rest = None
        self.tip_cmd = None  # last commanded tip position, metres

    # -- connection ---------------------------------------------------------------------------------
    def connect(self):
        for attempt in range(1, CONNECT_TRIES + 1):
            try:
                self.robot.connect(calibrate=False)
                calibrated = self.robot.is_calibrated
                break
            except (ConnectionError, RuntimeError) as e:  # now and then a motor's reply arrives garbled
                log(f"connecting to the arm failed (try {attempt} of {CONNECT_TRIES}): {e}")
                last = attempt == CONNECT_TRIES
                try:
                    if self.robot.bus.is_connected:
                        self.robot.bus.disconnect(last)  # close the port; after the last try motors off too
                except Exception as e2:
                    log("closing the port failed:", repr(e2))
                    self.robot.bus.port_handler.closePort()
                if last:
                    raise
                time.sleep(0.5)
        if not calibrated:
            self.robot.bus.disconnect(False)
            raise RuntimeError(
                "Motor calibration does not match the follower's calibration file. Wrong arm on this port, "
                "or the follower needs lerobot-calibrate."
            )
        if P_GAIN:  # the arm lies at rest here, so switching torque off for the write is harmless
            with self.robot.bus.torque_disabled():
                for motor, p in P_GAIN.items():
                    self.robot.bus.write("P_Coefficient", motor, p)
        self.q_rest = self.read_surely()
        self.q_cmd = self.q_rest.copy()
        self._send(self.q_cmd)
        log("connected; rest pose", np.round(self.q_rest, 1))

    def read(self) -> np.ndarray:
        obs = self.robot.get_observation()
        return np.array([obs[f"{j}.pos"] for j in ARM_JOINTS], dtype=float)

    def read_surely(self) -> np.ndarray:
        """`read`, tried a few times: for the moments when the arm cannot go on without it."""
        for left in (2, 1, 0):
            try:
                return self.read()
            except ConnectionError as e:
                log("reading the joints failed:", e)
                if not left:
                    raise
                time.sleep(0.05)

    def _send(self, q):
        self.robot.send_action({f"{j}.pos": float(v) for j, v in zip(ARM_JOINTS, q)})
        self.q_cmd = np.array(q, dtype=float)

    def release(self, speed_deg_s: float = 25.0):
        """Go back to the pose the arm was resting in at connect time, then switch torque off."""
        if self.q_rest is not None and self.robot.is_connected:
            self.move_joints(self.q_rest, speed_deg_s)
            time.sleep(0.5)
        if self.robot.is_connected:
            self.robot.disconnect()

    # -- motion -------------------------------------------------------------------------------------
    def move_joints(self, q_goal, speed_deg_s: float = 25.0, stop=None) -> bool:
        """Straight line in joint space, limited to `speed_deg_s` on the fastest joint. False if `stop()`
        became true on the way (the arm then holds where it is)."""
        q0 = self.q_cmd.copy()
        q_goal = np.array(q_goal, dtype=float)
        steps = max(1, int(np.ceil(np.abs(q_goal - q0).max() / speed_deg_s * RATE_HZ)))
        for i in range(1, steps + 1):
            if stop and stop():
                self.tip_cmd = None
                return False
            t0 = time.perf_counter()
            self._send(q0 + (q_goal - q0) * i / steps)
            time.sleep(max(0.0, 1 / RATE_HZ - (time.perf_counter() - t0)))
        self.tip_cmd = None
        return True

    def go_ready(self):
        """Joint-space move to a point above the drawing zone. Watch it: the path is not checked."""
        q, ok = self.kin.ik(READY_TIP, self.tilt, [*READY_SEED[:4], 0.0])
        if not ok:
            raise RuntimeError("ready pose is not reachable")
        self.move_joints(q)
        self.tip_cmd = READY_TIP.copy()

    def plan_line(self, start_m, end_m, step_m: float = 0.001, seed=None):
        """Joint waypoints for a straight tip move, or None if some point is out of reach."""
        start_m, end_m = np.asarray(start_m, float), np.asarray(end_m, float)
        n = max(1, int(np.ceil(np.linalg.norm(end_m - start_m) / step_m)))
        q = self.q_cmd if seed is None else seed
        out = []
        for i in range(1, n + 1):
            q, ok = self.kin.ik(start_m + (end_m - start_m) * i / n, self.tilt, q)
            if not ok:
                return None
            out.append(q)
        return out

    def run(self, waypoints, record=None):
        """Send joint waypoints at RATE_HZ. `record`, if given, collects (commanded, measured) pairs."""
        for q in waypoints:
            t0 = time.perf_counter()
            self._send(q)
            if record is not None:
                record.append((np.array(q), self.read()))
            time.sleep(max(0.0, 1 / RATE_HZ - (time.perf_counter() - t0)))

    def move_tip(self, target_m, speed_mm_s: float = 30.0) -> bool:
        """Straight tip move from the last commanded tip position. False if out of reach (no motion)."""
        if self.tip_cmd is None:
            raise RuntimeError("tip position unknown; call go_ready() first")
        target_m = np.asarray(target_m, float)
        wps = self.plan_line(self.tip_cmd, target_m, step_m=speed_mm_s / 1000 / RATE_HZ)
        if wps is None:
            return False
        self.run(wps)
        self.tip_cmd = target_m.copy()
        return True
