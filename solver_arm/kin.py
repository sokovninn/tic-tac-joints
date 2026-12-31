"""Pen kinematics for the SO-101 follower: forward and inverse kinematics of the marker tip.

Joint values everywhere in this module are LeRobot degrees (what `get_observation` returns with
`use_degrees=True`), in the order of ARM_JOINTS. The URDF zero is not the LeRobot zero: LeRobot counts
degrees from the middle of each joint's recorded range, the URDF from the calibration pose (tick 2047).
`urdf_offsets_deg` converts between them from the calibration file.

The marker is modelled as a point `PEN_TIP` and an axis `PEN_AXIS` in the `gripper_link` frame. With five
arm joints and the wrist roll held fixed, a tip position plus a tilt angle of the pen from vertical gives
exactly one solution, found here by a small Gauss-Newton loop on placo's forward kinematics.
"""

import json
import os
import re
from pathlib import Path

import numpy as np
import placo

HERE = Path(__file__).parent
URDF_SRC = HERE / "urdf" / "so101_new_calib.urdf"
URDF_KIN = HERE / "urdf" / "so101_kinematics_only.urdf"
CALIB_FILE = Path.home() / ".cache/huggingface/lerobot/calibration/robots/so_follower/lerobot_follower.json"
if not CALIB_FILE.exists() and os.environ.get("EXAMPLE_CALIBRATION") == "1":  # tests without an arm
    CALIB_FILE = HERE / "motor_calibration.example.json"

ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
IK_JOINTS = ARM_JOINTS[:4]  # wrist_roll stays fixed while drawing
TICKS_PER_TURN = 4095
SHOULDER_LIFT_MIN = -45.0  # LeRobot degrees while drawing; the rest pose (about -101) is outside this

# Marker geometry in the gripper_link frame, in metres. The gripper points along -z of gripper_link and
# gripper_frame_link (between the jaw tips) sits at z = -0.098. Overridden by pen.json when it exists.
PEN_TIP = np.array([-0.008, 0.0, -0.160])
PEN_AXIS = np.array([0.0, 0.0, -1.0])
PEN_FILE = HERE / "pen.json"


def _kinematics_only_urdf() -> str:
    """The official URDF references STL meshes we do not need; strip visuals and collisions."""
    if not URDF_KIN.exists() or URDF_KIN.stat().st_mtime < URDF_SRC.stat().st_mtime:
        text = URDF_SRC.read_text()
        text = re.sub(r"<visual>.*?</visual>", "", text, flags=re.S)
        text = re.sub(r"<collision>.*?</collision>", "", text, flags=re.S)
        URDF_KIN.write_text(text)
    return str(URDF_KIN)


def urdf_offsets_deg(calib_file: Path = CALIB_FILE) -> np.ndarray:
    """Per joint: URDF angle = LeRobot degrees + offset."""
    calib = json.loads(Path(calib_file).read_text())
    out = []
    for name in ARM_JOINTS:
        mid = (calib[name]["range_min"] + calib[name]["range_max"]) / 2
        out.append((mid - 2047) * 360 / TICKS_PER_TURN)
    return np.array(out)


def joint_limits_deg(calib_file: Path = CALIB_FILE) -> tuple[np.ndarray, np.ndarray]:
    """Reachable LeRobot degrees per joint, from the recorded range of motion."""
    calib = json.loads(Path(calib_file).read_text())
    half = np.array(
        [(calib[n]["range_max"] - calib[n]["range_min"]) / 2 * 360 / TICKS_PER_TURN for n in ARM_JOINTS]
    )
    return -half, half


class PenKinematics:
    def __init__(self, pen_tip=None, pen_axis=None, margin_deg: float = 3.0):
        self.robot = placo.RobotWrapper(_kinematics_only_urdf())
        self.offsets = urdf_offsets_deg()
        lo, hi = joint_limits_deg()
        self.lo, self.hi = lo + margin_deg, hi - margin_deg
        # Closer than about 26 cm to the base the arm has to lean back and fold up, and the back end of the
        # taped marker then hits the arm. Refuse those poses (reported as out of reach).
        self.lo[1] = max(self.lo[1], SHOULDER_LIFT_MIN)
        if pen_tip is None and PEN_FILE.exists():
            pen = json.loads(PEN_FILE.read_text())
            pen_tip, pen_axis = pen["tip_m"], pen.get("axis", PEN_AXIS)
        self.pen_tip = np.array(PEN_TIP if pen_tip is None else pen_tip, dtype=float)
        axis = np.array(PEN_AXIS if pen_axis is None else pen_axis, dtype=float)
        self.pen_axis = axis / np.linalg.norm(axis)

    def _gripper_pose(self, q_deg) -> np.ndarray:
        for name, q, off in zip(ARM_JOINTS, q_deg, self.offsets):
            self.robot.set_joint(name, np.deg2rad(q + off))
        self.robot.update_kinematics()
        return self.robot.get_T_world_frame("gripper_link")

    def fk(self, q_deg) -> tuple[np.ndarray, float]:
        """Tip position in metres (base frame) and pen tilt from vertical in degrees (0 = straight down)."""
        T = self._gripper_pose(q_deg)
        tip = T[:3, :3] @ self.pen_tip + T[:3, 3]
        axis = T[:3, :3] @ self.pen_axis
        tilt = np.degrees(np.arccos(np.clip(-axis[2], -1, 1)))
        return tip, tilt

    def _residual(self, q4, roll, target, tilt_deg):
        tip, tilt = self.fk([*q4, roll])
        # 1 degree of tilt error counts like 0.2 mm of position error: position wins when both cannot be met.
        return np.array([*(tip - target), np.radians(tilt - tilt_deg) * 0.0115])

    def ik(self, target_m, tilt_deg: float, seed_deg, tol_m: float = 2e-4, iters: int = 60):
        """Joint degrees that put the pen tip at `target_m` with the pen `tilt_deg` from vertical.

        `seed_deg` is the starting guess (five values); its wrist_roll is kept. Returns (q_deg, ok) where
        ok is False if the tip stays further than 1 mm from the target or the tilt is off by over 2 degrees.
        """
        target = np.asarray(target_m, dtype=float)
        roll = float(seed_deg[4])
        q = np.clip(np.array(seed_deg[:4], dtype=float), self.lo[:4], self.hi[:4])
        eps = 0.05
        for _ in range(iters):
            r = self._residual(q, roll, target, tilt_deg)
            if np.linalg.norm(r[:3]) < tol_m and abs(r[3]) < 0.0115 * np.radians(0.5):
                break
            jac = np.empty((4, 4))
            for i in range(4):
                dq = q.copy()
                dq[i] += eps
                jac[:, i] = (self._residual(dq, roll, target, tilt_deg) - r) / eps
            step = np.linalg.solve(jac.T @ jac + 1e-9 * np.eye(4), -jac.T @ r)
            step *= min(1.0, 15.0 / (np.abs(step).max() + 1e-12))  # at most 15 degrees per iteration
            q = np.clip(q + step, self.lo[:4], self.hi[:4])
        tip, tilt = self.fk([*q, roll])
        # Near the edge of reach the position can still be met with the pen at the wrong angle; reject that.
        ok = bool(np.linalg.norm(tip - target) < 5 * tol_m and abs(tilt - tilt_deg) < 2.0)
        return np.array([*q, roll]), ok
