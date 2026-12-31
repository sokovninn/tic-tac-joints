"""Limits every motion goes through, whoever asked for it. Independent of the simulator, so a real-arm
backend can reuse it. Joint angles are model degrees; the gripper is 0 (closed) to 100 (open)."""

from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).parent
ROBOT_XML = HERE / "model" / "so101_new_calib_camera.xml"
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
MARGIN_DEG = 1.0
MAX_SPEED = 45.0  # degrees per second (gripper: units per second is twice this)
FLOOR_M = 0.004  # no part of the moving arm may go below this height above the table
BASE_BODIES = {"world", "base", "shoulder"}  # these never get near the table


class Limits:
    def __init__(self):
        self.m = mujoco.MjModel.from_xml_path(str(ROBOT_XML))
        self.d = mujoco.MjData(self.m)
        rng = np.degrees([self.m.joint(j).range for j in JOINTS])
        self.lo, self.hi = rng[:, 0] + MARGIN_DEG, rng[:, 1] - MARGIN_DEG
        self.grip_lo, self.grip_hi = rng[5]
        self.lo[5], self.hi[5] = 0.0, 100.0
        self.qadr = [self.m.joint(j).qposadr[0] for j in JOINTS]
        self.parts = []  # (geom id, mesh vertices) of everything that moves
        for i in range(self.m.ngeom):
            mid = self.m.geom_dataid[i]
            if mid >= 0 and self.m.body(self.m.geom_bodyid[i]).name not in BASE_BODIES:
                a, n = self.m.mesh_vertadr[mid], self.m.mesh_vertnum[mid]
                self.parts.append((i, self.m.mesh_vert[a : a + n].copy()))

    def to_rad(self, q) -> np.ndarray:
        out = np.radians(np.asarray(q, float))
        out[5] = np.radians(self.grip_lo + q[5] / 100 * (self.grip_hi - self.grip_lo))
        return out

    def from_rad(self, r) -> np.ndarray:
        out = np.degrees(np.asarray(r, float))
        out[5] = (out[5] - self.grip_lo) / (self.grip_hi - self.grip_lo) * 100
        return out

    def lowest_m(self, q) -> tuple[float, str]:
        self.d.qpos[self.qadr] = self.to_rad(q)
        mujoco.mj_kinematics(self.m, self.d)
        best = (np.inf, "")
        for i, verts in self.parts:
            z = self.d.geom_xpos[i][2] + (verts @ self.d.geom_xmat[i].reshape(3, 3)[2]).min()
            if z < best[0]:
                best = (float(z), self.m.body(self.m.geom_bodyid[i]).name)
        return best

    def check_path(self, start, goal) -> str | None:
        """Why the straight joint-space move from `start` to `goal` is refused, or None if it is allowed."""
        start, goal = np.asarray(start, float), np.asarray(goal, float)
        for name, v, lo, hi in zip(JOINTS, goal, self.lo, self.hi):
            if not (np.isfinite(v) and lo - 1e-6 <= v <= hi + 1e-6):
                return f"{name}={v:.1f} is outside {lo:.1f}..{hi:.1f}"
        allowed = min(FLOOR_M, self.lowest_m(start)[0])  # an arm already low may still move up
        for f in np.linspace(0, 1, 2 + int(np.abs(goal - start).max() / 2)):
            z, part = self.lowest_m(start + (goal - start) * f)
            if z < allowed - 5e-4:
                return (f"{part} would come to {z * 1000:.0f} mm above the table at {f:.0%} of the way "
                        f"(minimum {FLOOR_M * 1000:.0f} mm)")
        return None
