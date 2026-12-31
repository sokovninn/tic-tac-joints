"""Simulated SO-101 on a table with a red cube and a blue cup. Same interface a real-arm backend needs:
`joints()`, `move(goal, speed, stop)`, `image(camera)`."""

import os

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np

from safety import JOINTS, MAX_SPEED, ROBOT_XML, Limits

CAMERAS = ["wrist", "side"]
SIZE = (480, 640)
RATE_HZ = 30
HOME = [0.0, -60.0, 45.0, 70.0, 0.0, 50.0]
CUBE_HALF = 0.0125
CUP_R, CUP_H = 0.036, 0.05  # inner radius, wall height
BLOCKED_DEG = 10.0  # a joint this far behind its command means the arm is pushing against something


def look_at(pos, target, up):
    f = np.asarray(target, float) - pos
    f /= np.linalg.norm(f)
    right = np.cross(f, up)
    right /= np.linalg.norm(right)
    return [*right, *np.cross(right, f)]


def build() -> mujoco.MjModel:
    spec = mujoco.MjSpec.from_file(str(ROBOT_XML))
    robot = mujoco.MjModel.from_xml_path(str(ROBOT_XML))
    data = mujoco.MjData(robot)
    mujoco.mj_forward(robot, data)
    spec.option.timestep = 0.002
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10

    # Mesh collisions become convex hulls, which would fill the gap between the jaws: use boxes there.
    gid = robot.body("gripper").id
    rg, pg = data.xmat[gid].reshape(3, 3), data.xpos[gid]
    for body in ("gripper", "moving_jaw_so101_v1"):
        for geom in list(spec.body(body).geoms):
            if geom.meshname.startswith(("wrist_roll_follower", "moving_jaw")):
                geom.contype = geom.conaffinity = 0
    for body, side in (("gripper", -1), ("moving_jaw_so101_v1", 1)):
        bid = robot.body(body).id
        rb, pb = data.xmat[bid].reshape(3, 3), data.xpos[bid]
        # inner face of the finger in the gripper frame, from the tip up to near the palm
        tip = np.array([side * 0.0080, 0.0, -0.104])
        root = np.array([side * 0.0133, 0.0, -0.050])
        along = (root - tip) / np.linalg.norm(root - tip)
        out = np.cross([0, 1, 0], along) * (1 if side > 0 else -1)
        out *= np.sign(out[0]) * side
        centre = (tip + root) / 2 + out * 0.004
        axes = np.column_stack([out, np.cross(along, out), along])
        local = rb.T @ rg @ axes
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, local.flatten())
        spec.body(body).add_geom(
            type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.004, 0.007, np.linalg.norm(root - tip) / 2],
            pos=rb.T @ (rg @ centre + pg - pb), quat=quat, friction=[1.5, 0.02, 0.001], condim=4,
            group=3, mass=0)
    spec.actuator("gripper").forcerange = [-1.0, 1.0]

    w = spec.worldbody
    w.add_light(pos=[0.2, -0.2, 1.0], dir=[0, 0.2, -1], diffuse=[0.6, 0.6, 0.6])
    w.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[1, 1, 0.1], rgba=[0.75, 0.72, 0.68, 1])
    cube = w.add_body(name="cube", pos=[0.22, 0.05, CUBE_HALF])
    cube.add_freejoint()
    cube.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[CUBE_HALF] * 3, rgba=[0.85, 0.1, 0.1, 1],
                  mass=0.015, friction=[1.5, 0.02, 0.001], condim=4)
    cup = w.add_body(name="cup", pos=[0.22, -0.08, 0], mocap=True)
    blue = [0.1, 0.3, 0.85, 1]
    cup.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[CUP_R, 0.002, 0], pos=[0, 0, 0.002], rgba=blue)
    n = 16
    for i in range(n):
        a = 2 * np.pi * i / n
        cup.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX,
                     size=[0.0025, CUP_R * np.tan(np.pi / n) + 0.001, CUP_H / 2],
                     pos=[(CUP_R + 0.0025) * np.cos(a), (CUP_R + 0.0025) * np.sin(a), CUP_H / 2],
                     quat=[np.cos(a / 2), 0, 0, np.sin(a / 2)], rgba=blue)

    pos = np.array([0.55, -0.30, 0.36])
    w.add_camera(name="side", pos=pos, xyaxes=look_at(pos, [0.18, 0.0, 0.03], [0, 0, 1]), fovy=42)
    pos = np.array([0.0025, 0.066, -0.015])  # where the camera mount puts it, in the gripper frame
    spec.body("gripper").add_camera(
        name="wrist", pos=pos, xyaxes=look_at(pos, [-0.002, 0.0, -0.12], [0, 1, 0]), fovy=65)
    return spec.compile()


class SimArm:
    def __init__(self, seed: int = 0, on_frame=None):
        self.m = build()
        self.d = mujoco.MjData(self.m)
        self.limits = Limits()
        self.qadr = [self.m.joint(j).qposadr[0] for j in JOINTS]
        self.act = [self.m.actuator(j).id for j in JOINTS]
        self.on_frame = on_frame  # called about 10 times per simulated second
        self._renderer = None
        self._ticks = 0
        self.reset(seed)

    def reset(self, seed: int):
        rng = np.random.default_rng(seed)
        mujoco.mj_resetData(self.m, self.d)
        while True:  # cube and cup somewhere in front of the arm, not touching
            r, a = rng.uniform(0.18, 0.27, 2), rng.uniform(-0.7, 0.7, 2)
            cube, cup = (np.array([r[i] * np.cos(a[i]) + 0.02, r[i] * np.sin(a[i])]) for i in (0, 1))
            if np.linalg.norm(cube - cup) > 0.10:
                break
        yaw = rng.uniform(-np.pi / 4, np.pi / 4)
        adr = self.m.joint(self.m.body("cube").jntadr[0]).qposadr[0]
        self.d.qpos[adr : adr + 7] = [*cube, CUBE_HALF, np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]
        self.d.mocap_pos[0] = [*cup, 0]
        self.d.qpos[self.qadr] = self.limits.to_rad(HOME)
        self.cmd = np.array(HOME)
        self.d.ctrl[self.act] = self.limits.to_rad(HOME)
        self._advance(0.5)

    def _advance(self, seconds: float):
        for _ in range(max(1, round(seconds * RATE_HZ))):
            for _ in range(round(1 / RATE_HZ / self.m.opt.timestep)):
                mujoco.mj_step(self.m, self.d)
            self._ticks += 1
            if self.on_frame and self._ticks % 3 == 0:
                self.on_frame(self)

    def joints(self) -> np.ndarray:
        return self.limits.from_rad(self.d.qpos[self.qadr])

    def move(self, goal, speed: float = 30.0, stop=lambda: False) -> str:
        """Straight line in joint space. Returns "ok" or why it did not (fully) happen."""
        goal = np.array(goal, float)
        refused = self.limits.check_path(self.cmd, goal)
        if refused:
            return f"refused, nothing moved: {refused}"
        speed = float(np.clip(speed, 1, MAX_SPEED))
        start = self.cmd.copy()
        delta = np.abs(goal - start)
        delta[5] /= 2
        steps = max(1, int(np.ceil(delta.max() / speed * RATE_HZ)))
        for i in range(1, steps + 1):
            if stop():
                return "stopped by the operator"
            self.cmd = start + (goal - start) * i / steps
            self.d.ctrl[self.act] = self.limits.to_rad(self.cmd)
            self._advance(1 / RATE_HZ)
            if np.abs(self.joints() - self.cmd)[:5].max() > BLOCKED_DEG:
                self.cmd[:5] = self.joints()[:5]
                self.d.ctrl[self.act] = self.limits.to_rad(self.cmd)
                self._advance(0.3)
                return "stopped early: the arm is pushing against something; it now holds where it is"
        self._advance(0.4)
        return "ok"

    def image(self, camera: str) -> np.ndarray:
        if camera not in CAMERAS:
            raise ValueError(f"no camera {camera!r}; there are {CAMERAS}")
        if self._renderer is None:
            self._renderer = mujoco.Renderer(self.m, *SIZE)
        self._renderer.update_scene(self.d, camera=camera)
        return self._renderer.render().copy()

    def score(self) -> dict:
        """The judge's view. Never shown to the model."""
        cube = self.d.body("cube").xpos
        cup = self.d.mocap_pos[0]
        cube_geom = self.m.body("cube").geomadr[0]
        touching = False
        for c in self.d.contact[: self.d.ncon]:
            if cube_geom in (c.geom1, c.geom2):
                other = c.geom2 if c.geom1 == cube_geom else c.geom1
                name = self.m.body(self.m.geom_bodyid[other]).name
                touching |= name not in ("world", "cup", "cube")
        in_cup = bool(np.linalg.norm(cube[:2] - cup[:2]) < CUP_R and cube[2] < CUP_H)
        return {"success": in_cup and not touching, "cube_in_cup": in_cup, "arm_touching_cube": bool(touching),
                "cube": cube.round(3).tolist(), "cup": cup[:2].round(3).tolist(),
                "cube_height_mm": round(float(cube[2]) * 1000, 1)}
