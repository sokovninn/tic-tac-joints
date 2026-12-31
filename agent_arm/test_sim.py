"""Checks: the task is physically solvable, the limits refuse bad moves, the sandbox keeps code in.
The inverse kinematics below is for this test only; the model gets none of it.
Run: python test_sim.py"""

import tempfile
from pathlib import Path

import mujoco
import numpy as np

import sandbox
from safety import JOINTS
from sim import CUBE_HALF, SimArm

PINCH = np.array([0.0, 0.0, -0.092])  # between the jaws, in the gripper frame


def ik(arm, target, yaw, upright=0.04, seeds=30):
    lim, rng = arm.limits, np.random.default_rng(0)
    gid = lim.m.body("gripper").id

    def residual(q5):
        lim.lowest_m([*q5, 50])
        R = lim.d.xmat[gid].reshape(3, 3)
        down, closing = -R[:, 2], R[:, 0]
        # fingers point down, jaws close across a face of the cube (yaw, modulo 90 degrees)
        square = np.sin(2 * (np.arctan2(closing[1], closing[0]) - yaw))
        return np.array([*(lim.d.xpos[gid] + R @ PINCH - target), *(upright * (down - [0, 0, -1])), upright / 2 * square])

    best = (np.inf, None)
    for _ in range(seeds):
        q = rng.uniform(lim.lo[:5], lim.hi[:5])
        for _ in range(60):
            r = residual(q)
            J = np.column_stack([(residual(q + e) - r) / 0.1 for e in np.eye(5) * 0.1])
            step = np.linalg.solve(J.T @ J + 1e-7 * np.eye(5), -J.T @ r)
            q = np.clip(q + step * min(1, 10 / (np.abs(step).max() + 1e-9)), lim.lo[:5], lim.hi[:5])
        cost = np.linalg.norm(residual(q))
        if cost < best[0]:
            best = (cost, q.copy())
    return best[1], np.linalg.norm(residual(best[1])[:3])


def pick_and_place(seed):
    arm = SimArm(seed)
    cube = arm.d.body("cube").xpos.copy()
    mat = arm.d.body("cube").xmat.reshape(3, 3)
    yaw = np.arctan2(mat[1, 0], mat[0, 0])
    cup = arm.d.mocap_pos[0].copy()
    steps = [("above cube", cube + [0, 0, 0.07], 80), ("down", [*cube[:2], CUBE_HALF + 0.008], 80),
             ("close", None, 0), ("lift", cube + [0, 0, 0.11], 0), ("over cup", cup + [0, 0, 0.115], 0),
             ("lower", cup + [0, 0, 0.075], 0), ("open", None, 80), ("up", cup + [0, 0, 0.13], 80)]
    q, errors = arm.cmd.copy(), []
    for name, target, grip in steps:
        q[5] = grip
        if target is not None:
            q[:5], err = ik(arm, np.asarray(target), yaw if name in ("above cube", "down") else 0.0,
                        0.04 if name in ("above cube", "down") else 0.004)
            errors.append(round(float(err) * 1000))
        status = arm.move(q, 45)
        if status != "ok":
            return False, f"{name}: {status}"
    s = arm.score()
    return s["success"], f"ik errors mm {errors}, cube {s['cube']} cup {s['cup']}"


def test_limits():
    arm = SimArm(0)
    before = arm.joints()
    for goal in ([0, 60, 60, 60, 0, 50], [0, -60, 45, 70, 0, 150], [np.nan, -60, 45, 70, 0, 50]):
        status = arm.move(goal)
        assert status.startswith("refused"), (goal, status)
    assert np.abs(arm.joints() - before).max() < 0.5
    print("limits: refused table hit, over-range gripper and NaN")


def test_sandbox():
    code = """
import os, socket
for path in ["/dev/ttyACM0", "/dev/video0", "SIM_PY", "/child.py"]:
    print(os.path.basename(path), os.path.exists(path))
try:
    socket.create_connection(("1.1.1.1", 443), 2); print("NETWORK")
except OSError:
    print("no network")
import mujoco; print("model joints", mujoco.MjModel.from_xml_path(arm.MODEL_PATH).njnt)
print(arm.joints()["elbow_flex"])
""".replace("SIM_PY", str(Path(__file__).resolve().parent / "sim.py"))
    with tempfile.TemporaryDirectory() as work:
        out = sandbox.run(code, Path(work), lambda msg: {j: 1.5 for j in JOINTS})
    print(out)
    assert "ttyACM0 False" in out and "video0 False" in out and "sim.py False" in out
    assert "no network" in out and "model joints 6" in out and "1.5" in out


if __name__ == "__main__":
    test_limits()
    test_sandbox()
    results = [pick_and_place(seed) for seed in range(8)]
    for seed, (ok, info) in enumerate(results):
        print(seed, "PASS" if ok else "FAIL", info)
    print(sum(ok for ok, _ in results), "of", len(results), "scripted pick-and-place runs succeeded")
