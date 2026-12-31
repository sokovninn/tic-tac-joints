"""Noughts and crosses in simulation, joints only. The arm holds a marker; Claude plays X with cameras and
joint moves, a small program plays O. The board is already drawn.

    .venv/bin/python ttt.py play            # one game, a fresh headless Claude (uses your plan)
    .venv/bin/python ttt.py serve           # the MCP server itself
"""

import argparse
import json
import os
import random
import signal
import time
from pathlib import Path

import cv2
import mujoco
import numpy as np

import headless
import sim
from safety import JOINTS, Limits

HERE = Path(__file__).resolve().parent
ARM = JOINTS[:5]
PEN_TIP = np.array([-0.008, 0.0, -0.160])  # in the gripper frame
GRIP = 8.0  # closed on the marker
INK_Z = 0.001  # the marker leaves ink when its tip is at or below this height
PEN_MIN_Z = -0.008  # the marker gives a little; it may not be pushed further than this
CENTRE, CELL = np.array([0.28, 0.0]), 0.035
LINES = [(0, 1, 2), (3, 4, 5), (6, 7, 8), (0, 3, 6), (1, 4, 7), (2, 5, 8), (0, 4, 8), (2, 4, 6)]
NAMES = ["top left", "top middle", "top right", "middle left", "centre", "middle right",
         "bottom left", "bottom middle", "bottom right"]  # "top" is further from the arm, "left" is +y


def cell_centre(i):
    return CENTRE + np.array([(1 - i // 3) * CELL, (1 - i % 3) * CELL])


def cell_of(xy):
    row = int(np.floor((CENTRE[0] + 1.5 * CELL - xy[0]) / CELL))
    col = int(np.floor((CENTRE[1] + 1.5 * CELL - xy[1]) / CELL))
    return row * 3 + col if 0 <= row < 3 and 0 <= col < 3 else None


def board_strokes():
    h = 1.5 * CELL
    out = []
    for k in (-0.5 * CELL, 0.5 * CELL):
        out.append([CENTRE + [k, -h], CENTRE + [k, h]])
        out.append([CENTRE + [-h, k], CENTRE + [h, k]])
    return out


def extra(spec):
    g = spec.body("gripper")
    g.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, size=[0.004, 0, 0], fromto=[*(PEN_TIP + [0, 0, 0.09]),
               *(PEN_TIP + [0, 0, 0.004])], rgba=[0.1, 0.1, 0.1, 1], contype=0, conaffinity=0, mass=0.01)
    pos = np.array([0.46, -0.14, 0.30])
    spec.worldbody.add_camera(name="webcam", pos=pos, xyaxes=sim.look_at(pos, [*CENTRE, 0], [1, 0, 0]), fovy=40)
    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.09, 0.11, 0.0001], pos=[*CENTRE, 0],
                            rgba=[0.97, 0.97, 0.95, 1], contype=0, conaffinity=0)


class PenLimits(Limits):
    def tip(self, q):
        self.lowest_m(q)
        g = self.m.body("gripper").id
        return self.d.xpos[g] + self.d.xmat[g].reshape(3, 3) @ PEN_TIP

    def check_path(self, start, goal):
        refused = super().check_path(start, goal)
        if refused:
            return refused
        floor = min(PEN_MIN_Z, self.tip(start)[2])
        for f in np.linspace(0, 1, 2 + int(np.abs(np.subtract(goal, start)).max() / 2)):
            if self.tip(np.add(start, np.subtract(goal, start) * f))[2] < floor - 3e-4:
                return "the marker would be pushed too hard into the table"
        return None


class PenArm(sim.SimArm):
    CAMERAS = ["webcam", "wrist"]

    def __init__(self, on_frame=None):
        base = sim.build

        def build():  # the pick-and-place scene plus marker, paper and webcam
            original = mujoco.MjSpec.compile

            def compile_with_extra(spec):
                extra(spec)
                return original(spec)

            mujoco.MjSpec.compile = compile_with_extra
            try:
                return base()
            finally:
                mujoco.MjSpec.compile = original

        self.ink = [(s, "board") for s in board_strokes()]  # (points, who)
        self.pen_down = False
        sim.build = build
        try:
            super().__init__(0, on_frame)
        finally:
            sim.build = base
        self.limits = PenLimits()

    def reset(self, seed):
        mujoco.mj_resetData(self.m, self.d)
        adr = self.m.joint(self.m.body("cube").jntadr[0]).qposadr[0]
        self.d.qpos[adr : adr + 7] = [-0.6, 0, sim.CUBE_HALF, 1, 0, 0, 0]  # put the toys away
        self.d.mocap_pos[0] = [-0.7, 0, 0]
        self.cmd = np.array([*sim.HOME[:5], GRIP])
        self.limits = Limits()
        self.d.qpos[self.qadr] = self.limits.to_rad(self.cmd)
        self.d.ctrl[self.act] = self.limits.to_rad(self.cmd)
        self._advance(0.5)

    def tip(self):
        g = self.m.body("gripper").id
        return self.d.xpos[g] + self.d.xmat[g].reshape(3, 3) @ PEN_TIP

    def _advance(self, seconds):
        for _ in range(max(1, round(seconds * sim.RATE_HZ))):
            for _ in range(round(1 / sim.RATE_HZ / self.m.opt.timestep)):
                mujoco.mj_step(self.m, self.d)
            tip = self.tip()
            if tip[2] <= INK_Z:
                if not self.pen_down:
                    self.ink.append(([tip[:2].copy()], "arm"))
                    self.pen_down = True
                elif np.linalg.norm(tip[:2] - self.ink[-1][0][-1]) > 0.001:
                    self.ink[-1][0].append(tip[:2].copy())
            else:
                self.pen_down = False
            self._ticks += 1
            if self.on_frame and self._ticks % 3 == 0:
                self.on_frame(self)

    def image(self, camera):
        if camera not in self.CAMERAS:
            raise ValueError(f"no camera {camera!r}; there are {self.CAMERAS}")
        if self._renderer is None:
            self._renderer = mujoco.Renderer(self.m, *sim.SIZE, max_geom=20000)
        self._renderer.update_scene(self.d, camera=camera)
        scene = self._renderer.scene
        colors = {"board": [0.1, 0.1, 0.1, 1], "arm": [0.05, 0.05, 0.3, 1], "O": [0.1, 0.5, 0.8, 1]}
        for points, who in self.ink:
            for a, b in zip(points, points[1:] if len(points) > 1 else points):
                if scene.ngeom >= scene.maxgeom:
                    break
                geom = scene.geoms[scene.ngeom]
                mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3),
                                    np.zeros(9), np.array(colors[who], np.float32))
                mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.0009,
                                     np.array([*a, 0.0004]), np.array([*(b + 1e-5), 0.0004]))
                scene.ngeom += 1
        return self._renderer.render().copy()

    def paper_png(self, path):
        """Straight-down view of the ink alone, for people."""
        size, span = 600, 0.16
        img = np.full((size, size, 3), 250, np.uint8)
        px = lambda p: (int(size / 2 - (p[1] - CENTRE[1]) / span * size), int(size / 2 - (p[0] - CENTRE[0]) / span * size))
        for points, who in self.ink:
            color = {"board": (40, 40, 40), "arm": (120, 20, 20), "O": (200, 130, 30)}[who]
            for a, b in zip(points, points[1:] if len(points) > 1 else points):
                cv2.line(img, px(a), px(b), color, 4, cv2.LINE_AA)
        cv2.imwrite(str(path), img)


def winner(board):
    return next((board[a] for a, b, c in LINES if board[a] and board[a] == board[b] == board[c]), None)


def best_o(board, rng):
    def score(b, me):
        if winner(b):
            return -1
        free = [i for i in range(9) if not b[i]]
        return max((-score(b[:i] + [me] + b[i + 1 :], "X" if me == "O" else "O") for i in free), default=0)

    free = [i for i in range(9) if not board[i]]
    if rng.random() < 0.25:
        return rng.choice(free)
    return max(free, key=lambda i: (-score(board[:i] + ["O"] + board[i + 1 :], "X"), rng.random()))


class Game:
    def __init__(self, arm, seed):
        self.arm, self.rng = arm, random.Random(seed)
        self.board = [None] * 9
        self.seen = len(arm.ink)
        self.turns, self.result = [], None

    def end_turn(self):
        if self.result:
            return f"The game is over: {self.result}."
        new = [np.array(p) for p, who in self.arm.ink[self.seen :] if who == "arm"]
        length = {}
        for s in new:
            for a, b in zip(s, s[1:]):
                i = cell_of((a + b) / 2)
                length[i] = length.get(i, 0) + np.linalg.norm(b - a)
        cells = [i for i in range(9) if length.get(i, 0) > 0.012]
        total = sum(length.values())
        if not cells:
            return "Referee: I see no new mark inside a cell. Draw your X, then call end_turn again."
        cell = max(cells, key=lambda i: length[i])
        if self.board[cell]:
            return f"Referee: your new ink is mostly in a taken cell ({NAMES[cell]}). Draw in an empty one."
        self.seen = len(self.arm.ink)
        self.board[cell] = "X"
        self.turns.append({"x_cell": NAMES[cell], "ink_mm": round(total * 1000),
                           "share_in_cell": round(float(length[cell] / total), 2)})
        if winner(self.board):
            self.result = "X wins (you)"
        elif all(self.board):
            self.result = "draw"
        else:
            o = best_o(self.board, self.rng)
            self.board[o] = "O"
            t = np.linspace(0, 2 * np.pi, 40)
            c = cell_centre(o)
            self.arm.ink.append(([c + 0.3 * CELL * np.array([np.cos(a), np.sin(a)]) for a in t], "O"))
            self.seen = len(self.arm.ink)
            self.turns[-1]["o_cell"] = NAMES[o]
            if winner(self.board):
                self.result = "O wins (the other player)"
            elif all(self.board):
                self.result = "draw"
        if self.result:
            return f"Game over: {self.result}. Lift the marker off the paper."
        return "The other player has drawn an O. Look at the paper; it is your turn."


INSTRUCTIONS = """A SIMULATED 5-joint SO-101 arm holds a marker in its closed gripper. On the table is a sheet of
paper with a noughts and crosses board already drawn. Joints in degrees: shoulder_pan, shoulder_lift,
elbow_flex, wrist_flex, wrist_roll. Cameras: 'webcam' (fixed, looks down at the paper at an angle) and
'wrist' (on the arm). The marker writes only while its tip touches the paper; nothing tells you the tip's
height except the pictures. Pressing a few millimetres too far is tolerated, much further is refused."""


def serve():
    from mcp.server.mcpserver import Image, MCPServer

    run = Path(os.environ.get("AGENT_ARM_RUN") or HERE / "runs" / f"ttt_{time.strftime('%Y%m%d_%H%M%S')}").resolve()
    run.mkdir(parents=True, exist_ok=True)
    video = None

    def on_frame(a):
        nonlocal video
        if video is None:
            video = cv2.VideoWriter(str(run / "game.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 10, (640, 480))
        video.write(cv2.cvtColor(a.image("webcam"), cv2.COLOR_RGB2BGR))

    arm = PenArm()
    arm.on_frame = on_frame
    game = Game(arm, int(os.environ.get("AGENT_ARM_SEED", "0")))

    def log(**entry):
        with open(run / "log.jsonl", "a") as f:
            f.write(json.dumps({"t": round(time.time(), 2), **entry}) + "\n")
        (run / "result.json").write_text(json.dumps({"result": game.result, "board": game.board, "turns": game.turns}))
        arm.paper_png(run / "paper.png")

    def quit_now(*_):
        if video is not None:
            video.release()
        os._exit(0)

    signal.signal(signal.SIGTERM, quit_now)
    signal.signal(signal.SIGINT, quit_now)
    mcp = MCPServer("agent-arm", instructions=INSTRUCTIONS)

    def joints():
        return {j: round(float(v), 2) for j, v in zip(ARM, arm.joints())}

    def pictures(cameras):
        out = []
        for name in cameras:
            jpg = cv2.imencode(".jpg", cv2.cvtColor(arm.image(name), cv2.COLOR_RGB2BGR))[1]
            out += [f"camera {name}:", Image(data=jpg.tobytes(), format="jpeg")]
        return out

    @mcp.tool()
    async def look(cameras: list[str] = PenArm.CAMERAS) -> list:
        """Take a 640x480 picture from each named camera ('webcam', 'wrist')."""
        log(tool="look", cameras=cameras)
        return pictures(cameras)

    @mcp.tool()
    async def get_joints() -> dict:
        """Measured joint angles in degrees and the allowed range of each."""
        return {"joints": joints(), "limits": {j: [round(float(a), 1), round(float(b), 1)]
                                               for j, a, b in zip(ARM, arm.limits.lo, arm.limits.hi)}}

    @mcp.tool()
    async def move_joints(waypoints: list[dict[str, float]], speed: float = 20.0) -> str:
        """Go through the waypoints in order. Each names target angles for some joints (others stay); between
        waypoints the joints move together in a straight line in joint space. speed is degrees per second.
        It stops at the first waypoint that is refused."""
        status, done = "ok", 0
        for w in waypoints:
            if set(w) - set(ARM):
                status = f"refused: unknown joints {sorted(set(w) - set(ARM))}"
                break
            q = arm.cmd.copy()
            for name, v in w.items():
                q[ARM.index(name)] = v
            status = arm.move(q, speed)
            if status != "ok":
                break
            done += 1
        log(tool="move", waypoints=waypoints, speed=speed, status=status, done=done)
        return f"{status} ({done} of {len(waypoints)} waypoints). joints now: {joints()}"

    @mcp.tool()
    async def end_turn() -> str:
        """Call when your X is finished and the marker is off the paper. The other player then draws an O."""
        reply = game.end_turn()
        log(tool="end_turn", reply=reply)
        return reply

    log(tool="start")
    mcp.run()
    quit_now()


def play(model, seed, timeout):
    run = HERE / "runs" / f"ttt_{time.strftime('%Y%m%d_%H%M%S')}"
    run.mkdir(parents=True)
    task = ("Play a game of noughts and crosses as X with the robot arm, you move first. Draw each X inside "
            "an empty cell, lift the marker, call end_turn, and continue until the game is over. Try to win. "
            "Avoid stray marks. At the end answer with two sentences on how it went.")
    print(run, flush=True)
    t0 = time.time()
    r, timed_out = headless.run(run, ["ttt.py", "serve"], {"AGENT_ARM_RUN": str(run), "AGENT_ARM_SEED": str(seed)}, task,
                                "You control a robot arm through tools. You work alone; nobody will answer questions.",
                                model, timeout)
    if timed_out:
        print("timeout")
    if r:
        print(r.get("result"), "\nturns", r.get("num_turns"), "usd at API prices", r.get("total_cost_usd"))
    print("seconds", round(time.time() - t0))
    print((run / "result.json").read_text())


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("what", choices=["serve", "play"])
    ap.add_argument("--model", default="claude-opus-5-6")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--timeout", type=float, default=2400)
    a = ap.parse_args()
    serve() if a.what == "serve" else play(a.model, a.seed, a.timeout)
