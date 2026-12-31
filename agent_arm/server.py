"""MCP server: let Claude control the arm with as little built in as possible.

Tools: look, get_joints, move_joints, and (AGENT_ARM_CODE=1) run_code. No inverse kinematics, no object
detection, no skills. Simulation only for now.

Environment: AGENT_ARM_CODE (default 1), AGENT_ARM_SEED, AGENT_ARM_RUN (log folder),
AGENT_ARM_WORK (run_code's folder), AGENT_ARM_TRIAL=1
(no reset tool). A file named STOP next to this script refuses all motion."""

import atexit
import base64
import json
import os
import signal
import sys
import time
from pathlib import Path

import cv2
import numpy as np
from mcp.server.mcpserver import Image, MCPServer

import sandbox
from safety import JOINTS, MAX_SPEED
from sim import CAMERAS, SimArm

HERE = Path(__file__).resolve().parent
CODE = os.environ.get("AGENT_ARM_CODE", "1") == "1"
TRIAL = os.environ.get("AGENT_ARM_TRIAL") == "1"
RUN = Path(os.environ.get("AGENT_ARM_RUN") or HERE / "runs" / time.strftime("%Y%m%d_%H%M%S")).resolve()
WORK = Path(os.environ.get("AGENT_ARM_WORK") or RUN / "work").resolve()  # what run_code may write
WORK.mkdir(parents=True, exist_ok=True)

calls = {"look": 0, "move": 0, "run_code": 0}
video = None


def on_frame(sim):
    global video
    if video is None:
        video = cv2.VideoWriter(str(RUN / "trial.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 10, (640, 480))
    video.write(cv2.cvtColor(sim.image("side"), cv2.COLOR_RGB2BGR))


arm = SimArm(seed=int(os.environ.get("AGENT_ARM_SEED", "0")))
arm.on_frame = on_frame


def log(**entry):
    with open(RUN / "log.jsonl", "a") as f:
        f.write(json.dumps({"t": round(time.time(), 2), **entry}) + "\n")
    (RUN / "result.json").write_text(json.dumps({**arm.score(), "calls": calls, "code_tool": CODE}))


def close():
    if video is not None:
        video.release()


def quit_now(*_):
    close()  # the client kills the server soon after asking; a normal exit can be too slow
    os._exit(0)


atexit.register(close)
signal.signal(signal.SIGTERM, quit_now)
signal.signal(signal.SIGINT, quit_now)


def jdict(q) -> dict:
    return {j: round(float(v), 1) for j, v in zip(JOINTS, q)}


def do_move(goal: dict, speed: float) -> str:
    unknown = set(goal) - set(JOINTS)
    if unknown:
        return f"refused, nothing moved: unknown joints {sorted(unknown)}; joints are {JOINTS}"
    q = arm.cmd.copy()
    for name, v in goal.items():
        q[JOINTS.index(name)] = float(v)
    status = arm.move(q, speed, stop=(HERE / "STOP").exists)
    calls["move"] += 1
    log(tool="move", goal=goal, speed=speed, status=status, joints=jdict(arm.joints()))
    return status


INSTRUCTIONS = f"""A real-style 5-joint SO-101 arm with a gripper on a table, currently SIMULATED.
Joints in degrees: {', '.join(JOINTS[:5])}; gripper is 0 (closed) to 100 (open). Cameras: 'wrist' (on the
arm, next to the gripper) and 'side' (fixed). Moves are straight lines in joint space, at most {MAX_SPEED:.0f}
deg/s, and are refused if a joint limit or the table would be hit. Nothing else is built in."""

mcp = MCPServer("agent-arm", instructions=INSTRUCTIONS)


@mcp.tool()
async def look(cameras: list[str] = CAMERAS) -> list:
    """Take a 640x480 picture from each named camera ('wrist', 'side')."""
    out = []
    for name in cameras:
        ok, jpg = cv2.imencode(".jpg", cv2.cvtColor(arm.image(name), cv2.COLOR_RGB2BGR))
        out += [f"camera {name}:", Image(data=jpg.tobytes(), format="jpeg")]
    calls["look"] += 1
    log(tool="look", cameras=cameras)
    return out


@mcp.tool()
async def get_joints() -> dict:
    """Measured joint angles (degrees; gripper 0-100) and the allowed range of each."""
    return {"joints": jdict(arm.joints()),
            "limits": {j: [round(float(a), 1), round(float(b), 1)]
                       for j, a, b in zip(JOINTS, arm.limits.lo, arm.limits.hi)}}


@mcp.tool()
async def move_joints(goal: dict[str, float], speed: float = 30.0) -> str:
    """Move the named joints to these targets together; unnamed joints stay. speed is degrees per second.
    With the gripper closing on an object, the measured gripper value stays above the target."""
    status = do_move(goal, speed)
    return f"{status}. joints now: {jdict(arm.joints())}"


if CODE:
    @mcp.tool()
    async def run_code(code: str) -> list:
        """Run Python in a sandbox (numpy, cv2, mujoco available; no network or devices; 180 s limit).
        A global `arm` offers: arm.joints() -> dict; arm.move({joint: deg, ...}, speed=30) -> status;
        arm.look('wrist'|'side') -> RGB array 480x640x3; arm.show(rgb_array, label) to see an image
        (at most 4 per call); arm.MODEL_PATH, the robot's MuJoCo file (the arm only, not the scene).
        Files you write in /work stay for later calls and modules there can be imported.
        print() what you want to know."""
        shown = []

        def handle(msg):
            if msg["op"] == "joints":
                return jdict(arm.joints())
            if msg["op"] == "move":
                return do_move(msg["goal"], msg["speed"])
            if msg["op"] == "look":
                img = arm.image(msg["camera"])
                return {"shape": img.shape, "data": base64.b64encode(img.tobytes()).decode()}
            if msg["op"] == "show":
                if len(shown) >= 4:
                    raise ValueError("at most 4 images per call")
                img = np.frombuffer(base64.b64decode(msg["data"]), np.uint8).reshape(msg["shape"])
                if img.ndim == 3:
                    img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
                h, w = img.shape[:2]
                if max(h, w) > 960:
                    img = cv2.resize(img, None, fx=960 / max(h, w), fy=960 / max(h, w))
                shown.append((str(msg["label"])[:80], cv2.imencode(".jpg", img)[1].tobytes()))
                return None
            raise ValueError("unknown operation")

        calls["run_code"] += 1
        (RUN / f"code_{calls['run_code']:03d}.py").write_text(code)
        output = sandbox.run(code, WORK, handle)
        log(tool="run_code", n=calls["run_code"], output=output[-1000:])
        out = [output or "(no output)"]
        for label, jpg in shown:
            out += [label, Image(data=jpg, format="jpeg")]
        return out


if not TRIAL:
    @mcp.tool()
    async def reset_scene(seed: int) -> str:
        """Simulation only: new cube and cup positions, arm back to the start pose."""
        arm.reset(seed)
        log(tool="reset", seed=seed)
        return "scene reset"


if __name__ == "__main__":
    log(tool="start")
    mcp.run()
    quit_now()
