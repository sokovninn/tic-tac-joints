"""Claude on the REAL arm, with cameras, joint moves, waiting and a voice, and nothing that knows the task.
`play` asks it for noughts and crosses: the board is drawn by hand, the person draws O.

    .venv/bin/python real.py check   # read joints and take pictures; nothing moves
    .venv/bin/python real.py play    # MOVES THE ARM. It must be resting. Ctrl-C or `touch STOP` to stop
                                     # --code: Claude may write and keep its own programs
                                     # --record: save both cameras and the motion
    .venv/bin/python real.py park    # back to the resting pose, then motors off

Angles given to Claude are model degrees (LeRobot degrees + offset from the calibration file)."""

import argparse
import base64
import glob
import json
import os
import queue
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

import headless
import sandbox
import stats
import timing
from safety import Limits
from ttt import ARM, HERE, PenLimits

PORT = os.environ.get("ARM_PORT", "/dev/ttyACM0")  # the follower; a /dev/serial/by-id/... path survives reboots
ROBOT_ID = "lerobot_follower"
CALIB = Path.home() / f".cache/huggingface/lerobot/calibration/robots/so_follower/{ROBOT_ID}.json"
PAPER = HERE.parent / "solver_arm" / "paper_calibration.json"  # measured by touch (solver_arm/calibrate_paper.py); only read
# names under /dev/v4l/by-id/, wildcards allowed
CAMERAS = {"webcam": os.environ.get("ARM_WEBCAM", "*LifeCam*index0"),
           "wrist": os.environ.get("ARM_WRIST_CAM", "*USB_HD_Camera*index0")}
READY = [0.0, -60.0, 45.0, 70.0, 0.0]  # model degrees, well above the paper
RATE_HZ, MAX_SPEED = 30, 35.0
JPEG = [cv2.IMWRITE_JPEG_QUALITY, 85]  # half the default size; thin lines stay
WORK = HERE / "work_real"  # /work of run_code: Claude's own files, kept from game to game
CODE_S = 90  # longest run of one program
PEN_PUSH_M = 0.006  # the marker may be commanded this far below the measured paper plane
LAG_DEG = 10.0  # a joint this far behind its command: something is in the way
LOG = lambda *a: print(*a, file=sys.stderr, flush=True)


def offsets() -> np.ndarray:
    c = json.loads(CALIB.read_text())
    return np.array([((c[j]["range_min"] + c[j]["range_max"]) / 2 - 2047) * 360 / 4095 for j in ARM])


class RealLimits(PenLimits):
    def __init__(self):
        super().__init__()
        if not PAPER.exists():
            raise SystemExit(f"{PAPER} is missing: measure your own table first (solver_arm/calibrate_paper.py). "
                             "The limit on pressing into the paper depends on it.")
        pts = np.array(json.loads(PAPER.read_text())["corners_m"])
        self.plane = np.linalg.lstsq(np.c_[pts[:, :2], np.ones(len(pts))], pts[:, 2], rcond=None)[0]

    def depth(self, q) -> float:
        """How far the marker tip is below the paper, metres (negative: above it)."""
        tip = self.tip([*q[:5], 8])
        return float(self.plane @ [tip[0], tip[1], 1] - tip[2])

    def check(self, start, goal) -> str | None:
        refused = Limits.check_path(self, [*start, 8], [*goal, 8])
        if refused:
            return refused
        allowed = max(PEN_PUSH_M, self.depth(start))
        for f in np.linspace(0, 1, 2 + int(np.abs(np.subtract(goal, start)).max())):
            if self.depth(np.add(start, np.subtract(goal, start) * f)) > allowed + 3e-4:
                return "the marker would be pushed too hard into the paper"
        return None


def open_camera(name: str):
    found = glob.glob("/dev/v4l/by-id/" + CAMERAS[name])
    if not found:
        raise RuntimeError(f"camera {name!r} is not plugged in")
    cap = cv2.VideoCapture(found[0], cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    return cap


def picture(name: str) -> np.ndarray:
    cap = open_camera(name)
    try:
        for _ in range(8):  # let exposure settle and drop old frames
            ok, frame = cap.read()
        if not ok:
            raise RuntimeError(f"camera {name!r} gave no picture")
        return frame
    finally:
        cap.release()


class Recorder:
    """Writes one camera to a 30 fps mp4 in real time, whatever rate the camera delivers."""

    FPS = 30

    def __init__(self, path: Path):
        self.t0, self.written = time.time(), 0
        # its own session: Ctrl-C must not cut it off; it finishes the file when the pipe closes
        self.ffmpeg = subprocess.Popen(
            ["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", "640x480", "-r", str(self.FPS),
             "-i", "-", "-c:v", "libx264", "-preset", "veryfast", "-crf", "21", "-pix_fmt", "yuv420p",
             "-movflags", "+frag_keyframe+empty_moov", str(path)],
            stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)

    def add(self, frame: np.ndarray):
        try:
            while self.ffmpeg and self.written <= (time.time() - self.t0) * self.FPS:
                self.ffmpeg.stdin.write(frame.tobytes())
                self.written += 1
        except OSError as e:  # e.g. the disk is full: the game goes on without the recording
            LOG("recording stopped:", e)
            self.ffmpeg = None


class Feed(threading.Thread):
    """Keeps one camera open. `frame()` is immediate; live_<name>.jpg in the run folder feeds the viewer."""

    def __init__(self, name: str, run: Path, record: bool = False):
        super().__init__(daemon=True)
        self.recorder = Recorder(run / f"{name}.mp4") if record else None
        self.name, self.path, self.latest = name, run / f"live_{name}.jpg", (0.0, None)
        self.cap = open_camera(name)
        self.start()

    def run(self):
        written = 0.0
        while True:
            started = time.time()
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.1)
                continue
            self.latest = (started, frame)
            if self.recorder:
                self.recorder.add(frame)
            if started - written > 0.1:
                written = started
                tmp = self.path.with_suffix(".tmp.jpg")
                cv2.imwrite(str(tmp), frame)
                os.replace(tmp, self.path)

    def frame(self, after: float | None = None) -> np.ndarray:
        """A frame whose capture began after `after` (default: now), so it shows the arm where it is."""
        after = time.time() if after is None else after
        while self.latest[0] <= after:
            if time.time() > after + 5:
                raise RuntimeError(f"camera {self.name!r} stopped giving pictures")
            time.sleep(0.01)
        return self.latest[1]


class Voice:
    """Speaks queued lines one after another without holding up the arm."""

    def __init__(self):
        self.lines = queue.Queue()
        threading.Thread(target=self._talk, daemon=True).start()

    def say(self, text: str, wait: bool = False):
        if text and text.strip():
            self.lines.put(text.strip()[:120])
        if wait:
            self.lines.join()

    def _talk(self):
        while True:
            try:
                subprocess.run(["spd-say", "-w", "-r", "-10", "--", self.lines.get()], timeout=25,
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except (OSError, ValueError, subprocess.SubprocessError) as e:
                LOG("speech failed:", e)
            self.lines.task_done()


class RealArm:
    """`configure` sets up the motors and MUST only be used with the arm resting: it drops torque briefly."""

    def __init__(self, configure: bool):
        from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

        self.robot = SO101Follower(SO101FollowerConfig(port=PORT, id=ROBOT_ID))
        for attempt in range(4):
            try:
                if configure:
                    self.robot.connect(calibrate=False)
                else:
                    self.robot.bus.connect()
                if not self.robot.is_calibrated:
                    raise SystemExit("motor calibration does not match the follower: wrong arm on this port?")
                break
            except (ConnectionError, RuntimeError) as e:
                LOG("connect failed:", e)
                if self.robot.bus.is_connected:
                    self.robot.bus.disconnect(False)
                if attempt == 3:
                    raise
                time.sleep(0.5)
        self.off = offsets()
        self.limits = RealLimits()
        self.cmd = self.joints()
        self.trace = None  # a file that gets every command, when recording

    def joints(self) -> np.ndarray:
        for attempt in range(3):
            try:
                obs = self.robot.get_observation()
                return np.array([obs[f"{j}.pos"] for j in ARM]) + self.off
            except ConnectionError:
                if attempt == 2:
                    raise
                time.sleep(0.05)

    def _send(self, q):
        self.robot.send_action({f"{j}.pos": float(v) for j, v in zip(ARM, q - self.off)})  # gripper untouched
        self.cmd = q
        if self.trace:
            self.trace.write(",".join(f"{v:.3f}" for v in (time.time(), *q)) + "\n")

    def ramp(self, goal, speed) -> str:
        """Straight line in joint space, watching for STOP and for a blocked joint. No limit check."""
        start, goal = self.cmd.copy(), np.array(goal, float)
        steps = max(1, int(np.ceil(np.abs(goal - start).max() / speed * RATE_HZ)))
        for i in range(1, steps + 1):
            t0 = time.perf_counter()
            if (HERE / "STOP").exists():
                return "stopped by the operator"
            self._send(start + (goal - start) * i / steps)
            if i % 3 == 0 or i == steps:
                measured = self.joints()
                if np.abs(measured - self.cmd).max() > LAG_DEG:
                    self._send(measured)
                    return "stopped early: the arm is pushing against something; it now holds where it is"
            time.sleep(max(0.0, 1 / RATE_HZ - (time.perf_counter() - t0)))
        return "ok"

    def move(self, goal, speed, settle=True) -> str:
        refused = self.limits.check(self.cmd, goal)
        if refused:
            return f"refused, nothing moved: {refused}"
        status = self.ramp(goal, float(np.clip(speed, 1, MAX_SPEED)))
        if not settle:
            return status
        before, quiet = self.joints(), 0
        for _ in range(15):  # until it rests: two readings in a row without change, at most 0.5 s
            time.sleep(1 / RATE_HZ)
            now = self.joints()
            quiet = quiet + 1 if np.abs(now - before).max() < 0.15 else 0
            if quiet == 2:
                break
            before = now
        return status


INSTRUCTIONS = """A REAL 5-joint SO-101 arm holds a marker in its gripper, over a table. A person sits at the table.
Joints and their allowed degrees: {limits}. Cameras: 'webcam' (fixed) and 'wrist' (on the arm). The arm is soft:
under gravity it hangs some millimetres below its command, and it lags when the marker drags. Nothing tells you
the marker's height except the pictures, and nothing watches the scene for you: what happened is yours to judge
from the pictures. Every tool returns the measured joints and fresh pictures. A person is waiting and each call
costs them seconds: keep reasoning short, prefer a quick move and a look over working things out at length, and
once you know what works put a whole action into one move_joints call (approach, strokes, lift and moving away
can be one list of waypoints, each with its own speed: about 30 deg/s in the air, at most 10 with the marker
on the paper). You have a voice: `say` arguments are spoken aloud."""
CODE_INSTRUCTIONS = """
run_code lets you compute instead of working things out in your head. Save what is worth reusing in /work: it is
kept for later calls and later sessions. The setup may have shifted since a file was written, so check against
the pictures and correct it."""


def serve():
    code_mode = os.environ.get("AGENT_ARM_CODE") == "1"
    from typing import Literal

    from mcp.server.mcpserver import Image, MCPServer

    run = Path(os.environ["AGENT_ARM_RUN"])
    arm = RealArm(configure=True)
    (run / "rest.json").write_text(json.dumps(arm.cmd.tolist()))
    record = os.environ.get("AGENT_ARM_RECORD") == "1"
    feeds = {name: Feed(name, run, record) for name in CAMERAS}
    voice = Voice()
    if record:
        arm.trace = open(run / "motion.csv", "w", buffering=1)
        voice.say("Recording.")  # heard by a phone filming the game: lines the videos up
        (run / "recording.json").write_text(json.dumps({"said_recording": time.time(), **{n: f.recorder.t0 for n, f in feeds.items()}}))
    LOG("to the ready pose:", arm.ramp(READY, 15.0))  # from the resting pose, which is outside the normal limits

    def begin(tool, say=""):
        with open(run / "log.jsonl", "a") as f:
            f.write(json.dumps({"t": round(time.time(), 2), "tool": tool, "phase": "begin"}) + "\n")
        voice.say(say)
        return time.time()

    def result(tool, start, text="", cameras=tuple(CAMERAS), **entry):
        """What every tool gives back: the measured joints and a picture taken now from each camera."""
        joints = {j: round(float(v), 1) for j, v in zip(ARM, arm.joints())}
        out = [f"{text}joints now: {joints}"]
        for name in cameras:
            jpg = cv2.imencode(".jpg", feeds[name].frame(), JPEG)[1].tobytes()
            out += [f"camera {name}:", Image(data=jpg, format="jpeg")]
        with open(run / "log.jsonl", "a") as f:
            f.write(json.dumps({"t": round(time.time(), 2), "tool": tool, "start": start, **entry}) + "\n")
        return out

    limits = ", ".join(f"{j} {int(lo)}..{int(hi)}" for j, lo, hi in zip(ARM, arm.limits.lo, arm.limits.hi))
    mcp = MCPServer("agent-arm", instructions=INSTRUCTIONS.format(limits=limits) + (CODE_INSTRUCTIONS if code_mode else ""))
    # The tools block while they work, so calls made together still run one after another.

    def go(goal: dict, speed: float, settle: bool = True) -> str:
        unknown = set(goal) - set(ARM)
        if unknown:
            return f"refused: unknown joints {sorted(unknown)}"
        q = arm.cmd.copy()
        for name, v in goal.items():
            q[ARM.index(name)] = v
        return arm.move(q, speed, settle)

    @mcp.tool()
    async def look(cameras: list[Literal[tuple(CAMERAS)]] = list(CAMERAS)) -> list:
        """A 640x480 picture from each named camera, and the measured joint angles."""
        return result("look", begin("look"), cameras=cameras)

    @mcp.tool()
    async def move_joints(waypoints: list[dict[str, float]], speed: float = 30.0, say: str = "") -> list:
        """Go through the waypoints in order. Each names target angles for some joints (the others stay) and may
        have its own "speed"; between waypoints the joints move together in a straight line in joint space.
        speed is degrees per second, at most 35. The move ends early at a waypoint that is refused (a joint limit,
        or the marker pushed far into the table) or where the arm is blocked. Returns pictures taken after the
        move. `say` is spoken aloud as the move starts."""
        start = begin("move", say)
        status, done = "ok", 0
        for w in waypoints:
            status = go({k: v for k, v in w.items() if k != "speed"}, w.get("speed", speed))
            if status != "ok":
                break
            done += 1
        return result("move", start, f"{status} ({done} of {len(waypoints)} waypoints). ", moving=round(time.time() - start, 2),
                      waypoints=waypoints, speed=speed, status=status, done=done)

    @mcp.tool()
    async def wait(seconds: float = 2.0, say: str = "") -> list:
        """Do nothing for `seconds` (at most 3), then return pictures: this is how to give the person time.
        Nothing reports what happened meanwhile; compare the pictures yourself and wait again if the person
        has not finished. Wait with the arm out of the way. `say` is spoken first."""
        start = begin("wait", say)
        time.sleep(float(np.clip(seconds, 0, 3)))
        return result("wait", start, seconds=seconds)

    @mcp.tool()
    async def say(text: str) -> str:
        """Speak one short line aloud; returns when it has been said."""
        start = begin("say")
        voice.say(text, wait=True)
        result("say", start, cameras=())
        return "said"

    if code_mode:
        @mcp.tool()
        async def run_code(code: str, say: str = "") -> list:
            """Run Python in a sandbox (numpy as np, cv2, mujoco; no scipy; no network, no devices; at most 90 s). `arm` offers:
            arm.joints() -> {joint: degrees}, measured
            arm.move({joint: degrees, ...}, speed=30, settle=True): like one waypoint of move_joints. settle=False
              does not stop at the end, for a smooth path of many small moves. Raises RuntimeError if refused or
              stopped; after a blocked arm or an operator stop, no further move is accepted from this program.
            arm.look('webcam' or 'wrist') -> RGB array 480x640x3, taken now
            arm.show(rgb_array, label): look at an image yourself (at most 4 per call)
            arm.MODEL_PATH: MuJoCo file of the arm without the marker; its joints have the same names and zeros, in
              radians.
            Files in /work are kept and modules there can be imported. Returns what was printed, then pictures
            taken at the end. `say` is spoken aloud at the start."""
            start = begin("code", say)
            shown, moving, moves, halted = [], 0.0, 0, None

            def handle(msg):
                nonlocal moving, moves, halted
                if msg["op"] == "joints":
                    return {j: round(float(v), 2) for j, v in zip(ARM, arm.joints())}
                if msg["op"] == "move":
                    if halted:
                        raise RuntimeError(f"no more moves in this program: {halted}")
                    t0 = time.time()
                    status = go(msg["goal"], msg["speed"], msg["settle"])
                    moving += time.time() - t0
                    if status.startswith("stopped"):
                        halted = status
                    if status != "ok":
                        raise RuntimeError(status)
                    moves += 1
                    return status
                if msg["op"] == "look":
                    img = cv2.cvtColor(feeds[msg["camera"]].frame(), cv2.COLOR_BGR2RGB)
                    return {"shape": img.shape, "data": base64.b64encode(img.tobytes()).decode()}
                if msg["op"] == "show":
                    if len(shown) >= 4:
                        raise ValueError("at most 4 images per call")
                    img = np.frombuffer(base64.b64decode(msg["data"]), np.uint8).reshape(msg["shape"])
                    if img.ndim == 3:
                        img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
                    scale = min(1.0, 960 / max(img.shape[:2]))
                    img = cv2.resize(img, None, fx=scale, fy=scale) if scale < 1 else img
                    shown.append((str(msg["label"])[:80], cv2.imencode(".jpg", img, JPEG)[1].tobytes()))
                    return None
                raise ValueError("unknown operation")

            number = len(list(run.glob("code_*.py"))) + 1
            (run / f"code_{number:03d}.py").write_text(code)
            printed = sandbox.run(code, WORK, handle, CODE_S)
            out = result("code", start, f"{printed or '(nothing printed)'}\n", moving=round(moving, 2), moves=moves, n=number,
                         halted=halted, printed=printed[-1000:])
            for label, jpg in shown:
                out += [f"shown: {label}", Image(data=jpg, format="jpeg")]
            return out

    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: os._exit(0))  # motors stay on and hold; `park` brings the arm down
    mcp.run()
    os._exit(0)


def park(rest_file: Path):
    arm = RealArm(configure=False)  # no torque switching while the arm is up
    rest = np.array(json.loads(rest_file.read_text()))
    for goal in (READY, rest):
        status = arm.ramp(goal, 15.0)
        if status != "ok":
            print("park:", status, "- motors left on")
            arm.robot.bus.disconnect(False)
            return
    time.sleep(0.5)
    arm.robot.disconnect()
    print("parked, motors off")


def saved_files() -> str:
    """Claude's files from earlier games, for the prompt, so that it need not spend a turn reading them."""
    parts, room = [], 12000
    # no links: a program could point one at any file of yours, and it would be sent to the model
    for f in sorted(f for f in WORK.rglob("*") if f.is_file() and not f.is_symlink() and "__pycache__" not in f.parts
                    and f.resolve().is_relative_to(WORK.resolve())):
        name = f"/work/{f.relative_to(WORK)}"
        text = f.read_text(errors="replace") if f.suffix in (".py", ".md", ".txt", ".json") else None
        if text is None or len(text) > room:
            parts.append(f"{name} ({f.stat().st_size} bytes, not shown)")
        else:
            room -= len(text)
            parts.append(f"--- {name}\n{text}")
    return "\n\nYour files from earlier sessions:\n" + "\n".join(parts) if parts else "\n\n/work is empty."


def play(model, timeout, effort, code, fresh, record):
    if (HERE / "STOP").exists():
        raise SystemExit("remove the STOP file first")
    run = HERE / "runs" / f"real_{time.strftime('%Y%m%d_%H%M%S')}"
    run.mkdir(parents=True)
    task = ("Play a game of noughts and crosses as X with the robot arm against the person, you move first. "
            "Draw each X inside an empty cell of the board, lift the marker, move the arm out of the camera's "
            "way and wait for the person's O; continue until the game is over. Try to win. Tease the person with "
            "short playful trash talk through `say` (at most 12 words, about once a turn). Stop and say why if "
            "anything looks unsafe or the board is not reachable. At the end answer with two sentences on how "
            "it went.")
    if code:
        if fresh and WORK.exists():
            old = WORK.with_name(f"work_real_{time.strftime('%Y%m%d_%H%M%S')}")
            WORK.rename(old)
            print("earlier files moved to", old)
        WORK.mkdir(exist_ok=True)
        task += saved_files()
    print(run, flush=True)
    try:
        final, timed_out = headless.run(
            run, ["real.py", "serve"], {"AGENT_ARM_RUN": str(run), "AGENT_ARM_CODE": "1" if code else "0",
                                      "AGENT_ARM_RECORD": "1" if record else "0"}, task,
            "You control a real robot arm through tools. Nobody will answer questions. Act at once: do not deliberate "
            "or check your arithmetic. A rough answer now is better; the pictures show the result and you can correct "
            "it in the next step.", model, timeout,
            ("--include-partial-messages", "--effort", effort))
    except KeyboardInterrupt:
        print("stopped; the arm holds where it is. Support it, then: real.py park")
        return
    print("time is up" if timed_out else final.get("result"))
    print(stats.table([run]))
    print(timing.report(run))
    if (HERE / "STOP").exists():
        print("STOP is set; the arm holds where it is. Remove STOP, then: real.py park")
    elif (run / "rest.json").exists():
        time.sleep(1)
        park(run / "rest.json")


def check():
    arm = RealArm(configure=False)
    q = arm.cmd
    arm.robot.bus.disconnect(False)  # leave the motors as they were
    lim = arm.limits
    print("joints (model degrees):", dict(zip(ARM, q.round(1).tolist())))
    print(f"marker tip now {-lim.depth(q) * 1000:.0f} mm above the paper plane")
    print(f"at the ready pose {-lim.depth(READY) * 1000:.0f} mm above")
    low = min(lim.lowest_m([*(q + (np.array(READY) - q) * f), 8])[0] for f in np.linspace(0, 1, 50))
    deep = max(lim.depth(q + (np.array(READY) - q) * f) for f in np.linspace(0, 1, 50))
    print(f"way up to ready: lowest arm part {low * 1000:.0f} mm, marker at least {-deep * 1000:.0f} mm above paper")
    out = HERE / "runs" / "check"
    out.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out / "cameras.jpg"), np.hstack([picture(n) for n in CAMERAS]))
    print(out / "cameras.jpg")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("what", choices=["check", "play", "park", "serve"])
    ap.add_argument("--model", default="claude-sonnet-5-6")
    ap.add_argument("--effort", default="low", choices=["low", "medium", "high"], help="how much the model thinks")
    ap.add_argument("--code", action="store_true", help="play: Claude may also write programs and keep them in work_real/")
    ap.add_argument("--fresh", action="store_true", help="with --code: start without the programs from earlier games")
    ap.add_argument("--record", action="store_true", help="play: save both cameras as video and the arm's motion in the run folder")
    ap.add_argument("--timeout", type=float, default=1800)
    a = ap.parse_args()
    if a.what == "park":
        runs = sorted((HERE / "runs").glob("real_*/rest.json"))
        park(runs[-1]) if runs else print("no resting pose saved yet")
    else:
        {"check": check, "serve": serve, "play": lambda: play(a.model, a.timeout, a.effort, a.code, a.fresh, a.record)}[a.what]()
