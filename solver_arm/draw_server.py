"""MCP server that lets Claude draw on paper with the SO-101 arm.

Register it in Claude Code with mcp.example.json. Tools: preview, draw, status, stop, photo, and for
noughts and crosses (game.py): game_start, game_watch, game_end, and say for a spoken line.

A free drawing (draw) starts only after a person clicks "Draw it" in a window on this machine that shows the
exact drawing (approve_dialog.py). The model cannot give that approval. A game starts without the click since
30 Dec 2026, at the user's request: Claude checks the paper and that no hand is there, and the arm gives a
spoken warning first (GAME_CLICK brings the window back). Drawing runs in a worker thread so that
`stop` works while it is going; stop lifts the pen and returns the arm to rest. Motion is in motion.py:
the pen position is corrected from the measured joints every tick, and each lift ends when the pen is
measured clear of the paper (it gives up if that never happens). Every run is recorded in
runs/<name>_<time>_track.npz.

The game runs in the server (play) and
Claude makes the decisions (referee.py, on the subscription): whether the paper can be used and where the
board is, when the person has finished, what is fair, the arm's next move, when the game is over, what to
say, and whether a hand is in the way. This file carries that out. It refuses only what the arm cannot do
(draw in a cell that is taken), and has Claude look again when measured facts do not fit an answer (doubts).
Without Claude there is no game. A game left over from an earlier run of the server goes on only after a
new game_start.

DRAW_SERVER_TEST=1 replaces the arm, the camera and the approval window with stand-ins, for testing the
server without hardware. The click for free drawings cannot be skipped with the real arm.
"""

import asyncio
import atexit
import glob
import json
import os
import queue
import random
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
from mcp.server.mcpserver import Image, MCPServer

from arm import RATE_HZ, READY_TIP, PenArm, log
import game
from draw_strokes import LIFT_MM, plan
from motion import PenNotLifted, Tracker
from referee import BadAnswer, HandWatch, Player, RefereeError, turn_question
from paper import SIZE_MM, PaperMap, render, save_strokes

HERE = Path(__file__).parent
OUT = HERE / "runs"
TEST = os.environ.get("DRAW_SERVER_TEST") == "1"
WEBCAM = "/dev/v4l/by-id/" + os.environ.get("ARM_WEBCAM", "*LifeCam*index0")
SPEED_MM_S = 20.0
# Commanded pen lift between strokes. At the far corners of the drawing area the arm hangs up to 40 mm
# below its command, and with 40 mm of lift the pen was measured only 5 mm clear (29 Dec 2026).
LIFT_MM = max(LIFT_MM, 60.0)
STATE = OUT / "game_state.json"
PARK_DEG_S = 60.0  # joint speed between the rest pose and the paper
# Where the arm lies with its motors off: folded, with the wrist tilted up so that the marker hangs about 25 mm
# above the paper. The wrist holds that without power (test_rest.py, 30 Dec 2026); at 64-66 the marker touched.
REST_WRIST = 55.0
REST_POSE = np.array([-10.0, -97.0, 92.0, REST_WRIST, -88.0])
SAVED_GAME_HOURS = 6.0
CAMERA_MAP = OUT / ("camera_map_test.json" if TEST else "camera_map.json")  # where the last board was seen
MAX_STROKES, MAX_POINTS, MAX_LENGTH_MM = 60, 2000, 3000

mcp = MCPServer(
    "robot-drawing",
    instructions=(
        "Draws on paper with a marker held by a small robot arm, and plays noughts and crosses against a "
        "person sitting at the paper. Free drawing: preview, look at the picture, fix, preview again, then "
        "draw (a person approves each drawing); poll status; photo to see the result. Game: call "
        "game_start, then game_watch again and again until it reports RESULT or GAME OFF, then game_end. The "
        "server plays, referees and talks by itself; you follow along and say the closing line. During a game the person "
        "is at the table, not the keyboard: they hear only what you pass as spoken lines and see only what "
        "the arm draws. So no chat text between calls, no questions in chat, and do not end your turn while "
        "a game is running. If the person does type something, obey it at once (for 'stop', call game_end). "
        "You cannot hear them; never ask a question that needs a spoken answer."
    ),
)

pending = {}  # name -> {"strokes", "segs", "q_ready", "preview", "seconds"}
job = {"state": "idle", "name": None, "done": 0, "total": 0, "message": "nothing drawn yet", "thread": None}
stop_flag = threading.Event()


def check_strokes(strokes):
    if not isinstance(strokes, list) or not strokes:
        raise ValueError("strokes must be a non-empty list of polylines")
    if len(strokes) > MAX_STROKES:
        raise ValueError(f"too many strokes ({len(strokes)}); the limit is {MAX_STROKES}")
    clean, length = [], 0.0
    for i, s in enumerate(strokes):
        pts = np.array(s, dtype=float)
        if pts.ndim != 2 or pts.shape[1] != 2 or len(pts) < 2:
            raise ValueError(f"stroke {i} must be a list of at least two [x, y] points")
        if not np.isfinite(pts).all() or pts.min() < 0 or pts.max() > SIZE_MM:
            raise ValueError(f"stroke {i} leaves the {SIZE_MM} x {SIZE_MM} mm drawing area")
        length += float(np.linalg.norm(np.diff(pts, axis=0), axis=1).sum())
        clean.append(pts.round(2).tolist())
    if sum(len(s) for s in clean) > MAX_POINTS:
        raise ValueError(f"too many points; the limit is {MAX_POINTS}")
    if length > MAX_LENGTH_MM:
        raise ValueError(f"total line length {length:.0f} mm is over the limit of {MAX_LENGTH_MM} mm")
    return clean, length


def plan_item(strokes):
    """Check and plan strokes; returns the dict the worker draws."""
    strokes, _ = check_strokes(strokes)
    paper = PaperMap.load()
    arm = PenArm(tilt_deg=paper.tilt_deg)
    q_ready, segs = plan(arm, paper, [np.array(st) for st in strokes], SPEED_MM_S, LIFT_MM, paper.pen_z_mm)
    all_q = np.array([q for _, wps in segs for q in wps])
    if float(np.abs(np.diff(np.vstack([q_ready, all_q]), axis=0)).max()) > 3.0:
        raise ValueError("the arm cannot follow this path smoothly")
    return {"strokes": strokes, "segs": segs, "q_ready": q_ready, "seconds": len(all_q) / RATE_HZ * 0.5 + 8}


def make_preview(name, strokes):
    name = "".join(c if c.isalnum() or c in "-_" else "_" for c in name)[:40] or "drawing"
    strokes, length = check_strokes(strokes)
    paper = PaperMap.load()
    arm = PenArm(tilt_deg=paper.tilt_deg)
    q_ready, segs = plan(arm, paper, [np.array(st) for st in strokes], SPEED_MM_S, LIFT_MM, paper.pen_z_mm)
    all_q = np.array([q for _, wps in segs for q in wps])
    jump = float(np.abs(np.diff(np.vstack([q_ready, all_q]), axis=0)).max())
    if jump > 3.0:
        raise ValueError("the arm cannot follow this path smoothly; move the drawing away from the edges")
    OUT.mkdir(exist_ok=True)
    (HERE / "strokes").mkdir(exist_ok=True)
    save_strokes(HERE / "strokes" / f"{name}.json", strokes)
    preview = OUT / f"{name}_preview.png"
    render(strokes, preview)
    seconds = len(all_q) / RATE_HZ + 15
    pending[name] = {
        "strokes": strokes,
        "segs": segs,
        "q_ready": q_ready,
        "preview": preview,
        "seconds": seconds,
    }
    return name, preview, f"{len(strokes)} strokes, {length:.0f} mm of line, about {seconds:.0f} s to draw"


def ask_person(item, name) -> bool:
    """Show the person exactly the strokes that will be drawn and wait for their click."""
    if TEST:
        return True
    OUT.mkdir(exist_ok=True)
    picture = OUT / f"approve_{time.time_ns()}.png"
    render([np.array(st) for st in item["strokes"]], picture)
    title = f"Claude wants to draw '{name}' ({len(item['strokes'])} strokes, about {item['seconds']:.0f} s)."
    try:
        r = subprocess.run([sys.executable, str(HERE / "approve_dialog.py"), str(picture), title],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        return r.returncode == 0
    finally:
        picture.unlink(missing_ok=True)


class Rig:
    """The arm. During a game it stays connected between moves, resting with its motors off."""

    def __init__(self):
        self.arm = self.paper = None

    def open(self):
        if self.arm is None:
            paper = PaperMap.load()
            arm = PenArm(tilt_deg=paper.tilt_deg)
            if TEST:  # an ideal arm: goes exactly where it is told
                arm.q_rest = REST_POSE.copy()
                arm.q_cmd = arm.q_rest.copy()
                arm._send = lambda q: setattr(arm, "q_cmd", np.array(q, dtype=float))
                arm.read = lambda: arm.q_cmd.copy()
            else:
                arm.connect()
                if np.abs(arm.q_rest - REST_POSE).max() > 25:
                    # Found powered in mid-air (an earlier run died): do not treat that pose as "rest".
                    log("arm was not at rest when connected:", np.round(arm.q_rest, 0), "- will return to the usual rest pose")
                    arm.q_rest = REST_POSE.copy()
                arm.q_rest[3] = REST_WRIST  # also if the wrist was found hanging lower
            self.arm, self.paper = arm, paper
        elif not TEST:  # resting with motors off: start from where it actually lies
            q = self.arm.read_surely()
            self.arm._send(q)
            self.arm.robot.bus.enable_torque(num_retry=5)

    def park(self):
        """Back to the rest pose, motors off, still connected."""
        self.arm.move_joints(self.arm.q_rest, PARK_DEG_S)
        if not TEST:
            time.sleep(0.4)
            self.arm.robot.bus.disable_torque(num_retry=5)

    def close(self):
        """Rest pose and disconnect. Raises if the arm could not be brought to rest."""
        arm, self.arm = self.arm, None
        if arm is None or TEST:
            return
        if not arm.robot.is_connected:
            return
        try:
            arm._send(arm.read())
            arm.robot.bus.enable_torque()
            arm.release(PARK_DEG_S)
        except Exception:
            try:
                arm.robot.disconnect()  # switches torque off
            except Exception as e:
                log("disconnect failed:", repr(e))
            raise


rig = Rig()


def draw_item(item, label, share, hand=None) -> bool:
    """Draw one planned item with live correction (motion.py), then rest. False if it was not completed
    (the reason is in job["message"]). `share` = (start, end) of the progress bar this item covers.
    `hand`: a function that is true while a hand is over the paper. The arm then lifts the pen and goes to
    rest, job["hand"] is set, and job["strokes_done"] says how many strokes were completed."""
    keep = bool(board.get("active"))  # in a game the arm stays connected for the next move
    tracker, done, problem, paused = None, False, None, False
    halt = (lambda: stop_flag.is_set() or hand()) if hand else stop_flag.is_set
    job["strokes_done"] = 0
    try:
        rig.open()
        arm = rig.arm
        if not arm.move_joints(item["q_ready"], PARK_DEG_S, stop=halt):
            if not stop_flag.is_set():
                paused = job["hand"] = True
                return False
            problem = f"stopped by request while drawing {label}"
            job["state"] = "stopped"
            return False
        tracker = Tracker(arm, rig.paper, realtime=not TEST)
        tracker.start_at_ready(READY_TIP)
        ready_xy, ready_h = tracker.xy.copy(), tracker.h
        strokes = item["strokes"]
        for n, s in enumerate(strokes):
            if not tracker.stroke(s, halt):
                if not stop_flag.is_set():
                    paused = job["hand"] = True
                    return False
                problem = f"stopped by request while drawing {label}"
                job["state"] = "stopped"
                return False
            job["strokes_done"] = n + 1
            job["done"] = int(100 * (share[0] + (share[1] - share[0]) * (n + 1) / len(strokes)))
        tracker._line("travel", ready_xy, ready_h, 90.0, 0.1, guard=True)
        done = True
        return True
    except PenNotLifted as e:
        problem = f"stopped drawing {label}: {e}"
        return False
    except Exception as e:
        problem = f"drawing {label} failed: {e}"
        log("draw failed:", repr(e))
        return False
    finally:
        if not done and not paused:
            keep = False
            job["state"] = "stopped" if job.get("state") == "stopped" else "failed"
        try:
            if rig.arm is not None:
                if tracker is not None and not done:  # get the pen off the paper before swinging to rest
                    rig.arm.move_joints(item["q_ready"], PARK_DEG_S)
                rig.park() if keep else rig.close()
        except Exception as e:
            log("returning to rest failed:", repr(e))
            rig.arm = None
            job["state"] = "failed"
            problem = (problem or f"drew {label}") + f"; then the arm could NOT be brought to rest ({e}): check it, its motors may be on"
            done = False
        if problem:
            job["message"] = problem
        try:
            if tracker and not TEST:
                tracker.save("".join(c if c.isalnum() else "_" for c in label).strip("_"))
        except Exception as e:
            log("saving the track failed:", repr(e))
    return done


def worker(label, steps, done_message, on_fail=None):
    """Run steps in order. A step is a planned drawing (dict) or a function; a function may return a
    message that replaces `done_message`."""
    job["total"] = 100
    n_draw = max(1, sum(isinstance(st, dict) for st in steps))
    k = 0
    try:
        for st in steps:
            if isinstance(st, dict):
                if not draw_item(st, label, (k / n_draw, (k + 1) / n_draw)):
                    if on_fail:
                        on_fail()
                    return
                k += 1
            else:
                done_message = st() or done_message
        job.update(state="finished", message=done_message)
    except Exception as e:
        job.update(state="failed", message=f"{label} failed: {e}")
        log("job failed:", repr(e))
        if on_fail:
            on_fail()


def start_job(label, steps, done_message, on_fail=None):
    """Must be called from the event loop with no await since the last busy() check."""
    stop_flag.clear()
    job.update(state="drawing", name=label, done=0, total=100, message=f"drawing {label}")
    job["thread"] = threading.Thread(target=worker, args=(label, steps, done_message, on_fail), daemon=True)
    job["thread"].start()


def busy():
    t = job["thread"]
    return t is not None and t.is_alive()


@mcp.tool()
async def preview(name: str, strokes: list[list[list[float]]]) -> list:
    """Check a drawing and get a picture of it. Nothing moves.

    The drawing area is a 100 x 100 mm square. Coordinates are millimetres: x to the right, y UP, origin
    at the bottom-left corner. `strokes` is a list of pen strokes; each stroke is a list of [x, y] points
    joined by straight lines with the pen down. The pen lifts between strokes.

    What the arm can and cannot do:
    - It is a thick marker on a wobbly arm: expect about 3 mm of error and slightly uneven line ends.
      Keep features at least 10 mm in size and separate lines at least 6 mm apart.
    - Lines that should meet: overlap them by 2-3 mm instead of ending exactly at the junction.
      Closed shapes: repeat the first point at the end and go 3 mm past it.
    - Curves: give a point every 3-5 mm. Fewer, longer strokes draw better than many short ones.
    - Stay 5 mm inside the edges. No filling or shading; outlines only.
    - Limits: 60 strokes, 2000 points, 3 m of line. About 20 mm of line per second.

    `name` is a short label used for file names and for the later draw call.
    """
    try:
        name, path, summary = await asyncio.to_thread(make_preview, name, strokes)
    except (ValueError, RuntimeError, FileNotFoundError) as e:
        return [f"Not drawable: {e}"]
    return [f"Preview of '{name}': {summary}. Call draw('{name}') to ask the person to approve it.", Image(path=path)]


@mcp.tool()
async def draw(name: str) -> str:
    """Draw a previewed drawing. Opens a window where the person at the robot must approve it first
    (waits up to two minutes). Returns once drawing has started; poll status until it finishes."""
    if name not in pending:
        return f"No preview called '{name}'. Call preview first."
    if busy():
        return f"The arm is busy: {job['message']}. Wait for it or call stop."
    item = pending[name]  # the window shows these strokes, and these are what gets drawn
    if not await asyncio.to_thread(ask_person, item, name):
        return "The person rejected the drawing (or did not answer in two minutes). Ask them what to change."
    if busy():
        return "The arm became busy while waiting for approval."
    start_job(f"'{name}'", [item], f"finished drawing '{name}'")
    return f"Approved. Drawing '{name}' now, about {item['seconds']:.0f} s. Call status to follow it."


@mcp.tool()
async def status(wait_seconds: float = 20.0) -> str:
    """Progress of the current drawing. Waits up to `wait_seconds` (at most 45) for it to finish."""
    if busy() and board.get("active"):
        return f"A game is running (drawing {job['done']}% done). Follow it with game_watch."
    end = time.time() + max(0.0, min(wait_seconds, 45.0))
    while busy() and time.time() < end:
        await asyncio.sleep(0.5)
    if busy():
        pct = job["done"] * 100 // job["total"] if job["total"] else 0
        return f"{job['message']}: {pct}% done"
    return job["message"]


@mcp.tool()
async def stop() -> str:
    """Stop the current drawing. The pen lifts and the arm returns to its rest position."""
    if not busy():
        return "Nothing is being drawn."
    stop_flag.set()
    await asyncio.to_thread(job["thread"].join, 30)
    return job["message"] if not busy() else "Stop requested; the arm is still returning to rest."


cam_lock = threading.Lock()  # one user of the webcam at a time
def open_cam():
    found = glob.glob(WEBCAM)
    if not found:
        raise RuntimeError("the webcam is not connected")
    cam = cv2.VideoCapture(found[0])
    cam.set(3, 1280), cam.set(4, 720)
    return cam


class Camera:
    """The webcam, kept open for a whole game so that every look is instant. A thread reads frames all the
    time, so the newest picture is always at hand (also for the hand watch, referee.HandWatch)."""

    def __init__(self):
        self.cond = threading.Condition()
        self.running = False
        self.thread = None

    def start(self):
        self.frame, self.stamp, self.count, self.error = None, 0.0, 0, None
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def stop(self):
        self.running = False
        if self.thread is not None:
            self.thread.join(5)

    def _run(self):
        try:
            with cam_lock:
                cam = None if TEST else open_cam()
                try:
                    while self.running:
                        if TEST:
                            time.sleep(0.03)
                            ok, frame = True, fake_photo()
                        else:
                            ok, frame = cam.read()
                        if not ok:
                            raise RuntimeError("the webcam gave no picture")
                        with self.cond:
                            self.frame, self.stamp = frame, time.time()
                            self.count += 1
                            self.cond.notify_all()
                finally:
                    if cam is not None:
                        cam.release()
        except Exception as e:
            log("camera stopped:", repr(e))
            with self.cond:
                self.error = str(e)
                self.cond.notify_all()

    def fresh(self, skip=1):
        """A frame taken after this call."""
        with self.cond:
            want = self.count + 1 + skip
            self.cond.wait_for(lambda: self.count >= want or self.error or not self.running, 5)
            if self.error or self.count < want:
                raise RuntimeError(self.error or "the webcam gave no picture")
            return self.frame.copy()

    def blind(self) -> bool:
        """No fresh picture: then the arm must not move."""
        return self.error is not None or time.time() - self.stamp > 1.0


camera = Camera()


def grab():
    """One frame from the webcam (in test mode: a stored photo with the simulated ink drawn on it)."""
    if camera.running:
        return camera.fresh()
    if TEST:
        return fake_photo()
    with cam_lock:
        cam = open_cam()
        try:
            for _ in range(15):
                ok, frame = cam.read()
        finally:
            cam.release()
    if not ok:
        raise RuntimeError("the webcam gave no picture")
    return frame


def save_image(img, name) -> Path:
    OUT.mkdir(exist_ok=True)
    cv2.imwrite(str(OUT / name), img)
    return OUT / name


@mcp.tool()
async def photo() -> list:
    """Photo of the paper from the webcam beside the arm. The view is at an angle and the resting arm
    covers part of it. During a game, game_watch gives a better picture of the board."""
    if busy() and not board.get("active"):
        return ["The arm is drawing; wait until status says it has finished."]
    try:
        return [Image(path=save_image(await asyncio.to_thread(grab), "photo_webcam.jpg"))]
    except (RuntimeError, IndexError) as e:
        return [f"No photo: {e}"]


# -- noughts and crosses ---------------------------------------------------------------------------
# board: active, robot, person (shapes), marks (9 characters: X, O, - empty, # dead), turn, result, matrix
# (camera -> top view), view (top view when Claude last decided something), last (newest top view), added
# (cell the arm has drawn in since `view` was taken, 0: none), history (what happened, for Claude), lines
# (time, text spoken), easy (still owes a slip), player and watch (referee.py).
board = {"active": False}
test_ink = []  # test mode only: strokes "on the paper" so far
WINS = [(1, 2, 3), (4, 5, 6), (7, 8, 9), (1, 4, 7), (2, 5, 8), (3, 6, 9), (1, 5, 9), (3, 5, 7)]
GAME_CLICK = os.environ.get("DRAW_GAME_CLICK", "off") == "on"  # ask for a click before a game too, not only for free drawings
WARN_S = 4.0  # without the click: pause between the spoken warning and the first movement of a game
HAND_WATCH = os.environ.get("DRAW_HAND_WATCH", "on") != "off"  # Claude looks for hands while the arm draws
GIVE_UP_S = 300.0  # one turn of the person; a cap on how much of the plan a forgotten game can use
SILENT_S = 45.0  # the game ends if Claude gives no usable answer for this long
IDLE_S = 6.0  # after "wait" Claude looks again when something in the picture changes, or after this long
OFF_MM = 4.0  # a mark drawn this far off its place still lands in its cell


def fake_photo():
    base = cv2.imread(str(HERE / "test_data" / "table.jpg"))
    quad = np.array([[760, 230], [985, 255], [1040, 70], [850, 55]], dtype=np.float32)  # BL BR TR TL
    m = cv2.getPerspectiveTransform(np.array([[0, 0], [100, 0], [100, 100], [0, 100]], dtype=np.float32), quad)
    cv2.fillPoly(base, [quad.astype(np.int32)], (225, 228, 230))  # a clean sheet over the old drawings
    for st in test_ink:
        pts = cv2.perspectiveTransform(np.array(st, dtype=np.float32).reshape(-1, 1, 2), m)
        cv2.polylines(base, [pts.astype(np.int32)], False, (60, 30, 20), 2, cv2.LINE_AA)
    return base


def save_state():
    """Keep the game on disk so that restarting the server does not lose it."""
    OUT.mkdir(exist_ok=True)
    if not board.get("active"):
        STATE.unlink(missing_ok=True)
        return
    if board.get("view") is not None:
        cv2.imwrite(str(OUT / "game_reference.png"), board["view"])
    data = json.dumps({
        "robot": board["robot"], "person": board["person"], "turn": board["turn"], "marks": board["marks"],
        "history": board["history"], "easy": board["easy"], "added": board["added"], "kind": "plain",
        "matrix": None if board.get("matrix") is None else np.asarray(board["matrix"]).tolist(),
    })
    tmp = STATE.with_suffix(".tmp")
    tmp.write_text(data)
    tmp.replace(STATE)


def load_state():
    """An unfinished game from an earlier run of the server, or None. The arm only continues it after a
    new game_start."""
    if TEST or not STATE.exists():
        return None
    try:
        d = json.loads(STATE.read_text())
        view = cv2.imread(str(OUT / "game_reference.png"))
        if time.time() - STATE.stat().st_mtime > SAVED_GAME_HOURS * 3600 or d.get("kind") != "plain" \
                or d["matrix"] is None or view is None:
            return None
        return {**{k: d[k] for k in ("robot", "person", "turn", "marks", "history", "easy", "added")},
                "matrix": np.array(d["matrix"], dtype=np.float64), "view": view}
    except Exception as e:
        log("could not load the saved game:", repr(e))
        return None


talk = queue.Queue()
talking = threading.Event()  # a line is being spoken


def talker():
    while True:
        text = talk.get()
        while talk.qsize() > 1:  # fallen behind: skip to the two newest lines
            text = talk.get()
        talking.set()
        try:
            subprocess.run(["spd-say", "-w", "-r", "-15", "--", text], timeout=25,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except (OSError, subprocess.SubprocessError) as e:
            log("no voice:", repr(e))
        finally:
            talking.clear()


def speak(text: str):
    """Queue a line for the computer's speakers. Lines are spoken one after another, never over each other."""
    text = " ".join(str(text or "").split())[:160]
    if not text:
        return
    log("say:", text)
    if "lines" in board:
        board["lines"].append((time.time(), text))
    if not TEST:
        talk.put(text)


# What happened in the game, for the model. `wake` marks the ones worth a spoken reply.
events, events_cond = [], threading.Condition()
told = [0, 0]  # number of events, and of wake events, already passed to the model


def tell(text, wake=False):
    log("game:", text)
    with events_cond:
        events.append({"text": text, "wake": wake})
        events_cond.notify_all()


def place(cell):
    return ["top left", "top middle", "top right", "middle left", "centre", "middle right",
            "bottom left", "bottom middle", "bottom right"][cell - 1]


def outcome(cells) -> str:
    """What the marks say: "X", "O", "draw" (board full) or ""."""
    for line in WINS:
        three = {cells[c - 1] for c in line}
        if three in ({"X"}, {"O"}):
            return three.pop()
    return "" if "-" in cells else "draw"


make_player, make_watch = Player, HandWatch  # replaced in tests


class GameOff(Exception):
    """The game cannot go on. The text says why."""


def ended():
    return stop_flag.is_set()


def pause(seconds):
    if stop_flag.wait(seconds):
        raise GameOff("stopped by request")


def newest() -> np.ndarray:
    try:
        return camera.fresh(0)
    except RuntimeError as e:
        raise GameOff(f"the camera failed: {e}") from e


def draw_guarded(strokes, label, share=(0, 1), seen=False):
    """Draw while Claude watches for hands (referee.HandWatch): when it sees one, lift the pen, go back to
    rest and carry on from the interrupted stroke once it has gone. Raises GameOff if the drawing cannot be
    finished. `seen`: Claude has just said that the board is clear, so start without waiting."""
    item, watch, began = plan_item(strokes), board.get("watch"), time.time()
    halt = (lambda: camera.blind() or watch.hand()) if watch else camera.blind
    try:
        while True:
            if watch:
                watch.start()
            told = time.time()
            while camera.blind() or (watch and not seen and not watch.clear()):
                if camera.error:
                    raise GameOff(f"the camera failed: {camera.error}")
                if time.time() - began > GIVE_UP_S:
                    raise GameOff("the paper was not free for five minutes")
                if time.time() - told > 15:
                    told = time.time()
                    speak("Hand off the board, please.")
                pause(0.05)
            job["hand"] = seen = False
            drawn = draw_item(item, label, share, hand=halt)
            if watch and watch.failed and not board.get("unwatched"):
                board["unwatched"] = True
                speak("I cannot watch for hands now, so please keep clear.")
                tell(f"The hand watch does not answer ({watch.failed}); the arm draws without it.")
            if drawn:
                return
            if ended():
                raise GameOff("stopped by request")
            if not job["hand"]:
                raise GameOff(job["message"])
            if camera.error:
                raise GameOff(f"the camera failed: {camera.error}")
            saw = watch and watch.seen
            try:
                save_image(watch.picture if saw else camera.frame, f"hand_{time.strftime('%H%M%S')}.jpg")
            except Exception as e:
                log("could not save the picture of the hand:", repr(e))
            if saw:
                speak("Whoa, hand! I'll wait.")
            tell(("A hand came over the paper" if saw else "The camera or the hand watch was silent for too long")
                 + f" while the arm was drawing {label}; the arm backed off and will continue.")
            item = {**item, "strokes": item["strokes"][job["strokes_done"]:]}
    finally:
        if watch:
            watch.stop()


def known_matrix():
    """The camera -> top view mapping of the last board, or None. It holds until the camera is moved."""
    try:
        return np.array(json.loads(CAMERA_MAP.read_text())["matrix"], dtype=np.float64)
    except (OSError, ValueError, KeyError):
        return None


def ask_until(ask):
    """Claude's answer. `ask(note)` is repeated with a note on what was wrong until the answer can be used."""
    since, note = time.time(), ""
    while True:
        if ended():
            raise GameOff("stopped by request")
        try:
            return ask(note)
        except RefereeError as e:
            if ended():
                raise GameOff("stopped by request") from e
            log("claude:", e)
            if time.time() - since > SILENT_S:
                raise GameOff(f"Claude gives no usable answer ({e})") from e
            note = f"Your previous answer could not be used: {e}." if isinstance(e, BadAnswer) else note
        pause(0.2)


def read_paper(player, photo, saved=None):
    """Before the game: what should the arm do with this paper? (referee.PAPER_RULES)"""
    matrix = known_matrix()
    shown = photo if matrix is None else game.square_marks(photo, matrix)
    facts = f"There is an unfinished game: cell 1 to 9: {saved['marks']}." if saved else "There is no unfinished game."
    noted = False

    def ask(note):
        nonlocal noted
        d = player.paper(shown, " ".join(x for x in (facts, note) if x), ended)
        if d["action"] == "resume" and not saved:
            raise BadAnswer("there is no unfinished game to resume")
        if d["grid"] is not None and matrix is not None and not noted:
            off = game.off_by_mm(d["grid"], matrix)
            if off > OFF_MM:
                noted = True
                raise BadAnswer(f"measured from your grid points, that board is {off:.0f} mm away from where the arm draws, and more "
                                f"than {OFF_MM:.0f} mm makes its marks land wrongly. If you still want to use it, say so again")
        return d
    return ask_until(ask)


def locate(photo, grid):
    board["matrix"] = game.view_matrix(grid)
    board["view"] = board["last"] = game.top_view(photo, board["matrix"])
    CAMERA_MAP.write_text(json.dumps({"matrix": np.asarray(board["matrix"]).tolist()}))


def set_up_board():
    """Draw the board, and have Claude find it in the camera picture."""
    draw_guarded(game.BOARD, "the game board")
    test_ink.extend(game.BOARD)
    began = time.time()
    while True:
        photo = newest()
        d = ask_until(lambda note: board["player"].paper(photo, "The arm has just drawn the board, so it should be there to use. " + note, ended))
        save_image(photo, "game_board.jpg")
        if d["action"] == "use":
            return locate(photo, d["grid"])
        log("board not usable yet:", d["action"], d["seen"])
        chat(d["say"])
        if time.time() - began > 60:
            raise GameOff(f"the board is drawn, but Claude cannot use it: it sees {d['seen']}")
        pause(1)


def chat(text):
    """A remark that is not worth queueing: dropped while another line is being spoken, or if just said."""
    if text and not talking.is_set() and talk.empty() and text not in [t for _, t in board["lines"][-8:]]:
        speak(text)


def doubts(d) -> list:
    """Measured facts that do not fit Claude's answer, or that it should be sure of. It then looks once more;
    if it gives the same answer again, that counts."""
    cells, old, person, out = d["cells"], board["marks"], board["person"], []
    changed = [i for i in range(9) if old[i] != "-" and cells[i] != old[i]]
    if changed:
        out.append("ink does not vanish, but these settled marks read differently now: "
                   + ", ".join(f"cell {i + 1} was {old[i]}, now {cells[i]}" for i in changed))
    new = [i + 1 for i in range(9) if old[i] == "-" and cells[i] != "-"]
    if d["action"] == "play" and board["turn"] == "person" and [cells[c - 1] for c in new] != [person]:
        out.append(f"the person's turn should add one {person}, but your cells add {'marks in cells ' + str(new) if new else 'nothing'}")
    if d["action"] == "play":
        if outcome(cells):
            out.append(f"your cells already show the end of the game before your move ({outcome(cells)})")
        cells = cells[:d["move"] - 1] + board["robot"] + cells[d["move"]:]
    if outcome(cells) != d["result"]:
        out.append(f"your result is {d['result'] or 'empty'}, but by the lines on the board it would be {outcome(cells) or 'empty: nobody has three in a row and there are empty cells'}")
    return out


def take_turn():
    """Claude looks at the board until it decides that the person's turn is over (or it is its own move
    already); then the arm draws the move it has chosen."""
    began = good = time.time()
    prior, note, asked, idle, idle_at = None, "", "", None, 0.0
    while True:
        if ended():
            raise GameOff("stopped by request")
        now = time.time()
        if now - began > GIVE_UP_S:
            raise GameOff("nothing has happened for five minutes")
        frame = newest()
        view = board["last"] = game.top_view(frame, board["matrix"])
        small = cv2.cvtColor(cv2.resize(view, (200, 200), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
        if idle is not None and now - idle_at < IDLE_S and int((cv2.absdiff(small, idle) > 15).sum()) < 12:
            continue  # nothing has changed since Claude said "wait": spare the plan
        lines = [f"({now - t:.0f} s ago) {text}" for t, text in board["lines"][-8:]]
        try:
            d = board["player"].turn(turn_question(None if board["marks"] == "-" * 9 and board["turn"] == "robot" else board["view"], view,
                                                   board["marks"], board["turn"], board["robot"], board["added"], now - began,
                                                   board["history"], lines, board["easy"], note), ended)
        except RefereeError as e:
            if ended():
                raise GameOff("stopped by request") from e
            log("claude:", e)
            if time.time() - good > SILENT_S:
                raise GameOff(f"Claude gives no usable answer ({e})") from e
            if isinstance(e, BadAnswer):
                note = f"Your previous answer could not be used: {e}."
            pause(0.2)
            continue
        good, note = time.time(), ""
        action = d["action"]
        log(f"claude: {good - now:.1f} s", {k: v for k, v in d.items() if v and k != "say"})
        if action != "wait":
            save_image(view, f"turn_{time.strftime('%H%M%S')}_{action}.jpg")
        if action in ("wait", "ask"):
            prior, idle, idle_at = None, small, good
            chat(d["say"])
            if action == "ask" and not asked:
                asked = d["why"] or "something is in the way"
                tell(f"The game is waiting for the person to fix something: {asked}.")
            continue
        idle, answer = None, (action, d["cells"], d["move"], d["result"])
        facts = doubts(d)
        if facts and answer != prior:
            prior = answer
            note = (f"Your previous look, a moment ago, said {action}, cells {d['cells']}" + (f", move {d['move']}" if d["move"] else "")
                    + f", result {d['result'] or 'empty'}" + (f" ({d['why']})" if d["why"] else "") + ". Check it once more, because "
                    + "; ".join(facts) + ". It cannot be undone. If it is what you want, give the same answer again.")
            log("asked to check:", "; ".join(facts))
            continue
        break
    new = [(i + 1, c) for i, (c, o) in enumerate(zip(d["cells"], board["marks"])) if c != o]
    for c, shape in new:
        text = f"the cell {place(c)} is dead" if shape == "#" else f"{shape} in the {place(c)}"
        board["history"].append(text)
        tell(f"Claude's reading: {text}.")
    if d["why"]:
        board["history"].append(f"your ruling: {d['why']}")
        tell(f"RULING: {d['why']}.")
    board["marks"], board["view"], board["added"] = d["cells"], view, 0
    speak(d["say"])
    if action == "play":
        cell, me = d["move"], board["robot"]
        board["turn"] = "robot"
        if d["slip"]:
            board["easy"] = False
            tell("That move is the one deliberate slip; complain about it afterwards.")
        save_state()
        after = d["cells"][:cell - 1] + me + d["cells"][cell:]
        strokes, rows = game.mark_strokes(cell, me), []
        if d["result"] == me:  # the arm wins: strike through its three in a row (sometimes two rows) in the same go
            rows = [line for line in WINS if all(after[c - 1] == me for c in line)]
        for line in rows:
            strokes += game.win_strokes(line, strokes[-1][-1])
        tell(f"You are drawing {me} in the {place(cell)}" + (", and a line through your three in a row." if rows else "."))
        draw_guarded(strokes, f"{me} in cell {cell}", seen=True)
        test_ink.extend(strokes)
        board["marks"] = after
        board["history"].append(f"your {me} in the {place(cell)}")
        board["turn"], board["added"] = "person", cell
        if d["result"]:
            board["last"] = game.top_view(newest(), board["matrix"])
    if d["result"]:
        who = {"draw": "a draw", board["robot"]: f"{board['robot']} (you, the arm) wins", board["person"]: f"{board['person']} (the person) wins"}
        board["result"] = who[d["result"]] + (f": {d['why']}" if d["why"] else "")
    save_state()


def play(draw_board):
    """The whole game, in the job thread. The model that called game_start only watches; nothing waits for it."""
    off, player, watch = "", board["player"], board["watch"]
    try:
        camera.start()
        if watch:
            try:
                watch.open()
            except RefereeError as e:
                watch.failed = str(e)
        if not GAME_CLICK:
            speak("I start moving in a few seconds. Hands off, please.")
            quiet = 0
            while quiet < 4:  # let the greeting and the warning be heard first
                quiet = 0 if talking.is_set() or not talk.empty() else quiet + 1
                pause(0.1)
            pause(WARN_S)
        if draw_board:
            set_up_board()
        player.eyes_done()
        save_state()
        opening = board.pop("opening", "")
        speak(opening[:1].upper() + opening[1:])
        tell("The board is ready. " + ("You start." if board["turn"] == "robot" else "It is the person's turn."), wake=True)
        while not board["result"]:
            take_turn()
    except GameOff as e:
        off = str(e)
    except Exception as e:
        off = f"unexpected error: {e!r}"
        log("game failed:", repr(e))
    finally:
        try:
            rig.close()
        except Exception as e:
            off = (off + "; " if off else "") + f"the arm could NOT be brought to rest ({e}): check it, its motors may be on"
        if watch:
            watch.close()
            log("hand watch:", watch.looks, "looks")
        camera.stop()
        player.close()
        board["active"] = False
        save_state()
        job["state"] = "failed" if off else "finished"
        job["message"] = (f"the game was called off: {off}" if off else f"game over: {board['result']}") + f" ({player.summary()})"
        tell(("GAME OFF: " + off if off else "RESULT: " + board["result"]) + ". The arm is at rest. Call game_end with a closing line.", wake=True)


def state_line():
    known = ", ".join(f"{place(i + 1)}={c}" for i, c in enumerate(board.get("marks", "")) if c != "-") or "none"
    line = f"You are {board['robot']}, the person is {board['person']}. Marks: {known}."
    if board.get("active"):
        line += " Turn: " + ("yours (the arm plays by itself)." if board["turn"] == "robot" else "the person's.")
    return line


@mcp.tool()
async def say(text: str) -> str:
    """Say one short line aloud through the computer's speakers (at most 15 words; a plain robot voice).
    Lines queue and do not overlap. During a game use game_watch, which also listens for what happens."""
    speak(text)
    return "queued"


@mcp.tool()
async def game_start(robot_plays: str = "X", say: str = "", robot_starts: bool | None = None, easy: bool = False,
                     new_board: bool = False) -> str:
    """Start a game of noughts and crosses. It then runs by itself: Claude in the server looks at the paper,
    has the arm draw a board (a plain #, about 30 s, skipped if an empty one is already there), judges the
    person's marks, chooses the arm's moves and comments on everything aloud. Call game_watch in a loop.

    There is no click to approve a game: a few seconds after this call and a spoken warning the arm moves,
    and it goes on by itself until the game ends. So call this only when the person has just asked to play.
    If the paper cannot be used, nothing is drawn, the person is told aloud what to change, and you call
    this again once it is done. `new_board=True` draws a board without looking first, and drops a saved
    unfinished game.

    `robot_plays`: "X" or "O" (X draws more cleanly); the person draws the other shape by hand.
    `robot_starts`: leave it out and the server flips a coin; give it only if the person asked for an order.
    `say`: a greeting spoken at once; ask in it to keep hands off while the arm draws. Do not say who moves
    first: the server announces that when the board is ready.
    `easy`: the arm makes one believable slip. Use it if you have won the last two games.
    """
    shape = robot_plays.strip().upper()
    if shape not in ("X", "O"):
        return 'robot_plays must be "X" or "O".'
    if busy():
        return f"The arm is busy: {job['message']}."
    try:  # can everything be drawn at all?
        item = await asyncio.to_thread(plan_item, game.BOARD)
        for cell in range(1, 10):
            await asyncio.to_thread(plan_item, game.mark_strokes(cell, shape))
    except (ValueError, RuntimeError, FileNotFoundError) as e:
        return f"The board cannot be drawn: {e}"
    stop_flag.clear()
    saved = None if new_board else load_state()
    if saved:
        shape = saved["robot"]
    player, started = make_player(shape, "O" if shape == "X" else "X"), False
    try:
        d, photo = {"action": "draw", "grid": None}, None
        try:
            await asyncio.to_thread(player.open)
            if not new_board:
                photo = await asyncio.to_thread(grab)
                d = await asyncio.to_thread(read_paper, player, photo, saved)
        except (GameOff, RefereeError, RuntimeError) as e:
            return f"Nothing was drawn: {e}."
        if d["action"] == "ask":
            speak(d["say"])
            return (f"Nothing was drawn. Claude sees on the paper: {d['seen']}. The person was told aloud: \"{d['say']}\" "
                    "Call game_start again when that is done.")
        what = {"draw": "draw a noughts and crosses board", "use": "use the empty board already on the paper",
                "resume": "continue the unfinished game on the paper"}[d["action"]]
        if GAME_CLICK and not await asyncio.to_thread(ask_person, item, f"{what}; then its own {shape} marks BY ITSELF, soon after "
                                       "each of your moves, until the game ends. Claude decides the moves and watches for your hand, "
                                       "but backs off a second or two late: keep clear"):
            return "The person rejected the game (or did not answer in two minutes)."
        if busy():
            return "The arm became busy while waiting for approval."
        started = True
    finally:
        if not started:
            player.close()
    coin = robot_starts is None
    if coin:
        robot_starts = random.random() < 0.5
    board.clear()
    board.update(robot=shape, person="O" if shape == "X" else "X", marks="-" * 9, matrix=None, view=None,
                 turn="robot" if robot_starts else "person", added=0, history=[], easy=easy)
    if d["action"] == "resume":
        board.update({k: v for k, v in saved.items() if k not in ("matrix", "view")})
    if d["action"] != "resume":
        board["opening"] = ("The coin says " if coin else "") + ("I go first." if robot_starts else "you go first. Your move!")
    board.update(active=True, result="", last=None, said=0.0, lines=[], player=player,
                 watch=make_watch(camera.fresh) if HAND_WATCH else None)
    if d["grid"] is not None:
        locate(photo, d["grid"])
        if d["action"] == "resume":  # compare with the picture from before the break
            board["view"] = saved["view"]
    with events_cond:
        events.clear()
        told[:] = [0, 0]
    test_ink.clear() if d["action"] == "draw" else None
    speak(say)
    stop_flag.clear()
    job.update(state="drawing", name="the game", done=0, total=100, message="a game is running; use game_watch")
    job["thread"] = threading.Thread(target=play, args=(d["action"] == "draw",), daemon=True)
    job["thread"].start()
    return f"Started: the arm will {what} and then play by itself. Now call game_watch in a loop until it reports RESULT or GAME OFF."


@mcp.tool()
async def game_watch(say: str = "", wait_seconds: float = 45.0) -> list:
    """Follow the game: wait (at most 50 s) and return what happened. Call it again straight away until it
    says RESULT or GAME OFF; then call game_end. The game never waits for you.

    Claude in the server makes the moves, judges the person's marks and comments on everything aloud by
    itself, so leave `say` empty.
    """
    if "robot" not in board:
        return ["No game is running. Call game_start."]
    with events_cond:
        late = sum(e["wake"] for e in events) > told[1]
    if say and not late:
        speak(say)
        board["said"] = time.time()
    end = time.time() + max(0.0, min(wait_seconds, 50.0))
    while time.time() < end and busy():
        with events_cond:
            if sum(e["wake"] for e in events) > told[1]:
                break
        await asyncio.sleep(0.05)
    with events_cond:
        news = [e["text"] for e in events[told[0]:]]
        told[:] = [len(events), sum(e["wake"] for e in events)]
    if "robot" not in board:
        return ["The game was ended."]
    text = ("(Your line came too late and was not spoken.) " if say and late else "") \
        + (" ".join(news) or "Nothing new; call game_watch again.") + " " + state_line()
    view = board.get("last")
    if board.get("active"):
        return [text]  # nothing to do for the model, so no picture either
    return [text] if view is None else [text, Image(path=save_image(game.labelled(view), "game_view.jpg"))]


@mcp.tool()
async def game_end(say: str = "") -> str:
    """End the game, also in the middle: the arm lifts the pen and goes to rest. Always pass `say`: one line
    that fits the result. Gloat briefly if you won, be gracious and a little wounded if you lost, be
    grudging about a draw, and mention one real moment from the game. Start a new game only if the person asks for one."""
    was = "robot" in board
    if busy() and board.get("active"):
        stop_flag.set()
        await asyncio.to_thread(job["thread"].join, 30)
        if busy():
            return "The arm is still returning to rest; check it."
    speak(say)
    board.clear()
    board["active"] = False
    return ("Game ended. " + job["message"]) if was else "No game was running."


if TEST:
    @mcp.tool()
    async def test_person_mark(cell: int, shape: str) -> str:
        """Test mode only: put a hand-drawn mark on the simulated paper."""
        test_ink.extend(game.mark_strokes(cell, shape))
        return "ok"


def shutdown():
    """Server is going away (client closed, Ctrl-C, SIGTERM): stop drawing and bring the arm to rest."""
    stop_flag.set()
    t = job["thread"]
    if t is not None:
        t.join(25)
    try:
        rig.close()
    except Exception as e:
        log("could not bring the arm to rest at shutdown:", repr(e))


if __name__ == "__main__":
    atexit.register(shutdown)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    threading.Thread(target=talker, daemon=True).start()
    mcp.run()
