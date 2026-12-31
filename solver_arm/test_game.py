"""Tests of the self-running game, without the arm, the camera or a person. Real webcam photos are the
background; the ink, a pale moving arm, camera noise and a real hand (cut out of a photo) are put on top.

  python test_game.py            all scenarios, side by side (does not use the Claude plan)
  python test_game.py cheat3     one scenario
  python test_game.py live       whole games decided by the real Claude (uses the plan)

Plain names play with a stand-in for Claude that knows the truth and answers after a second; some of them
make it fail. live: plays with Claude itself.
"""
import asyncio
import os
import random
import subprocess
import sys
import tempfile
import threading
import time
import traceback
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).parent
SCENARIOS = ["perfect", "random", "cheat2", "cheat3", "overdraw", "hand", "handstay", "early", "moved", "stop", "reuse", "used",
             "blind", "nowatch", "bad", "unsure", "down", "coin"]
LIVE = ["live:perfect", "live:random", "live:cheat2", "live:cheat3", "live:overdraw", "live:early", "live:moved", "live:handstay"]
WINS = [(1, 2, 3), (4, 5, 6), (7, 8, 9), (1, 4, 7), (2, 5, 8), (3, 6, 9), (1, 5, 9), (3, 5, 7)]


def won(s):
    return next((s[a - 1] for a, b, c in WINS if s[a - 1] in "XO" and s[a - 1] == s[b - 1] == s[c - 1]), "" if "-" in s else "draw")


def value(s, me, them, cache={}):
    """How good the position is for `me`, who is to move, with perfect play: 1, 0 or -1."""
    if (s, me) not in cache:
        cache[s, me] = -1 if won(s) == them else 0 if won(s) else max(-value(s[:i] + me + s[i + 1:], them, me) for i in range(9) if s[i] == "-")
    return cache[s, me]


def best(s, me, them):
    return max((c for c in range(1, 10) if s[c - 1] == "-"), key=lambda c: -value(s[:c - 1] + me + s[c:], them, me))


def main(name):
    judge, _, which = name.rpartition(":")
    os.environ["DRAW_SERVER_TEST"] = "1"
    import arm
    import draw_server as ds
    import game
    import motion
    from kin import PenKinematics

    # Files go to a scratch folder; arm time runs faster than real time.
    ds.OUT = Path(tempfile.mkdtemp(prefix="game_test_"))
    ds.STATE, ds.CAMERA_MAP = ds.OUT / "state.json", ds.OUT / "map.json"
    motion.OUT = ds.OUT
    ds.SILENT_S, ds.WARN_S = 6, 0.3
    SPEED = 8.0

    class FastTime:
        perf_counter = staticmethod(lambda: time.perf_counter() * SPEED)
        strftime = staticmethod(lambda f: time.strftime(f))
        sleep = staticmethod(lambda s: time.sleep(s / SPEED))

    arm.time = motion.time = FastTime
    real_tracker = ds.Tracker
    ds.Tracker = lambda a, p, realtime: real_tracker(a, p, realtime=True)

    P = {i: cv2.imread(str(HERE / f"test_data/real/{i}.jpg")) for i in (1, 6, 7, 8)}
    sq = np.float32([[38, 62], [62, 62], [62, 38], [38, 38]]) * game.PX_PER_MM  # crossings of the photographed grid
    M = cv2.getPerspectiveTransform(np.float32([[780, 293], [849, 327], [908, 285], [835, 250]]), sq)
    inv = np.linalg.inv(M)
    diff = cv2.absdiff(P[7], P[6]).max(axis=2)
    hand_mask = cv2.morphologyEx((diff > 30).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((25, 25), np.uint8))
    hand_mask = cv2.morphologyEx(hand_mask, cv2.MORPH_OPEN, np.ones((21, 21), np.uint8)) > 0
    skin = np.tile(P[6][490:575, 400:560], (9, 8, 1))[:720, :1280]  # the real gripper's surface
    noises = [np.random.normal(0, 2.0, (180, 320, 3)).repeat(4, 0).repeat(4, 1).astype(np.int8) for _ in range(5)]
    paper = ds.PaperMap.load()
    kin, world = PenKinematics(), {"hand": False, "shift": 0, "blind": False}
    lock = threading.Lock()

    def px(points):
        p = np.float32([[x, 100 - y] for x, y in points]) * game.PX_PER_MM
        return cv2.perspectiveTransform(p.reshape(-1, 1, 2), inv)

    def fake():
        if world["blind"]:
            raise RuntimeError("the webcam gave no picture")
        with lock:
            img = P[1].copy()
            for st in list(ds.test_ink):
                hand_drawn = isinstance(st, tuple)
                cv2.polylines(img, [px(st).round().astype(np.int32)], False, (190, 160, 70) if hand_drawn else (70, 50, 50), 3, cv2.LINE_AA)
            a = ds.rig.arm
            if a is not None and a.q_cmd is not None and a.q_cmd[1] > -60:  # over the paper
                tip, _ = kin.fk(a.q_cmd)
                bl, br, _, tl = paper.corners
                s = paper.stretch
                u = 0.5 + ((tip - bl) @ (br - bl) / ((br - bl) @ (br - bl)) - 0.5) / s
                v = 0.5 + ((tip - bl) @ (tl - bl) / ((tl - bl) @ (tl - bl)) - 0.5) / s
                x, y = px([(u * 100, v * 100)])[0, 0]
                m = np.zeros(img.shape[:2], np.uint8)
                cv2.fillPoly(m, [np.int32([[x, y], [x - 60, y - 60], [300, 250], [300, 600], [x - 30, y + 40]])], 1)
                cv2.copyTo(skin, m, img)
            if world["hand"]:
                img[hand_mask] = P[7][hand_mask]
            if world["shift"]:
                img = np.roll(img, world["shift"], 1)
        return cv2.add(img, random.choice(noises), dtype=cv2.CV_8U)

    ds.fake_photo = fake
    calls = []

    def cell_at(x, y):
        a, b = game.EDGE, 100 - game.EDGE
        return int((b - y) // game.CELL) * 3 + int((x - a) // game.CELL) + 1 if a < x < b and a < y < b else 0

    class Scripted:
        """Stands in for Claude: knows what is on the simulated paper, and plays perfectly."""
        def __init__(self, me, them):
            self.cheats = 0

        def open(self):
            pass

        close = eyes_done = open

        def summary(self):
            return f"{len(calls)} scripted looks"

        def paper(self, photo, note="", stop=lambda: False):
            time.sleep(0.3)
            lines = [s for s in ds.test_ink if s in game.BOARD]
            if len(lines) < 4:
                return {"action": "draw", "grid": None, "say": "", "seen": "clean paper"}
            if len(ds.test_ink) > 4:
                return {"action": "ask", "grid": None, "say": "A clean sheet, please.", "seen": "a used board"}
            return {"action": "use", "grid": px([(x, y) for x, y in game.CROSSINGS_MM]).reshape(4, 2), "say": "", "seen": "an empty board"}

        def turn(self, content, stop=lambda: False):
            calls.append(content[0]["text"])
            hand, moved, old, robot = world["hand"], world["shift"] > 30, ds.board["marks"], ds.board["turn"] == "robot"
            drawn = [cell_at(*np.mean(st, axis=0)) for st in ds.test_ink if isinstance(st, tuple)]
            end = time.time() + 1.0
            while time.time() < end:
                if stop():
                    raise ds.RefereeError("stopped by request")
                time.sleep(0.02)
            out = {"action": "wait", "cells": old, "move": 0, "result": "", "lines": "", "why": "", "say": "", "slip": False}
            new, k = [c for c in drawn if old[c - 1] == "-"], len(calls)
            if which == "down" and k > 3:
                raise ds.RefereeError("no answer in 12 s")
            if which == "bad" and k in (3, 4, 7):
                raise ds.BadAnswer("the arm cannot draw in cell 5")
            if hand:
                return out
            if moved:
                return {**out, "action": "ask", "why": "sheet moved", "say": "Put the paper back."}
            if which == "unsure" and k in (3, 5):  # misreads the board now and then; the facts make it look again
                return {**out, "action": "over", "result": "O", "why": "misread"} if k == 5 else {**out, "action": "play", "move": old.index("-") + 1}
            if any(old[c - 1] == "X" for c in drawn) or len(new) > 2:
                return {**out, "action": "over", "result": "X", "why": "drew over one of your marks" if len(new) < 3 else "several marks", "say": "Cheat!"}
            if not new and not robot:
                return out
            cells = "".join("O" if c in new[:1] else "#" if c in new[1:] else old[c - 1] for c in range(1, 10))
            out |= {"cells": cells, "why": "two marks" if new[1:] else ""}
            if won(cells):
                return {**out, "action": "over", "result": won(cells), "say": "Well."}
            m = best(cells, "X", "O")
            return {**out, "action": "play", "move": m, "result": won(cells[:m - 1] + "X" + cells[m:]), "say": f"Move {k}."}

    class Watch(ds.HandWatch):
        """Knows whether the hand is there; answers after 1.5 s of arm time, like Claude."""
        def open(self):
            pass

        def close(self):
            self.stop()

        def look(self, frame):
            hand = world["hand"]
            time.sleep(1.5 / SPEED)  # the simulated arm is that much faster
            if which == "nowatch":
                raise ds.RefereeError("no answer in 12 s")
            return hand

    if judge != "live":
        ds.make_watch = Watch
        ds.make_player = Scripted
    said = []
    speak0 = ds.speak
    ds.speak = lambda t: (said.append(t), speak0(t)) if t else None

    open0 = ds.rig.open

    def open_warned():
        assert any("Hands off" in s for s in said), "the arm moved without a warning"
        open0()

    ds.rig.open = open_warned

    def person(cell, over=False):  # a hand-drawn nought: bigger, off-centre, wobbly
        cx, cy = game.cell_centre(cell)
        r, dx, dy = random.uniform(6.5, 9), random.uniform(-2, 2), random.uniform(-2, 2)
        a = np.linspace(0, 6.4, 24)
        w = random.uniform(0.85, 1.1)
        return tuple((cx + dx + r * w * np.cos(t), cy + dy + r * np.sin(t)) for t in a)

    async def turn(cells):
        world["hand"] = True
        await asyncio.sleep(0.5)
        with lock:
            ds.test_ink.extend(person(c) for c in cells)
        await asyncio.sleep(0.4)
        world["hand"] = False
        return time.time()

    async def run():
        t0 = time.time()
        reply = await ds.game_start(say="hello", robot_starts=None if which == "coin" else which != "random", easy=which == "random")
        assert reply.startswith("Started"), reply
        if which == "coin":  # both sides come up, and what is announced is what happens
            firsts = []
            for i in range(12):
                if i:
                    with lock:
                        ds.test_ink[:] = game.BOARD  # an empty board: no need to draw it each time
                    said.clear()
                    assert (await ds.game_start()).startswith("Started")
                while not any("coin" in s for s in said):
                    assert ds.busy() and time.time() - t0 < 120, said
                    await asyncio.sleep(0.02)
                first, line = ds.board["turn"], next(s for s in said if "coin" in s)
                assert line == ("The coin says I go first." if first == "robot" else "The coin says you go first. Your move!"), (line, first)
                firsts.append(first)
                await ds.game_end("")
            assert {"robot", "person"} == set(firsts), firsts
            return f"the arm started {firsts.count('robot')} of 12"
        if which == "stop":
            await asyncio.sleep(4)
            t = time.time()
            r = await ds.game_end("bye")
            assert not ds.busy() and "stopped by request" in r, r
            assert ds.rig.arm is None and time.time() - t < 10
            return f"stopped in {time.time() - t:.1f} s"
        if which == "hand":  # a hand while the board is being drawn
            await asyncio.sleep(6)
            world["hand"] = True
            await asyncio.sleep(2)
            assert any("hand" in s for s in said), said
            world["hand"] = False
        seen, delays, text, n = "", [], "", 0
        b = ds.board
        resting = lambda: ds.rig.arm is None or ds.rig.arm.q_cmd[1] < -90
        while "RESULT" not in text and "GAME OFF" not in text:
            assert time.time() - t0 < 160, "too long: " + text
            text = (await ds.game_watch("", 2))[0]
            seen += text + "\n"
            if b["active"] and b["matrix"] is not None and b["turn"] == "person" and not b["result"] and "-" in b["marks"] and resting():
                m = b["marks"]
                drawn = {cell_at(*np.mean(st, axis=0)) for st in ds.test_ink if isinstance(st, tuple)}
                if any(m[c - 1] == "-" for c in drawn):
                    continue  # Claude has not dealt with the last mark yet
                free = [c for c in range(1, 10) if m[c - 1] == "-"]
                n += 1
                cells = [random.choice(free)] if which in ("random", "moved", "blind") else [best(m, "O", "X")]
                if which in ("cheat2", "cheat3") and n == 1:
                    cells = free[:int(which[-1])]
                elif which == "overdraw" and n == 1:
                    cells = [m.index("X") + 1]
                if which == "moved" and n == 2:
                    world["shift"] = 60
                    while not any("ask" in f.name for f in ds.OUT.glob("turn_*")):
                        assert time.time() - t0 < 100, said
                        await asyncio.sleep(0.05)
                    world["shift"] = 0
                if which == "blind" and n == 2:
                    world["blind"] = True
                    continue
                left = await turn(cells)
                if which == "handstay" and n == 1:  # the hand comes back while the arm is drawing
                    while not (b["turn"] == "robot" and ds.rig.arm.q_cmd[1] > -8):
                        assert time.time() - left < 25, f"the arm did not start: {b['turn']}, {ds.rig.arm.q_cmd}"
                        await asyncio.sleep(0.01)
                    world["hand"] = True
                    await asyncio.sleep(1 if judge else 3)  # too short for the real Claude to be sure to see it
                    if not judge:
                        assert ds.rig.arm.q_cmd[1] < -60, "the arm did not back off"
                    world["hand"] = False
                if which == "early" and n == 1:  # draws the next mark before the arm is back at rest
                    while not (b["marks"].count("X") == 2 and b["turn"] == "person"):
                        assert time.time() - left < 25, "the arm did not answer"
                        await asyncio.sleep(0.01)
                    with lock:
                        ds.test_ink.append(person(best(b["marks"], "O", "X")))
                if which not in ("hand", "handstay", "early", "overdraw", "cheat3", "down"):
                    while b["active"] and not b["result"] and resting() and time.time() - left < 9:
                        await asyncio.sleep(0.01)
                    if b["active"] and not resting():
                        delays.append(time.time() - left)
        cells = b["marks"]
        end = await ds.game_end("bye")
        assert ds.rig.arm is None and not ds.camera.running and not ds.busy()
        assert "error" not in end, end
        if which in ("perfect", "hand", "early", "reuse", "bad", "unsure", "nowatch"):
            assert "a draw" in end and "RULING" not in seen, end + seen
        if which == "nowatch":
            assert "hand watch does not answer" in seen and any("keep clear" in s for s in said), seen
        if which == "cheat2":
            assert cells.count("#") == 1 and "RULING" in seen and "RESULT" in seen, seen
        if which in ("cheat3", "overdraw"):
            assert "X (you, the arm) wins" in end and "RULING" in seen, end
        if which == "moved":
            assert "fix something" in seen and "RESULT" in seen, end + seen
        if which == "blind":
            assert "camera failed" in end, end
        if which == "down":
            assert "no usable answer" in end, end
        struck = [s for s in ds.test_ink if any(s in game.win_strokes(w, e) for w in WINS for e in ((0, 0), (100, 100), (0, 100), (100, 0)))]
        rows = [w for w in WINS if all(cells[c - 1] == "X" for c in w)]  # the arm strikes through its own rows, nothing else
        assert len(struck) == (len(rows) if "X (you, the arm) wins" in end else 0), (struck, cells, end)
        if which == "random":
            assert "RESULT" in seen and (judge or "(the person) wins" not in end), end  # live: one slip on purpose
        if which == "handstay":
            assert "RESULT" in seen and (judge or "backed off" in seen), seen
        elif which != "hand":
            assert "backed off" not in seen, "false hand alarm: " + seen
        if which in ("reuse", "used"):  # an empty board on the paper is used again, a full one is not
            if which == "reuse":
                with lock:
                    ds.test_ink[:] = [s for s in ds.test_ink if s in game.BOARD]
            r = await ds.game_start()
            assert ("already on the paper" if which == "reuse" else "Nothing was drawn") in r, r
            await ds.game_end("")
        if judge:
            print("\n".join("   say: " + x for x in said))
        return f"{end}  {cells} | hand gone -> arm moving: {', '.join(f'{d:.1f}' for d in delays) or '-'} s"

    print(f"{name:13s} ok   {asyncio.run(asyncio.wait_for(run(), 170))}")


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] != "live":
        random.seed(int(sys.argv[2]) if len(sys.argv) > 2 else 1)
        try:
            main(sys.argv[1])
        except BaseException:
            traceback.print_exc()
            sys.stderr.flush()
            os._exit(1)  # the game's threads are still running; a normal exit would crash on them
    else:
        chosen = LIVE if len(sys.argv) > 1 else SCENARIOS
        t0, bad, todo, live = time.time(), 0, list(chosen), {}
        free_mb = int(next(x for x in open("/proc/meminfo") if x.startswith("MemAvailable")).split()[1]) // 1024
        # One scenario takes about 740 MB, its referee 320. Leave plenty: on 30 Dec 2026 tests used up the memory
        # and the system closed VS Code. If it does run short, the tests are the first to be killed.
        Path("/proc/self/oom_score_adj").write_text("1000")
        jobs = max(1, min(4, (os.cpu_count() or 4) // 3, (free_mb - 2500) // (1100 if chosen is LIVE else 800)))
        while todo or live:
            while todo and len(live) < jobs:
                s = todo.pop(0)
                out = tempfile.TemporaryFile("w+")
                live[s] = (subprocess.Popen([sys.executable, __file__, s], stdout=out, stderr=subprocess.STDOUT,
                                            env={**os.environ, "OMP_NUM_THREADS": "1"}), out)
            for s, (p, out) in list(live.items()):
                if p.poll() is not None:
                    out.seek(0)
                    text = out.read().strip()
                    log = [x for x in text.splitlines() if x.startswith(("say:", "game:", "draw", "camera", "claude", "asked"))]
                    print((text if chosen is LIVE else text.splitlines()[-1]) if p.returncode == 0 else f"{s:13s} FAIL {text.splitlines()[-1][:300]}\n   " + "\n   ".join(log[-12:]), flush=True)
                    bad += p.returncode != 0
                    del live[s]
            time.sleep(0.2)
        print(f"{len(chosen) - bad} of {len(chosen)} passed in {time.time() - t0:.0f} s")
        sys.exit(bool(bad))
