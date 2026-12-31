"""Claude plays the noughts and crosses game: it looks at camera pictures and decides nearly everything.

  Player.paper   is the sheet usable, is a board on it already, and where exactly are its lines?
  Player.turn    has the person finished, was it fair, what do I draw next, is the game over, what do I say?
  HandWatch      is a person's hand in the way while the arm draws?

It runs on the Claude subscription through `claude -p` processes kept open for the game (no API key; one for
the paper, closed once the board is found, and two for each of the other jobs). Every look is a new conversation (/clear in between), so an
earlier look cannot confuse the next one; what it should remember is written into the question.
The code only checks that an answer can be carried out (read_turn) and points out measured facts that do not
fit it (draw_server.doubts); Claude then decides again, and that stands. No answer raises RefereeError.
"""

import base64
import json
import os
import queue
import re
import shutil
import subprocess
import tempfile
import threading
import time
from pathlib import Path

import cv2
import numpy as np

import game

MODEL = "claude-opus-5-6"  # 30 Dec 2026: finds the grid to about 1 mm in 1.1 s; Sonnet 5.6 was less exact and took 3.4 s
ANSWER_S = 12.0  # an answer that takes longer than this is given up
MAX_TOKENS_IN = 12000  # a look is about 2000; more means /clear has stopped working

PAPER_RULES = """A small robot arm (pale plastic, resting at the left of the picture) plays noughts and crosses on a sheet of paper with a person. You are its eyes and its judgement. You get one webcam picture, 1280 x 720 pixels, x to the right, y down. The board is a plain # of four wobbly lines without a frame; the camera sees it at an angle, so it looks like a tilted diamond. If four green corner marks are in the picture, they are printed onto it and show the square on the paper where the arm draws; it cannot draw anywhere else. Without them, that place is on the open sheet beyond the gripper, a little above and right of the middle of the picture; ink right beside the gripper is outside it and does not matter.

Decide what the arm should do:
- draw: draw a new board there. The place should be free enough for a clear game: a few specks or faint old lines are fine, but old drawings that would be confused with the marks are not.
- use: an empty board is already there, in the arm's square, and can be played on.
- resume: only if you are told of an unfinished game, and the board there shows exactly those marks. Compare cell by cell (1-9, left to right, top to bottom; the lowest side of the diamond is the bottom row).
- ask: a person has to do something first, such as putting down a clean sheet or taking something away. Say what. Never have them draw for you.
With use and resume also give "grid": the four points where the lines cross (the corners of the middle cell), as exact as you can, to a few pixels: the leftmost, the lowest, the rightmost and the highest one.
"say" is spoken aloud to the person: at most 15 plain words. Always fill it in with ask; otherwise leave it empty.

Answer with one line of JSON only:
{"seen":"<a few words: what is in the arm's square>","action":"draw|use|resume|ask","grid":{"left":[x,y],"bottom":[x,y],"right":[x,y],"top":[x,y]} or null,"say":"<line or empty>"}"""

TURN_RULES = """You play noughts and crosses on paper through a small robot arm. You are {me}, a person at the table is {them} and draws by hand. You are also the referee: there is no other judge and no program that checks the rules. The board is a plain # of four wobbly lines without a frame. You get straightened camera pictures from above: BEFORE (when you last decided something) and NOW, or only NOW. Cells are numbered 1-9, left to right, top to bottom, by small green digits printed onto the picture. Small green plus signs, also printed on, show where the arm believes the lines cross. Marks may touch or cross the lines; a mark belongs to the cell that holds most of it. The outer cells are open; ink well outside the board, specks and ink already in BEFORE mean nothing.

Decide what to do right now:
- wait: it is the person's turn and they have not drawn yet, are still drawing (hand or pen in view, mark clearly unfinished), or something will clear by itself.
- play: it is your move and the board is free of hands and objects, so the arm draws your {me} in cell "move" at once. A slightly open or wobbly {them} counts. Play to win: take a win, else block a win, else make or stop a double threat, else centre, corners, sides.
- over: the game has ended without another move of yours: the person has three in a row, the board is full, or they cheated so badly that you win at once.
- ask: the person has to fix something first: the board is covered, the sheet has been swapped or turned, or it has slid so far (lines more than about a quarter of a cell from the green plus signs) that your mark would land wrongly. A smaller slip does not matter.
Fair play is yours to judge. Usual rulings: two marks in one turn, first time: the one that helps them less counts, the other becomes a dead cell (#) that counts for nobody. Three or more marks, drawing over or changing your mark, or cheating again: over, and you win. Otherwise prefer the mildest ruling that keeps the game fair.

"cells" is the board in NOW after your rulings and before your move, cell 1 to 9: X, O, - empty, # dead, ? cannot tell. Look at the picture; do not just repeat the settled marks.
"lines": before choosing, name in a few words every line where you or they have two and the third is empty.
"result": who has won once your move is drawn, X or O, or draw if the board is then full, else empty.
"why": a few words, only for a ruling, over or ask.
"say" is spoken aloud to the person: one sentence, at most 15 words, plain words, no cell numbers (say "the corner", "bottom middle"), no emoji. You are a cocky, good-humoured opponent: tease the move, the handwriting or the dithering, never the person's looks or intelligence. Be specific to what just happened and never repeat an earlier line. With play and over always say something; a ruling must be clear from it. With ask say what to fix, but leave it empty if you asked for the same thing in the last 15 seconds. With wait it is nearly always empty: speak only if something new and funny is happening or they have dithered for a long time since your last line. Never ask a question that needs an answer: you cannot hear. Mention nothing about the person that is not in the pictures.

Answer with one line of JSON only:
{{"cells":"<9 characters>","action":"wait|play|over|ask","lines":"<short>","move":<cell or 0>,"result":"X|O|draw|","why":"<short or empty>","say":"<line or empty>"}}"""


class RefereeError(Exception):
    """No answer. The text says why."""


class BadAnswer(RefereeError):
    """An answer that cannot be carried out; asking again may help."""


def picture(img):
    ok, data = cv2.imencode(".jpg", img, [1, 88])
    return {"type": "image", "source": {"type": "base64", "media_type": "image/jpeg", "data": base64.b64encode(data).decode()}}


def words(text):
    return {"type": "text", "text": text}


def parse(text) -> dict:
    try:
        return json.loads(re.search(r"\{.*\}", text, re.S)[0])
    except (TypeError, ValueError) as e:
        raise BadAnswer(f"unreadable answer: {text[:120]!r}") from e


def read_paper(text) -> dict:
    d = parse(text)
    out = {"action": d.get("action"), "say": str(d.get("say") or ""), "seen": str(d.get("seen") or ""), "grid": None}
    if out["action"] not in ("draw", "use", "resume", "ask"):
        raise BadAnswer(f"unknown action {out['action']!r}")
    if out["action"] in ("use", "resume"):
        try:
            grid = np.float32([d["grid"][k] for k in ("left", "bottom", "right", "top")])
            assert grid.shape == (4, 2) and cv2.isContourConvex(grid) and cv2.contourArea(grid) > 400
        except (TypeError, KeyError, ValueError, AssertionError, cv2.error) as e:
            raise BadAnswer("grid must hold the four crossings left, bottom, right and top") from e
        out["grid"] = grid
    return out


def read_turn(text) -> dict:
    """The answer as a checked dict. Raises BadAnswer if the arm could not carry it out."""
    d = parse(text)
    try:
        out = {"action": d.get("action"), "move": int(d.get("move") or 0), "slip": bool(d.get("slip")),
               **{k: str(d.get(k) or "") for k in ("cells", "lines", "result", "why", "say")}}
    except (TypeError, ValueError) as e:
        raise BadAnswer(f"unreadable answer: {text[:120]!r}") from e
    if out["action"] not in ("wait", "play", "over", "ask"):
        raise BadAnswer(f"unknown action {out['action']!r}")
    if out["action"] in ("play", "over"):
        if not re.fullmatch(r"[XO#-]{9}", out["cells"]):
            raise BadAnswer(f"cells {out['cells']!r} must be 9 characters of X, O, - and #")
        if out["result"] not in ("", "X", "O", "draw"):
            raise BadAnswer(f"unknown result {out['result']!r}")
    if out["action"] == "play" and (out["move"] not in range(1, 10) or out["cells"][out["move"] - 1] != "-"):
        raise BadAnswer(f"the arm cannot draw in cell {out['move']}: it is not empty in your cells {out['cells']}")
    if out["action"] == "over" and not out["result"]:
        raise BadAnswer("over needs a result")
    return out


def turn_question(before, now, cells, turn, me="X", added=0, seconds=0, history=(), lines=(), easy=False, note=""):
    """The message for one look. `cells`: settled marks. `turn`: "robot" or "person". `added`: the cell the arm
    has drawn in since BEFORE (0: none). `before` may be None."""
    text = [f"Settled marks so far, cell 1 to 9: {cells}."]
    if added:
        text.append(f"Since BEFORE the arm has drawn your {me} in cell {added}; that one is expected and settled.")
    text.append(f"It is the person's turn; it has lasted {seconds:.0f} seconds." if turn == "person" else "It is your move.")
    if history:
        text.append("The game so far: " + "; ".join(history) + ".")
    if easy:
        text.append('Go easy on them: once in this game make one believable slip instead of your best move, and add "slip":true to that answer.')
    if lines:
        text.append("Lines already spoken: " + " / ".join(lines))
    if note:
        text.append(note)
    out = [words("\n".join(text))]
    if before is not None:
        out += [words("BEFORE:"), picture(game.labelled(before))]
    return out + [words("NOW:"), picture(game.labelled(now))]


class Session:
    """One background Claude process. It answers one message at a time."""

    def __init__(self, rules):
        exe = shutil.which("claude") or str(Path.home() / ".local/bin/claude")
        # Without these variables it uses the subscription login, and does not think before it answers.
        env = {k: v for k, v in os.environ.items() if not k.startswith(("CLAUDE", "ANTHROPIC"))}
        env["MAX_THINKING_TOKENS"] = "0"
        try:
            self.proc = subprocess.Popen(
                [exe, "-p", "--model", MODEL, "--effort", "low", "--input-format", "stream-json", "--output-format", "stream-json",
                 "--verbose", "--system-prompt", rules, "--tools", "", "--strict-mcp-config", "--setting-sources", "",
                 "--safe-mode", "--no-session-persistence"],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, env=env,
                cwd=tempfile.gettempdir())
        except OSError as e:
            raise RefereeError(f"Claude Code could not be started: {e}") from e
        self.lines, self.charged = queue.Queue(), 0.0
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.proc.stdout:
            self.lines.put(line)
        self.lines.put(None)

    def close(self):
        self.proc.kill()
        self.proc.wait()

    def send(self, content):
        try:
            self.proc.stdin.write(json.dumps({"type": "user", "message": {"role": "user", "content": content}}) + "\n")
            self.proc.stdin.flush()
        except (OSError, ValueError) as e:
            raise RefereeError("the Claude process has ended") from e

    def result(self, end, check=lambda: None):
        """Wait for the result of the last message. `check` may raise to break off the wait."""
        while True:
            check()
            if time.time() > end:
                raise RefereeError(f"no answer in {ANSWER_S:.0f} s")
            try:
                line = self.lines.get(timeout=0.02)
            except queue.Empty:
                continue
            if line is None:
                raise RefereeError("the Claude process has ended")
            try:
                m = json.loads(line)
            except ValueError:
                continue
            if m.get("type") == "result":
                return m


class Claude:
    """Two sessions: one answers while the other is made ready, so that the next look
    does not wait for the last conversation to be wiped."""

    def __init__(self, rules, sessions=2):
        self.rules, self.sessions = rules, sessions
        self.lock = threading.Lock()
        self.all, self.ready, self.closed = [], [], False
        self.looks, self.seconds, self.dollars = 0, [], 0.0  # dollars: what the API would have charged

    def open(self):
        while True:
            with self.lock:
                if self.closed or len(self.all) >= self.sessions:
                    return
                s = Session(self.rules)
                self.all.append(s)
                self.ready.append(s)

    def close(self):
        with self.lock:
            self.closed, sessions = True, self.all
            self.all, self.ready = [], []
        for s in sessions:
            s.close()

    def _discard(self, s):
        with self.lock:
            if s in self.all:
                self.all.remove(s)
        s.close()

    def _count(self, s, m):
        self.looks += 1
        self.dollars += max(0.0, m.get("total_cost_usd", 0.0) - s.charged)
        s.charged = m.get("total_cost_usd", 0.0)

    def _recycle(self, s):
        """In the background: wipe the conversation and make `s` available."""
        try:
            s.send("/clear")
            s.result(time.time() + ANSWER_S)
            with self.lock:
                if s in self.all:
                    self.ready.append(s)
        except RefereeError:
            self._discard(s)

    def text(self, content, stop=lambda: False) -> str:
        """One message and the reply to it."""
        end = time.time() + ANSWER_S

        def check():
            if stop():
                raise RefereeError("stopped by request")

        while True:
            self.open()  # replaces a session that has failed
            with self.lock:
                s = self.ready.pop(0) if self.ready else None
            if s:
                break
            check()
            if time.time() > end:
                raise RefereeError("no free Claude process")
            time.sleep(0.02)

        began = time.time()
        try:
            s.send(content)
            m = s.result(began + ANSWER_S, check)
            self._count(s, m)
            self.seconds.append(time.time() - began)
            if m.get("is_error") or m.get("subtype") != "success":
                raise RefereeError(f"Claude reported a problem: {str(m.get('result') or m.get('subtype'))[:160]}")
        except RefereeError:
            self._discard(s)
            raise
        u = m.get("usage", {})
        if sum(u.get(k) or 0 for k in ("input_tokens", "cache_read_input_tokens", "cache_creation_input_tokens")) > MAX_TOKENS_IN:
            self._discard(s)
        else:
            threading.Thread(target=self._recycle, args=(s,), daemon=True).start()
        return str(m.get("result", ""))

    def summary(self) -> str:
        if not self.seconds:
            return "Claude gave no answer"
        s = sorted(self.seconds)
        return (f"{self.looks} looks by {MODEL} typically {s[len(s) // 2]:.1f} s, slowest {s[-1]:.1f} s, "
                f"worth ${self.dollars:.2f} at API prices")

class Player:
    """The three questions of a game share nothing but the model, so each has its own processes."""

    def __init__(self, me="X", them="O"):
        self.eyes, self.mind = Claude(PAPER_RULES, 1), Claude(TURN_RULES.format(me=me, them=them))

    def open(self):
        self.eyes.open()
        self.mind.open()

    def eyes_done(self):
        self.eyes.close()

    def close(self):
        self.eyes.close()
        self.mind.close()

    def paper(self, photo, note="", stop=lambda: False) -> dict:
        return read_paper(self.eyes.text(([words(note)] if note else []) + [picture(photo)], stop))

    def turn(self, content, stop=lambda: False) -> dict:
        return read_turn(self.mind.text(content, stop))

    def summary(self) -> str:
        return self.mind.summary()


HAND_RULES = """A small robot arm draws with a marker on a sheet of paper on a table, and a webcam watches it. You get one picture. Say whether a person's hand, fingers or forearm is in it over the paper or near the arm, where the moving arm could touch it.
The robot is not a hand: it is pale 3D-printed plastic with black motors, red, white and black wires and a small red light, and it may be anywhere in the picture, over the paper too. Warm lamp light can make the paper and the arm look skin-coloured. Drawings, shadows, boxes and other objects are not hands. A person far from the arm and the sheet does not count.
Answer with one word only: HAND or CLEAR. If part of something could well be a person's finger or hand, answer HAND."""

STALE_S = 6.0  # the arm does not go on moving if the newest verdict is older than this


class HandWatch:
    """Claude looking at the camera again and again while the arm draws: is a person's hand in the way?
    A verdict takes a second or two, so the arm reacts that much after the hand appears. If Claude does not
    answer twice in a row, `failed` says why and the watch no longer holds the arm."""

    def __init__(self, frame):
        self.frame = frame  # returns the newest camera picture
        self.claude = Claude(HAND_RULES)
        self.turn, self.failed, self.looks = 0, None, 0
        self.seen, self.at, self.began, self.picture = False, 0.0, 0.0, None

    def open(self):
        self.claude.open()

    def close(self):
        self.stop()
        self.claude.close()

    def start(self):
        """Look from now on; earlier verdicts no longer count."""
        self.turn += 1
        self.seen, self.at, self.began = False, 0.0, time.time()
        if not self.failed:
            threading.Thread(target=self._run, args=(self.turn,), daemon=True).start()

    def stop(self):
        self.turn += 1  # a look that is under way is finished and ignored

    def hand(self) -> bool:
        """Must the arm keep away? A hand was seen, or there has been no verdict for too long."""
        return not self.failed and (self.seen or time.time() - max(self.at, self.began) > STALE_S)

    def clear(self) -> bool:
        """Has a look since `start` found no hand?"""
        return bool(self.failed) or (self.at > 0 and not self.seen)

    def look(self, frame) -> bool:
        """One picture: is there a hand? Raises RefereeError if there is no usable answer."""
        word = self.claude.text([picture(cv2.resize(frame, (640, 360)))]).strip().upper().rstrip(".")
        if word not in ("HAND", "CLEAR"):
            raise BadAnswer(f"unreadable answer: {word[:80]!r}")
        return word == "HAND"

    def _run(self, turn):
        errors = 0
        while turn == self.turn:
            try:
                began, frame = time.time(), self.frame()
                hand = self.look(frame)
                errors = 0
            except Exception as e:
                errors += 1
                if errors >= 2 and turn == self.turn:
                    self.failed = str(e)
                    return
                continue
            if turn == self.turn:
                self.looks += 1
                if hand:
                    self.picture = frame
                self.seen, self.at = hand, began
