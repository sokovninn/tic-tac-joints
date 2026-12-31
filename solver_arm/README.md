# solver_arm: code moves the arm, Claude decides

Version 1 of [tic-tac-joints](../README.md). The arm draws with a marker on a 100 x 100 mm square of paper. Code
does the robotics: inverse kinematics (placo), a paper plane measured by touch, strokes that are corrected from the
measured joints. Claude looks at a webcam picture and decides: whether the paper is usable and where the grid is,
when the person has finished, what is fair, which cell to take, when the game is over.

It runs as an MCP server for [Claude Code](https://claude.com/claude-code).

| Tool | Does |
|---|---|
| `preview`, `draw` | check a drawing given as strokes in millimetres, then draw it after a person approves it in a window |
| `status`, `stop`, `photo` | progress, stop and lift the pen, a picture of the paper |
| `game_start`, `game_watch`, `game_end` | a hands-free tic-tac-toe game: the server plays and referees with Claude's decisions |
| `say` | a spoken line |

## Test without a robot

    pip install -r requirements.txt
    EXAMPLE_CALIBRATION=1 python test_game.py          # all scripted scenarios, no LLM; about 740 MB of memory each
    EXAMPLE_CALIBRATION=1 python test_game.py cheat3   # one scenario
    python test_game.py live                           # whole games decided by Claude (needs the `claude` command)

`EXAMPLE_CALIBRATION=1` uses the example motor and paper calibration in this folder when you have none of your own.
It is for tests only: never draw on a real table with someone else's calibration.

## On a real SO-101

1. Calibrate the arm with LeRobot (`lerobot-calibrate`), tape a marker into the gripper, set `ARM_PORT` and
   `ARM_WEBCAM` (see the main README).
2. `python calibrate_paper.py`: steer the marker tip to the four corners of the square with the keyboard.
3. `python probe_paper.py`: the arm lowers the marker at each corner until it touches, to measure the paper height.
4. Copy `mcp.example.json` into your Claude Code MCP settings with the real path, then ask Claude to draw
   something or to start a game.

A free drawing starts only after a person clicks "Draw it" in a window on the robot's computer; the model cannot
give that approval. A game starts after a spoken warning. `stop` lifts the pen and returns the arm to rest.

## Files

| File | What |
|---|---|
| `draw_server.py` | the MCP server and the game loop |
| `referee.py` | the questions put to Claude and its background processes (Opus 5.6: it found the grid to about 1 mm in about 1 s) |
| `kin.py`, `paper.py`, `motion.py`, `arm.py` | kinematics, paper plane, stroke motion, arm driver |
| `game.py` | board geometry and marks |
| `strokes/` | example drawings |
| `test_game.py`, `test_data/` | simulated games on real webcam photos |
