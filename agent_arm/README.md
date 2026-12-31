# agent_arm: Claude controls the arm with nothing task-specific built in

Versions 2 and 3 of [tic-tac-joints](../README.md). `real.py` drives the real arm; everything else is simulation.
The only thing it takes from `../solver_arm` is the measured paper plane (`paper_calibration.json`), for the limit
on pressing the marker into the table.
Every run is a fresh `claude -p` with the arm's tools and no shell or files (`headless.py`).

## What Claude gets in simulation

| Tool | Does |
|---|---|
| `look` | pictures from the `wrist` and `side` cameras |
| `get_joints` | joint angles and limits |
| `move_joints` | straight line in joint space |
| `run_code` | Python in a sandbox with the same three, plus the arm's model file (code mode only) |
| `reset_scene` | new positions (not in trials) |

No inverse kinematics, object detection or skills.

## Run

    cd agent_arm
    python test_sim.py                              # limits, sandbox, task is solvable
    python trial.py --mode joints --trials 10       # camera + joints only
    python trial.py --mode code --trials 10         # plus run_code
    python trial.py --mode code --trials 10 --keep-helpers   # trials share their code

Trials use your Claude plan. Each one is a fresh `claude -p` with no shell or file tools. Results, video,
code and logs are in `runs/`. For interactive use, register `server.py` with Claude Code (`mcp.example.json`); such a
session can also read the simulator's files, so do not count it as a trial.

## Safety layer (`safety.py`, not reachable from the sandbox)

Joint limits (1 degree margin), 45 deg/s, nothing below 4 mm above the table, stop when the arm is pushing
against something, and a file `STOP` here refuses motion. Gripper force is capped in the simulator only.

## Results

30 Dec 2026, Opus 5.6, seeds 0-9 in each mode, no kept helpers. "Released on command" comes from replaying
the logged moves and checking whether the cube left the gripper on an opening command.

| Mode | Success | Released on command | Fell into the cup by slipping | Median time | API-price estimate |
|---|---|---|---|---|---|
| joints | 10/10 | 7 | 3 | 99 s | 4.87 USD |
| code | 10/10 | 5 | 5 | 125 s | 5.23 USD |

The task is at ceiling, so it does not separate the two modes. The simulated grip lets the cube slip often;
fix that (or check it against the real gripper) before drawing conclusions, and make the task harder.
`test_sim.py`'s scripted pick succeeds on 7 of 8 seeds, so failures are not all the model's.

## Noughts and crosses (`ttt.py`, joints only)

`python ttt.py play`: marker in the gripper, pre-drawn board, scripted O. Claude gets `look`,
`get_joints`, `move_joints` (a list of joint waypoints) and `end_turn`.
One game, 30 Dec 2026, Opus 5.6: draw, 5 of 5 X's in their cells, 172 s, 0.64 USD at API prices; the first X
has extra strokes. The sim is forgiving: the marker writes anywhere from 1 mm above to 8 mm below the paper
with no friction, sag or lag.

## Watching a run

`python viewer.py`, then open http://127.0.0.1:8765: the live cameras (or, in simulation, the pictures the model got),
what the arm says, Claude's messages, the time of every step and the STOP button, for the newest run.

## Real arm (`real.py`)

    python real.py check                             # reads joints and cameras, nothing moves
    python real.py play --model claude-sonnet-5-6    # MOVES THE ARM; Ctrl-C or `touch STOP` stops it
    python real.py park                              # back to rest, motors off

| Tool | Does |
|---|---|
| `look` | pictures from `webcam` and `wrist`, measured joints |
| `move_joints` | a list of joint waypoints, each may have its own speed; then joints and pictures |
| `wait` | sleeps the seconds Claude asks for (at most 3), then joints and pictures |
| `say` | speaks a line (`move_joints` and `wait` can also speak) |

Nothing in the tools knows about boards, ink or turns, and nothing detects changes: Claude compares the
pictures and decides whether the person has moved. The game is only in the task text in `play()`.

What stays in code is protection for the arm and the person: joint limits, 35 deg/s, the arm not below 4 mm and
the marker not more than 6 mm below the measured paper plane (by the model's geometry), a stop when a joint is
10 degrees behind its command, and the `STOP` file (also the viewer's button). These refuse or end a move and
say why; they do not steer it.

`--effort low` is the default (`--model`, `--effort` to change). Thinking cannot be turned off for Sonnet 5.6 from
Claude Code (`MAX_THINKING_TOKENS=0` and `alwaysThinkingEnabled: false` were tried, 31 Dec 2026).

Timing: `play` prints where the time went; `python timing.py [run]` does it for the newest or a named
run. The viewer shows it live and has a STOP button.

Games so far (Sonnet 5.6 unless said):

| Date | Result | Total | Model | Arm and pictures | Waiting for the person |
|---|---|---|---|---|---|
| 30 Dec, 10-20 deg/s, default effort | 3 clean X | 372 s | 180 s | 205 s | not separated |
| 31 Dec, effort low, change detector | win, first X smeared | 613 s | 184 s | about 100 s | about 345 s |

After the 31 Dec game the change detector was removed (it missed faint lines, and each miss cost a timeout of up to a minute),
one call can now hold approach, strokes and retreat at different speeds, and the pause after each waypoint
lasts only until the arm rests. The three recorded games below were played in this form.

## Recorded games, 31 Dec 2026

Claude Sonnet 5.6, effort low, one game each, so these are observations and not a benchmark.

| | Joints only | Code, empty start | Code, reusing its files |
|---|---|---|---|
| Result | Claude won | draw | Claude won |
| Game length | 199 s | 399 s | 278 s |
| Claude thinking and writing | 103 s | 136 s | 72 s |
| Arm moving | 55 s | 141 s | 136 s |
| Waiting for the person | 34 s | 62 s | 43 s |
| Pictures looked at | 54 | 78 | 55 |
| Programs written / lines | 0 | 16 / 286 | 9 / 91 |
| API-price estimate | 0.33 USD | 0.52 USD | 0.30 USD |

Joints only was the fastest game and drew the most readable X's. With its own code Claude thought less on reuse,
but its programs draw in small corrected steps, so the arm moved for longer and the X's were messier.
`../examples/` has the joints-only transcript and the programs it wrote.

## Code on the real arm (`real.py play --code`)

Adds `run_code`: Claude writes Python that runs in the sandbox (`sandbox.py`) and may use `arm.joints()`, `arm.move()`,
`arm.look()`, `arm.show()` and the arm's model file. We supply no helpers. Its files are in `work_real/` (`/work` for the
code), kept between games and put into the next game's prompt; `--fresh` moves them aside and starts empty. Every
program is also saved in the run folder as `code_NNN.py`. Moves pass the same limits as `move_joints`; a program is
killed after 90 s, and after a blocked arm or STOP it cannot move again. Without `--code` nothing changes.

## Recording and stats

`real.py play --record` saves `webcam.mp4`, `wrist.mp4` (30 fps, real time), `motion.csv` (every command) and
`recording.json` (start times) in the run folder. The robot says "Recording" at the start, so that phone footage can be
lined up by sound. `play` ends with a table of numbers; `python stats.py RUN_A RUN_B` compares games.
