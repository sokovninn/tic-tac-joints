# tic-tac-joints

**An LLM plays tic-tac-toe with a real robot arm by choosing every joint angle itself.** No training, no
demonstrations, no inverse kinematics: Claude looks at two cameras, moves a low-cost SO-101 arm (LeRobot) joint by
joint, and draws its X's with a marker.

<p align="center">
  <img src="media/demo.gif" width="360" alt="A robot arm holding a marker draws an X on a hand-drawn tic-tac-toe grid while captions show Claude's trash talk">
</p>

The repository holds three ways of giving the same game to the same arm, and what happened with each:

| Version | Who does what | Folder | Result on the real arm |
|---|---|---|---|
| 1. Solver | Code does calibration, inverse kinematics and strokes. Claude looks at a camera picture and decides: where the grid is, whose turn it is, which cell to take. | [`solver_arm/`](solver_arm/) | Fast and neat: about 8 s per X |
| 2. Joint angles | Claude gets camera pictures and one tool that moves to the joint angles it names. Nothing in the code knows about boards, ink or turns. | [`agent_arm/`](agent_arm/) | Won a game in 3:19; the last X landed a little outside the lines |
| 3. Its own code | As version 2, plus a sandbox where Claude may write Python and keep its files for later games. No helpers supplied. | [`agent_arm/`](agent_arm/) with `--code` | Less thinking once it reused its code, but slower games and messier X's |

**The short conclusion:** a general-purpose LLM can drive a robot arm joint by joint with no task-specific
training, but for now it is slow and imprecise next to ordinary robotics code.

## Contents

- [Results](#results)
- [What Claude is given](#what-claude-is-given)
- [Try it in simulation (no robot)](#try-it-in-simulation-no-robot)
- [Run it on a real SO-101](#run-it-on-a-real-so-101)
- [Safety](#safety)
- [Questions](#questions)
- [Related projects](#related-projects)
- [Licence](#licence)

## Results

Three games on the real arm, 31 Dec 2026, Claude Sonnet 5.6. **One game per setup**, so read these as
observations, not as a benchmark.

| | Joint angles only | Own code, empty start | Own code, reusing its files |
|---|---|---|---|
| Result | Claude won | draw | Claude won |
| Game length | 199 s | 399 s | 278 s |
| Claude thinking and writing | 103 s | 136 s | 72 s |
| Arm moving | 55 s | 141 s | 136 s |
| Pictures Claude looked at | 54 | 78 | 55 |
| Programs written | 0 | 16 | 9 |
| The X's | readable | scribbles | scribbles |

What the numbers say:

- **Thinking was the bottleneck.** In the joint-angles game, more than half of the time was the model thinking.
- **Its own code helped only on reuse.** The first game with code was the slowest, while Claude worked out its own
  geometry. Reusing those files cut thinking to 72 s (30% less than joint angles only, 47% less than the first code
  game).
- **Less thinking did not make a faster game.** Its programs draw in many small corrected steps, so the arm moved
  for longer and the marks got worse.
- **The solver version is in another league for speed and precision**, at the price of calibration and code written
  for this one task.

The joint-angles game is in the GIF above. [`examples/joints_only_game/`](examples/joints_only_game/) has its
abridged transcript, including Claude's reasoning about which way each joint turns.
[`examples/claude_code/`](examples/claude_code/) has the programs Claude wrote for itself.

## What Claude is given

In versions 2 and 3 the model gets this text, the task ("play tic-tac-toe as X, you move first, tease the
person"), and nothing else about the arm:

> A REAL 5-joint SO-101 arm holds a marker in its gripper, over a table. A person sits at the table. Joints and
> their allowed degrees: {limits}. Cameras: 'webcam' (fixed) and 'wrist' (on the arm). The arm is soft: under
> gravity it hangs some millimetres below its command, and it lags when the marker drags. Nothing tells you the
> marker's height except the pictures, and nothing watches the scene for you: what happened is yours to judge from
> the pictures. [...]

| Tool | Does |
|---|---|
| `look` | pictures from both cameras and the measured joint angles |
| `move_joints` | goes through a list of joint-angle waypoints, each with its own speed |
| `wait` | pauses up to 3 s, then returns pictures: how it gives the person time |
| `say` | speaks a line aloud |
| `run_code` | version 3 only: runs Python it wrote, in a sandbox, with the same arm functions |

![The two camera views Claude gets: the wrist camera looking along the marker, and the fixed camera looking at the paper](media/what_claude_sees.jpg)

What stays in fixed code is protection, not skill: straight moves between the angles Claude picks, joint limits, a
speed cap, a limit on pressing into the table, a stop when the arm is blocked, and a STOP file.

It is zero-shot in the sense of no training and no examples. It is not first-try: Claude works by moving, looking
and correcting, and made about 17 exploratory moves before its first X.

## Try it in simulation (no robot)

The simulation uses MuJoCo and the SO-101 model. Linux only.

```bash
git clone https://github.com/sokovninn/tic-tac-joints.git && cd tic-tac-joints/agent_arm
python -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt

python test_sim.py              # limits and sandbox checks (first minute), then 8 slow scripted picks; no LLM
python ttt.py play              # one simulated game played by Claude
python viewer.py                # watch the newest run at http://127.0.0.1:8765
```

- `test_sim.py` needs [`bubblewrap`](https://github.com/containers/bubblewrap) (`bwrap`) for the sandbox test and
  EGL for rendering (`MUJOCO_GL=osmesa` is a fallback).
- `ttt.py play` and `trial.py` start a headless [Claude Code](https://claude.com/claude-code) (`claude -p`), so they
  need the `claude` command, logged in. With `ANTHROPIC_API_KEY` set they are billed per token; otherwise they use
  your Claude plan. Check that your plan's terms cover scripted use. The joint-angles game on the real arm cost
  about 0.33 USD at API prices.

More detail, including a simulated pick-and-place comparison, is in [`agent_arm/README.md`](agent_arm/README.md).

## Run it on a real SO-101

You need an assembled and calibrated SO-101 follower arm ([LeRobot](https://github.com/huggingface/lerobot)), a
marker taped into the gripper, a fixed webcam and a wrist camera, and paper on the table. Read [Safety](#safety)
first.

```bash
pip install "lerobot[feetech]"
export ARM_PORT=/dev/serial/by-id/<your arm>        # default /dev/ttyACM0
export ARM_WEBCAM='*<part of the name under /dev/v4l/by-id/>*'
export ARM_WRIST_CAM='*<part of the name under /dev/v4l/by-id/>*'

cd solver_arm
python calibrate_paper.py       # steer the marker to the four corners of the paper, once per table setup
python probe_paper.py           # measure the paper height by touch

cd ../agent_arm
python real.py check            # reads joints and cameras, nothing moves
python real.py play             # MOVES THE ARM: joint angles only. Draw a grid, then play O
python real.py play --code      # version 3: Claude may write and keep programs
python real.py park             # back to rest, motors off
```

Version 1 runs as an MCP server for Claude Code: see [`solver_arm/README.md`](solver_arm/README.md).

## Safety

A language model decides every motion in versions 2 and 3. Treat the arm accordingly.

- **What the limits are.** Joint ranges, at most 35 degrees per second, nothing below the table, the marker at most
  6 mm below the measured paper plane, and a stop when a joint is 10 degrees behind its command. These are
  geometric checks on a model of the arm.
- **What they are not.** There is no force sensing and, in versions 2 and 3, no detection of hands. The first move
  to the ready pose is not checked. The paper limit is only as good as your own `paper_calibration.json`.
- **Stopping.** `touch agent_arm/STOP` or the viewer's STOP button ends motion. Ctrl-C leaves the motors on and
  holding. Stay within reach of the power switch, start from the rest pose, and keep hands and face out of reach
  while it moves.
- **The sandbox for model-written code** uses bubblewrap: no network, a private file tree, memory and time limits.
  It has no seccomp filter and no process-count limit, so the kernel is the boundary. It protects the computer, not
  the person at the table: sandboxed code can still move the arm anywhere inside the limits.
- **Privacy.** Camera pictures of your table and room are sent to the model provider.

This is a hobby experiment, provided as is.

## Questions

**Can an LLM control a robot arm without inverse kinematics?**
Yes, for a slow, forgiving task. Claude worked out which way each joint moves from the pictures and drew
recognisable X's in the right cells. It was several times slower than the solver version.

**Is this a vision-language-action model or a trained policy?**
No. Nothing here is trained or fine-tuned. It is a general LLM called through its normal interface, with tools.

**Which models were used?**
Claude Sonnet 5.6 for versions 2 and 3 (it thought fastest here), Claude Opus 5.6 as the referee in version 1 (it
found the grid most exactly).

**Does it work with the SO-100?**
Untested. The model files and limits are for the SO-101.

**Why tic-tac-toe?**
It needs seeing, deciding, drawing in the right place and taking turns with a person, and a mistake is obvious to
anyone watching.

## Related projects

- [IliaLarchenko/robot_MCP](https://github.com/IliaLarchenko/robot_MCP): an MCP server and agent for the
  SO-ARM100/101, the best-known LLM-controls-this-arm project.
- [fport/so101-xox](https://github.com/fport/so101-xox) and
  [Hashtag-Robotics/so101-tic-tac-toe](https://github.com/Hashtag-Robotics/so101-tic-tac-toe): tic-tac-toe on the
  SO-101 with trained policies doing the moving.
- [Language Models as Zero-Shot Trajectory Generators](https://arxiv.org/abs/2310.11604): an LLM writing
  end-effector trajectories with no training.

What is different here: the model commands raw joint angles, the arm draws with a marker, and the same task is run
three ways with timings.

## Licence

MIT for the code ([LICENSE](LICENSE)). The SO-101 model files come from
[TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) under Apache 2.0 ([NOTICE](NOTICE)).
Not affiliated with Anthropic, Hugging Face or TheRobotStudio.
