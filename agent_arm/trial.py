"""Run pick-and-place trials: a fresh headless Claude with only the arm tools, one per seed.

    .venv/bin/python trial.py --mode joints --trials 10
    .venv/bin/python trial.py --mode code --trials 10

Uses your Claude plan. Results, logs, code and video go to runs/trials_<time>_<mode>/."""

import argparse
import json
import time
from pathlib import Path

import headless

HERE = Path(__file__).resolve().parent
TASK = ("Put the red cube into the blue cup, using the robot arm tools. Success is judged from the final "
        "scene: the cube is inside the cup and the arm is not touching it. When you are done, or give up, "
        "answer with one sentence saying what happened.")
SHARED = (" Your /work folder is shared with earlier and later attempts at this task, with other object "
          "positions: look at it first, and leave helpers and notes that will make the next attempt easier.")
SYSTEM = "You control a robot arm through tools. You work alone; nobody will answer questions."


def one(run: Path, seed: int, mode: str, model: str, timeout: float, work: Path | None) -> dict:
    run.mkdir(parents=True)
    t0 = time.time()
    final, timed_out = headless.run(
        run, ["server.py"], {"AGENT_ARM_TRIAL": "1", "AGENT_ARM_SEED": str(seed), "AGENT_ARM_RUN": str(run),
                             "AGENT_ARM_CODE": "1" if mode == "code" else "0", "AGENT_ARM_WORK": str(work) if work else ""},
        TASK + (SHARED if work else ""), SYSTEM, model, timeout)
    ended = "timeout" if timed_out else "finished"
    try:
        result = json.loads((run / "result.json").read_text())
    except FileNotFoundError:
        result, ended = {"success": False}, "server did not start"
    return {"seed": seed, "success": result["success"], "ended": ended, "seconds": round(time.time() - t0),
            "turns": final.get("num_turns"), "usd_at_api_prices": final.get("total_cost_usd"),
            "calls": result.get("calls"), "said": final.get("result")}


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--mode", choices=["joints", "code"], default="code")
    ap.add_argument("--trials", type=int, default=1)
    ap.add_argument("--first-seed", type=int, default=0)
    ap.add_argument("--model", default="claude-opus-5-6")
    ap.add_argument("--timeout", type=float, default=900, help="seconds per trial")
    ap.add_argument("--keep-helpers", action="store_true",
                    help="code mode: all trials share one /work folder, so later ones can reuse earlier code")
    a = ap.parse_args()
    root = HERE / "runs" / f"trials_{time.strftime('%Y%m%d_%H%M%S')}_{a.mode}"
    results = []
    for seed in range(a.first_seed, a.first_seed + a.trials):
        results.append(one(root / f"seed{seed}", seed, a.mode, a.model, a.timeout,
                           root / "work" if a.keep_helpers else None))
        print(json.dumps(results[-1]), flush=True)
        (root / "summary.json").write_text(json.dumps(results, indent=1))
    print(f"{sum(r['success'] for r in results)} of {len(results)} succeeded; {root}")
