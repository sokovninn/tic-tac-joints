"""Numbers about one or more games, side by side.

    .venv/bin/python stats.py [run folder ...]     # default: the newest real run

Marker distance and drawing speed need a game played with --record."""

import json
import sys
from pathlib import Path

import numpy as np

import timing


def distance_m(run: Path) -> float | None:
    """How far the marker tip travelled, from the commanded joints and the arm's model."""
    path = run / "motion.csv"
    if not path.exists() or not path.stat().st_size:
        return None
    from ttt import PenLimits

    limits = PenLimits()
    rows = [line.split(",") for line in path.read_text().splitlines()]
    tips = np.array([limits.tip([*map(float, r[1:]), 8]) for r in rows if len(r) == 6])
    return float(np.linalg.norm(np.diff(tips, axis=0), axis=1).sum()) if len(tips) > 1 else None


def collect(run: Path) -> dict:
    messages = timing.read(run / "claude.jsonl")
    log = [e for e in timing.read(run / "log.jsonl") if "start" in e]
    calls, part = timing.steps(run), timing.totals(run)
    end = next((m for m in reversed(messages) if m.get("type") == "result"), {})
    think, _ = timing.tokens(messages)
    pictures = spoken = 0
    for m in messages:
        content = m.get("message", {}).get("content")
        for c in content if isinstance(content, list) else []:
            if c.get("type") == "tool_use":
                spoken += bool(c["input"].get("say") or c["input"].get("text"))
            elif c.get("type") == "tool_result" and isinstance(c.get("content"), list):
                pictures += sum(p.get("type") == "image" for p in c["content"])
    programs = sorted(run.glob("code_*.py"))
    far = distance_m(run)
    return {
        "model": ", ".join(end.get("modelUsage", {})) or None,
        "game length, s": round(end["duration_ms"] / 1000) if end else None,
        "Claude thinking and writing, s": round(part["model"]),
        "arm moving, s": round(part["arm moving"]),
        "waiting for the person, s": round(part["waiting for you"]),
        "longest pause to think, s": round(max((s["model"] for s in calls), default=0)),
        "thinking tokens": think,
        "tool calls": len(calls),
        "pictures Claude looked at": pictures,
        "poses the arm went to": sum(e.get("done", 0) + e.get("moves", 0) for e in log),
        "marker travelled, m": round(far, 1) if far is not None else None,
        "programs written": len(programs),
        "lines of code written": sum(len(p.read_text().splitlines()) for p in programs),
        "spoken lines": spoken,
        "API price (not charged on a plan), USD": round(end.get("total_cost_usd", 0), 2) if end else None,
    }


def table(runs: list[Path]) -> str:
    columns = []
    for run in runs:
        numbers = collect(run)
        (run / "stats.json").write_text(json.dumps(numbers, indent=1))
        columns.append(["-" if v is None else str(v) for v in numbers.values()])
        names = list(numbers)
    width = [max(len(run.name), *map(len, c)) for run, c in zip(runs, columns)]
    lines = [" " * 40 + "  ".join(r.name.rjust(w) for r, w in zip(runs, width))]
    return "\n".join(lines + [n.ljust(40) + "  ".join(c[i].rjust(w) for c, w in zip(columns, width)) for i, n in enumerate(names)])


if __name__ == "__main__":
    runs = [Path(a) for a in sys.argv[1:]] or [max(timing.RUNS.glob("real_*"), key=lambda p: p.stat().st_mtime)]
    print(table(runs))
