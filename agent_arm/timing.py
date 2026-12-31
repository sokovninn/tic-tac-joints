"""Where a run's time went, from the start and end times the arm server writes to log.jsonl.

    .venv/bin/python timing.py [run folder]     # default: the newest real run

"model" is the gap between one tool finishing and the next starting: thinking, writing and network."""

import json
import sys
from pathlib import Path

RUNS = Path(__file__).resolve().parent / "runs"
KINDS = {"move": "arm moving", "wait": "waiting for you", "say": "speaking", "code": "arm moving"}  # anything else: cameras


def read(path: Path) -> list[dict]:
    out = []
    if path.exists():
        for line in path.read_text(errors="replace").splitlines():
            try:
                out.append(json.loads(line))
            except ValueError:
                pass  # a half-written last line
    return out


def steps(run: Path) -> list[dict]:
    """Finished tool calls, each with the model time that came before it."""
    done, last = [], None
    for e in sorted((e for e in read(run / "log.jsonl") if "start" in e), key=lambda e: e["start"]):
        done.append({"tool": e["tool"], "model": max(0.0, e["start"] - last) if last else 0.0,
                     "took": e["t"] - e["start"], "moving": e.get("moving"), "end": e["t"]})
        last = max(e["t"], last or 0)
    return done


def totals(run: Path) -> dict:
    out = {"model": 0.0, "arm moving": 0.0, "cameras": 0.0, "waiting for you": 0.0}
    for s in steps(run):
        out["model"] += s["model"]
        moving = s["took"] if s["moving"] is None else s["moving"]
        kind = KINDS.get(s["tool"], "cameras")
        out[kind] = out.get(kind, 0.0) + moving
        rest = "running code" if s["tool"] == "code" else "cameras"  # after a move: the pictures
        out[rest] = out.get(rest, 0.0) + s["took"] - moving
    return out


def tokens(messages: list[dict]) -> tuple[int, int]:
    """(thinking tokens, all output tokens) in these lines of claude.jsonl."""
    think = out = 0
    for m in messages:
        if m.get("type") == "stream_event" and m["event"].get("type") == "message_delta":
            u = m["event"].get("usage", {})
            out += u.get("output_tokens", 0)
            think += (u.get("output_tokens_details") or {}).get("thinking_tokens", 0)
    return think, out


def report(run: Path) -> str:
    total = totals(run)
    everything = sum(total.values()) or 1
    lines = [f"  {k:16s} {v:6.1f} s  {v / everything:4.0%}" for k, v in sorted(total.items(), key=lambda kv: -kv[1])]
    think, out = tokens(read(run / "claude.jsonl"))
    if out:
        lines.append(f"  thinking was {think} of {out} output tokens ({think / out:.0%})")
    calls = steps(run)
    lines.append(f"  {len(calls)} tool calls: " + ", ".join(f"{sum(s['tool'] == t for s in calls)} {t}" for t in sorted({s["tool"] for s in calls})))
    slow = sorted(calls, key=lambda s: -s["model"])[:3]
    lines.append("  longest model pauses: " + ", ".join(f"{s['model']:.0f} s before {s['tool']}" for s in slow))
    return "\n".join(["time by part:", *lines])


if __name__ == "__main__":
    run = Path(sys.argv[1]) if len(sys.argv) > 1 else max(RUNS.glob("real_*"), key=lambda p: p.stat().st_mtime)
    print(run.name)
    print(report(run))
