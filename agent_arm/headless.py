"""Start a fresh headless Claude that has the arm's MCP server and nothing else: no shell, no files, no
settings or memory of yours. Uses your Claude plan."""

import json
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent


def run(folder: Path, server: list[str], server_env: dict, task: str, system: str, model: str, timeout: float,
        extra: tuple = ()) -> tuple[dict, bool]:
    """Runs to the end (or `timeout`); the transcript goes to folder/claude.jsonl. Returns Claude's final
    "result" message ({} if there is none) and whether the time ran out."""
    (folder / "mcp.json").write_text(json.dumps({"mcpServers": {"agent-arm": {
        "command": sys.executable, "args": [str(HERE / server[0]), *server[1:]], "env": server_env}}}))
    cmd = ["claude", "-p", task, "--model", model, "--system-prompt", system, "--tools", "",
           "--mcp-config", str(folder / "mcp.json"), "--strict-mcp-config", "--allowedTools", "mcp__agent-arm",
           "--setting-sources", "", "--disable-slash-commands", "--no-session-persistence",
           "--output-format", "stream-json", "--verbose", "--thinking-display", "summarized", *extra]
    env = {k: v for k, v in os.environ.items() if k != "CLAUDECODE" and not k.startswith("CLAUDE_CODE_")}
    env["CLAUDE_CODE_DISABLE_AUTO_MEMORY"] = "1"
    timed_out = False
    with open(folder / "claude.jsonl", "w") as out:
        try:
            subprocess.run(cmd, cwd=folder, env=env, stdin=subprocess.DEVNULL, stdout=out,
                           stderr=subprocess.STDOUT, timeout=timeout)
        except subprocess.TimeoutExpired:
            timed_out = True
    final = {}
    for line in (folder / "claude.jsonl").read_text().splitlines():
        if line.startswith("{") and '"type":"result"' in line:
            final = json.loads(line)
    return final, timed_out
