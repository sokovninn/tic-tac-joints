"""Run model-written Python with no network, no devices and no files but the robot model and /work."""

import json
import os
import resource
import select
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
TIMEOUT_S = 180
MEMORY = 3 * 1024**3


def run(code: str, work: Path, handle, timeout: float = TIMEOUT_S) -> str:
    """`handle(msg) -> dict` serves the child's arm calls. Returns what the code printed."""
    to_child_r, to_child_w = os.pipe()
    from_child_r, from_child_w = os.pipe()
    python_dirs = {str(Path(p).resolve()) for p in (sys.prefix, sys.base_prefix)}
    cmd = ["bwrap", "--unshare-all", "--die-with-parent", "--new-session",
           "--proc", "/proc", "--dev", "/dev", "--tmpfs", "/tmp",
           "--setenv", "HOME", "/tmp", "--setenv", "OPENBLAS_NUM_THREADS", "4"]
    for d in ["/usr", "/lib", "/lib64", "/bin", *sorted(python_dirs)]:
        if Path(d).exists():
            cmd += ["--ro-bind", d, d]
    cmd += ["--ro-bind", str(HERE / "sandbox_child.py"), "/child.py", "--ro-bind", str(HERE / "model"), "/model",
            "--bind", str(work), "/work", "--chdir", "/work",
            sys.executable, "-u", "/child.py", str(to_child_r), str(from_child_w)]

    def limit():
        resource.setrlimit(resource.RLIMIT_AS, (MEMORY, MEMORY))
        resource.setrlimit(resource.RLIMIT_FSIZE, (50 * 1024**2,) * 2)

    with tempfile.TemporaryFile() as output:
        proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=output, stderr=output,
                                pass_fds=(to_child_r, from_child_w), preexec_fn=limit, env={"PATH": "/usr/bin:/bin"})
        os.close(to_child_r)
        os.close(from_child_w)
        note = ""
        deadline = time.monotonic() + timeout
        buf = b""
        try:
            with os.fdopen(to_child_w, "w") as out:
                out.write(json.dumps({"code": code}) + "\n")
                out.flush()
                while True:
                    left = deadline - time.monotonic()
                    if left <= 0 or not select.select([from_child_r], [], [], left)[0]:
                        note = f"\n[killed after {timeout:.0f} s]"
                        break
                    chunk = os.read(from_child_r, 1 << 16)
                    if not chunk:
                        break
                    buf += chunk
                    if len(buf) > 20_000_000:
                        note = "\n[killed: message too large]"
                        break
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        try:
                            reply = {"result": handle(json.loads(line))}
                        except Exception as e:
                            reply = {"error": f"{type(e).__name__}: {e}"}
                        out.write(json.dumps(reply) + "\n")
                        out.flush()
        except BrokenPipeError:
            pass
        finally:
            os.close(from_child_r)
            if note:
                proc.kill()
            try:
                proc.wait(10)
            except subprocess.TimeoutExpired:
                proc.kill()
        output.seek(0)
        text = output.read(200_000).decode(errors="replace")
    if len(text) > 6000:
        text = text[:3000] + "\n[... cut ...]\n" + text[-3000:]
    return text + note
