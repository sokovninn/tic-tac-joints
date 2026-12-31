"""One-screen page for watching a run: what the arm is doing, the cameras, what Claude says and thinks, and
where the time goes. Follows the newest run.

    .venv/bin/python viewer.py            # http://127.0.0.1:8765

Messages come from the run's claude.jsonl; thinking is the summary Claude Code returns, when it returns one."""

import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import timing

HERE = Path(__file__).resolve().parent
RUNS = HERE / "runs"
PORT = 8765

PAGE = """<!doctype html><meta charset=utf-8><title>Arm</title><style>
*{box-sizing:border-box;margin:0}body{height:100vh;overflow:hidden;background:#111;color:#e8e8e8;font:15px/1.4 system-ui,sans-serif;
display:grid;gap:8px;padding:8px;grid-template-rows:auto minmax(0,1fr) auto}
header{display:flex;gap:14px;align-items:center;padding:10px 16px;border-radius:10px;background:#222}
#state{font-size:26px;font-weight:700}#since{font-size:20px;color:#bbb}#run{margin-left:auto;color:#888;font-size:13px}
header.you{background:#d97706;animation:p 1s infinite alternate}header.you *{color:#fff}@keyframes p{to{filter:brightness(1.35)}}
header.arm{background:#1d4ed8}header.think{background:#4c3d8f}header.done{background:#166534}header.stop{background:#991b1b}
button{font:700 16px system-ui;border:0;border-radius:8px;padding:10px 22px;background:#dc2626;color:#fff;cursor:pointer}
main{display:grid;grid-template-columns:minmax(0,1.25fr) minmax(0,1fr);gap:8px;min-height:0}
#cams{display:grid;grid-auto-rows:minmax(0,1fr);gap:8px;min-height:0}
figure{position:relative;min-height:0;background:#000;border-radius:10px;overflow:hidden}
figure img{width:100%;height:100%;object-fit:contain}figcaption{position:absolute;left:8px;top:6px;font-size:12px;background:#000a;padding:2px 8px;border-radius:5px}
#side{display:flex;flex-direction:column;gap:8px;min-height:0}
.card{background:#1c1c1c;border-radius:10px;padding:10px 14px;min-height:0;overflow:auto;white-space:pre-wrap;overflow-wrap:anywhere}
.card b{display:block;font-size:11px;letter-spacing:.08em;text-transform:uppercase;color:#888;margin-bottom:4px}
#say{font-size:24px;flex:0 0 auto;max-height:22%}#thought{flex:1 1 0;color:#c9c4ff}#steps{flex:1 1 0}
table{width:100%;border-collapse:collapse;font-size:13px}td,th{padding:2px 6px;text-align:right;white-space:nowrap}
td:first-child,th:first-child{text-align:left}th{color:#888;font-weight:400;position:sticky;top:0;background:#1c1c1c}.slow{color:#fbbf24;font-weight:700}
footer{background:#1c1c1c;border-radius:10px;padding:8px 14px}#bar{display:flex;height:16px;border-radius:5px;overflow:hidden;background:#333}
#key{display:flex;gap:20px;margin-top:5px;font-size:13px;flex-wrap:wrap}#key i{display:inline-block;width:10px;height:10px;border-radius:3px;margin-right:5px}
</style>
<header id=head><span id=state>Loading</span><span id=since></span><span id=run></span><button id=stop>STOP ARM</button></header>
<main><div id=cams></div><div id=side><div class=card id=say></div><div class=card id=thought></div><div class=card id=steps></div></div></main>
<footer><div id=bar></div><div id=key></div></footer>
<script>
const $=id=>document.getElementById(id),colors={"model":"#8b5cf6","arm moving":"#3b82f6","cameras":"#14b8a6","waiting for you":"#f59e0b","speaking":"#ec4899","running code":"#84cc16"};
let stopped=false;$("stop").onclick=()=>fetch(stopped?"/resume":"/stop",{method:"POST",headers:{"X-Arm":"1"}});
function card(id,title,text){const e=$(id);if(e.dataset.t===text)return;e.dataset.t=text;e.innerHTML="<b></b>";e.firstChild.textContent=title;
e.append(text);e.scrollTop=e.scrollHeight}
async function tick(){try{const d=await(await fetch("/data")).json();
$("head").className=d.cls;$("state").textContent=d.state;$("since").textContent=d.since==null?"":d.since.toFixed(0)+" s";
$("run").textContent=d.run;stopped=d.stopped;$("stop").textContent=stopped?"Clear STOP":"STOP ARM";
const c=$("cams"),want=d.run+d.live.join()+(d.live.length?"":Object.values(d.images).map(s=>s.length).join());
if(c.dataset.k!==want){c.dataset.k=want;c.innerHTML="";const list=d.live.length?d.live.map(n=>[n+" (live)","/stream/"+n+"?"+d.run]):
Object.entries(d.images);for(const[n,src]of list){const f=document.createElement("figure"),i=new Image(),t=document.createElement("figcaption");
i.src=src;t.textContent=n;f.append(i,t);c.append(f)}}
card("say","Robot says",d.say||"...");card("thought","Claude thinks and says",d.thought||"...");
const s=$("steps"),k=JSON.stringify(d.steps);if(s.dataset.k!==k){s.dataset.k=k;
s.innerHTML="<b>Steps, newest first (seconds)</b><table><tr><th>step</th><th>model</th><th>tool</th></tr></table>";
for(const r of d.steps){const tr=s.lastChild.insertRow();[r.tool,r.model.toFixed(1),r.took.toFixed(1)].forEach((v,j)=>{const td=tr.insertCell();
td.textContent=v;if(j&&+v>=8)td.className="slow"})}}
const all=Object.values(d.totals).reduce((a,b)=>a+b,0)||1;$("bar").innerHTML="";$("key").innerHTML="";
for(const[n,v]of Object.entries(d.totals)){const p=document.createElement("div");p.style.cssText=`width:${100*v/all}%;background:${colors[n]}`;$("bar").append(p);
const l=document.createElement("span");l.innerHTML=`<i style="background:${colors[n]}"></i>`;l.append(`${n} ${v.toFixed(0)} s (${(100*v/all).toFixed(0)}%)`);$("key").append(l)}
const t=document.createElement("span");t.textContent=d.tokens[1]?`thinking ${d.tokens[0]} of ${d.tokens[1]} output tokens`:"";$("key").append(t)
}catch(e){$("state").textContent="Viewer is not running";$("head").className="stop"}setTimeout(tick,600)}tick()
</script>"""


def newest_log():
    return max(RUNS.rglob("claude.jsonl"), key=lambda p: p.stat().st_mtime, default=None)


class Run:
    """What the page shows of one run. Each call of `data` reads only what was added to claude.jsonl since the last."""

    def __init__(self, path: Path):
        self.path, self.pos, self.said, self.thought, self.partial, self.result = path, 0, "", "", "", None
        self.thinking, self.tokens, self.images = 0, [0, 0], {}

    def take(self, m: dict):
        if m.get("type") == "system" and m.get("subtype") == "thinking_tokens":  # sent when the thinking is not
            self.thinking = m.get("estimated_tokens") or self.thinking
        if m.get("type") == "stream_event":  # text arriving while the model is still writing
            delta = m["event"].get("delta", {})
            if delta.get("type") == "thinking_delta":
                self.partial += delta.get("thinking", "")
            self.tokens = [a + b for a, b in zip(self.tokens, timing.tokens([m]))]
            return
        if m.get("type") == "result":
            self.result = m.get("result") or m.get("subtype")
        content = m.get("message", {}).get("content")
        for c in content if isinstance(content, list) else []:
            if c["type"] == "thinking":
                self.thought, self.partial = c.get("thinking") or self.thought, ""
            elif c["type"] == "text" and m["type"] == "assistant":
                self.thought = c["text"]
            elif c["type"] == "tool_use":
                self.said, self.thinking = c["input"].get("say") or c["input"].get("text") or self.said, 0
            elif c["type"] == "tool_result" and isinstance(c.get("content"), list):
                camera = "camera"
                for p in c["content"]:
                    if p["type"] == "image":
                        self.images[camera] = f"data:{p['source']['media_type']};base64,{p['source']['data']}"
                    elif p.get("text", "").startswith("camera "):
                        camera = p["text"][7:].rstrip(":")

    def data(self, stopped: bool) -> dict:
        with open(self.path, "rb") as f:
            f.seek(self.pos)
            new = f.read()
        new = new[: new.rfind(b"\n") + 1]  # a half-written last line waits for the next call
        self.pos += len(new)
        for line in new.splitlines():
            try:
                self.take(json.loads(line))
            except ValueError:
                pass  # not JSON: something Claude Code printed
        run = self.path.parent
        log = timing.read(run / "log.jsonl")
        steps = timing.steps(run)
        now = time.time()
        last_end = max((s["end"] for s in steps), default=None)
        begun = next((e for e in reversed(log) if e.get("phase") == "begin"), None)
        busy = begun and begun["t"] >= (last_end or 0)
        quiet = now - max(self.path.stat().st_mtime, (run / "log.jsonl").stat().st_mtime if log else 0)
        since, thought = None, self.partial or self.thought
        if self.result is not None:
            state, cls, thought = "Finished", "done", str(self.result)
        elif stopped:
            state, cls = "STOPPED: the arm is holding", "stop"
        elif quiet > 90:
            state, cls = "Run is not active", ""
        elif busy and begun["tool"] == "wait":
            state, cls, since = "YOUR TURN", "you", now - begun["t"]
        elif busy:
            names = {"move": "Arm is moving", "say": "Speaking", "code": "Running its program"}
            state, cls, since = names.get(begun["tool"], "Looking"), "arm", now - begun["t"]
        else:
            state = "Claude is thinking" + (f" ({self.thinking} tokens)" if self.thinking else "")
            cls, since = "think", now - last_end if last_end else None
        live = sorted(p.stem[5:] for p in run.glob("live_*.jpg") if not p.stem.endswith(".tmp"))
        return {"run": str(run.relative_to(RUNS)), "state": state, "cls": cls, "since": since, "say": self.said,
                "thought": thought[-3000:], "steps": steps[::-1][:40], "totals": timing.totals(run) if steps else {},
                "tokens": self.tokens, "images": {} if live else dict(sorted(self.images.items())), "live": live,
                "stopped": stopped}


current, lock = None, threading.Lock()


def read_run() -> dict:
    global current
    stopped = (HERE / "STOP").exists()
    path = newest_log()
    if path is None:
        return {"run": "no run yet", "state": "No run yet", "cls": "", "since": None, "say": "", "thought": "",
                "steps": [], "totals": {}, "tokens": [0, 0], "images": {}, "live": [], "stopped": stopped}
    with lock:
        if current is None or current.path != path:
            current = Run(path)
        return current.data(stopped)


class Handler(BaseHTTPRequestHandler):
    def stream(self, name):
        """The newest run's live_<name>.jpg as a motion JPEG, for as long as the page is open."""
        log = newest_log()
        if log is None or name not in ("webcam", "wrist"):
            return self.send_error(404)
        path, seen = log.parent / f"live_{name}.jpg", 0
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        try:
            while True:
                stamp = path.stat().st_mtime_ns
                if stamp != seen:
                    seen, jpg = stamp, path.read_bytes()
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg))
                    self.wfile.write(jpg + b"\r\n")
                time.sleep(0.08)
        except OSError:
            pass  # the page was closed

    def reply(self, body: str, kind: str):
        self.send_response(200)
        self.send_header("Content-Type", kind + "; charset=utf-8")
        self.end_headers()
        self.wfile.write(body.encode())

    def do_GET(self):
        if self.path.startswith("/stream/"):
            return self.stream(self.path[8:].split("?")[0])
        if self.path == "/data":
            return self.reply(json.dumps(read_run()), "application/json")
        self.reply(PAGE, "text/html")

    def do_POST(self):
        # the custom header keeps other web pages from pressing these buttons
        if self.headers.get("X-Arm") != "1" or self.path not in ("/stop", "/resume"):
            return self.send_error(403)
        if self.path == "/stop":
            (HERE / "STOP").touch()
        else:
            (HERE / "STOP").unlink(missing_ok=True)
        self.reply("ok", "text/plain")

    def log_message(self, *args):
        pass


if __name__ == "__main__":
    print(f"http://127.0.0.1:{PORT}", flush=True)
    ThreadingHTTPServer(("127.0.0.1", PORT), Handler).serve_forever()
