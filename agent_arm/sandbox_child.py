"""Runs inside bubblewrap. Its only link to the arm is a pipe to the server, which enforces the limits."""

import base64
import json
import sys
import traceback

import numpy as np


class Arm:
    MODEL_PATH = "/model/so101_new_calib_camera.xml"

    def __init__(self, inp, out):
        self._in, self._out = inp, out

    def _call(self, **msg):
        self._out.write(json.dumps(msg) + "\n")
        self._out.flush()
        reply = json.loads(self._in.readline())
        if "error" in reply:
            raise RuntimeError(reply["error"])
        return reply["result"]

    def joints(self) -> dict:
        return self._call(op="joints")

    def move(self, goal: dict | None = None, speed: float = 30.0, settle: bool = True, **joints) -> str:
        goal = {k: float(v) for k, v in {**(goal or {}), **joints}.items()}
        return self._call(op="move", goal=goal, speed=float(speed), settle=bool(settle))

    def look(self, camera: str = "wrist") -> np.ndarray:
        r = self._call(op="look", camera=camera)
        return np.frombuffer(base64.b64decode(r["data"]), np.uint8).reshape(r["shape"]).copy()

    def show(self, image: np.ndarray, label: str = ""):
        image = np.ascontiguousarray(image, dtype=np.uint8)
        self._call(op="show", label=label, shape=image.shape,
                   data=base64.b64encode(image.tobytes()).decode())


def main():
    inp, out = open(int(sys.argv[1]), "r"), open(int(sys.argv[2]), "w")
    arm = Arm(inp, out)
    code = json.loads(inp.readline())["code"]
    sys.path.insert(0, "/work")
    try:
        exec(compile(code, "<code>", "exec"), {"arm": arm, "np": np, "__name__": "__main__"})
    except BaseException:
        traceback.print_exc()
    sys.stdout.flush()


main()
