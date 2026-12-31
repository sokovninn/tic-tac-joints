"""Drawing coordinates, the paper calibration and previews.

A drawing is a list of strokes; a stroke is a list of [x, y] points in millimetres on a SIZE_MM square,
x to the right and y up, origin at the bottom-left corner as the picture is meant to be viewed.

The calibration holds the commanded tip position (base frame, metres) that puts the pen on each corner of
that square: bottom-left, bottom-right, top-right, top-left. Points in between are interpolated bilinearly,
which is exact at the corners and follows a tilted or slightly twisted sheet.
"""

import json
import os
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

HERE = Path(__file__).parent
CALIB_FILE = HERE / "paper_calibration.json"  # your own table: calibrate_paper.py, then probe_paper.py
if not CALIB_FILE.exists() and os.environ.get("EXAMPLE_CALIBRATION") == "1":  # tests without an arm
    CALIB_FILE = HERE / "paper_calibration.example.json"
SIZE_MM = 100.0
CORNER_NAMES = ["bottom-left", "bottom-right", "top-right", "top-left"]


def load_strokes(path) -> list[np.ndarray]:
    data = json.loads(Path(path).read_text())
    strokes = [np.array(s, dtype=float) for s in data["strokes"]]
    for s in strokes:
        if s.ndim != 2 or s.shape[1] != 2 or len(s) < 1:
            raise ValueError("each stroke must be a list of [x, y] points")
        if s.min() < 0 or s.max() > SIZE_MM:
            raise ValueError(f"stroke leaves the 0..{SIZE_MM:g} mm square")
    return strokes


def save_strokes(path, strokes):
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    data = {"size_mm": SIZE_MM, "strokes": [np.round(np.asarray(s), 2).tolist() for s in strokes]}
    Path(path).write_text(json.dumps(data))


def resample(stroke: np.ndarray, step_mm: float) -> np.ndarray:
    """Points every `step_mm` along the stroke, keeping the first and last point."""
    if len(stroke) == 1:
        return stroke.copy()
    seg = np.linalg.norm(np.diff(stroke, axis=0), axis=1)
    dist = np.concatenate([[0], np.cumsum(seg)])
    n = max(1, int(np.ceil(dist[-1] / step_mm)))
    d = np.linspace(0, dist[-1], n + 1)
    return np.column_stack([np.interp(d, dist, stroke[:, 0]), np.interp(d, dist, stroke[:, 1])])


class PaperMap:
    def __init__(self, corners_m, tilt_deg=None, stretch: float = 1.0, pen_z_mm: float = 0.0):
        self.pen_z_mm = pen_z_mm  # drawing height above the probed paper height that gave clean lines
        self.tilt_deg = tilt_deg  # pen tilt the corners were recorded with
        # Measured correction: the arm draws smaller than the model says, so commands are spread out from
        # the centre of the calibrated square by this factor (1.0 = trust the model).
        self.stretch = stretch
        self.corners = np.array(corners_m, dtype=float)  # 4 x 3
        if self.corners.shape != (4, 3):
            raise ValueError("need four corner positions")
        a, b, d = self.corners[0], self.corners[1], self.corners[3]
        normal = np.cross(b - a, d - a)
        self.normal = normal / np.linalg.norm(normal) * np.sign(normal[2])  # unit vector away from the table

    @classmethod
    def load(cls, path=CALIB_FILE):
        data = json.loads(Path(path).read_text())
        return cls(data["corners_m"], data.get("tilt_deg"), data.get("stretch", 1.0), data.get("pen_z_mm", 0.0))

    def to_base(self, xy_mm, height_mm: float = 0.0) -> np.ndarray:
        """Base-frame tip position for a drawing point, `height_mm` above the paper."""
        u, v = 0.5 + (np.asarray(xy_mm, float) / SIZE_MM - 0.5) * self.stretch
        bl, br, tr, tl = self.corners
        p = (1 - u) * (1 - v) * bl + u * (1 - v) * br + u * v * tr + (1 - u) * v * tl
        return p + self.normal * height_mm / 1000

    def report(self) -> str:
        c = self.corners
        sides = [np.linalg.norm(c[(i + 1) % 4] - c[i]) * 1000 for i in range(4)]
        diags = [np.linalg.norm(c[2] - c[0]) * 1000, np.linalg.norm(c[3] - c[1]) * 1000]
        return (
            f"sides {', '.join(f'{s:.1f}' for s in sides)} mm (ideal {SIZE_MM:g}); "
            f"diagonals {diags[0]:.1f}, {diags[1]:.1f} mm (ideal {SIZE_MM * 2**0.5:.1f}); "
            f"corner heights {', '.join(f'{z * 1000:.1f}' for z in c[:, 2])} mm"
        )


def render(strokes, path=None, px: int = 500, extra=None) -> Image.Image:
    """Picture of the strokes as they should look on paper. `extra` strokes are drawn in red on top."""
    img = Image.new("RGB", (px, px), "white")
    draw = ImageDraw.Draw(img)
    scale = px / SIZE_MM
    draw.rectangle([0, 0, px - 1, px - 1], outline=(200, 200, 200))

    def line(stroke, color, width):
        pts = [(x * scale, px - y * scale) for x, y in np.asarray(stroke)]
        if len(pts) == 1:
            pts = pts * 2
        draw.line(pts, fill=color, width=width, joint="curve")

    for s in strokes:
        line(s, (20, 40, 160), 4)
    for s in extra or []:
        line(s, (220, 40, 40), 2)
    if path is not None:
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        img.save(path)
    return img
