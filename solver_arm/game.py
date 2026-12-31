"""Noughts and crosses on paper: the shapes the arm draws, and straight top views of the board.

The camera looks at the paper from an angle. Claude points out the four line crossings in the photo
(referee.py); with their known positions in drawing millimetres they give the mapping between camera pixels
and the paper. Reading the board and judging the game is left to Claude.
"""

import cv2
import numpy as np

# Frame inset from the 100 mm drawing square. With 5 mm the arm had to stretch so far for the top-left
# corner that the joint-jump check in motion.py stopped it (29 Dec 2026).
EDGE = 15.0
CELL = (100 - 2 * EDGE) / 3
LINES = (EDGE + CELL, EDGE + 2 * CELL)
CENTRES = (EDGE + CELL / 2, 50.0, 100 - EDGE - CELL / 2)
MARK_MM = 7.0  # half-size of a cross, radius of a nought
WIN_OVER_MM = 9.0  # how far the winner's line runs past the centres of its outer cells
PX_PER_MM = 6
VIEW = 100 * PX_PER_MM

lo, hi = EDGE, 100 - EDGE
BOARD = [  # a plain #, in an order that keeps the way between the lines short
    [[LINES[0], lo], [LINES[0], hi]],
    [[LINES[1], hi], [LINES[1], lo]],
    [[hi, LINES[0]], [lo, LINES[0]]],
    [[lo, LINES[1]], [hi, LINES[1]]],
]
CROSSINGS_MM = np.array([[LINES[0], LINES[0]], [LINES[1], LINES[0]], [LINES[1], LINES[1]], [LINES[0], LINES[1]]],
                        dtype=np.float32)  # BL, BR, TR, TL


def cell_centre(cell: int):
    """Cells are numbered 1-9 like reading a page: 1 top-left, 3 top-right, 9 bottom-right."""
    row, col = divmod(cell - 1, 3)
    return CENTRES[col], CENTRES[2 - row]


def mark_strokes(cell: int, shape: str):
    cx, cy = cell_centre(cell)
    m = MARK_MM
    if shape == "X":
        return [[[cx - m, cy - m], [cx + m, cy + m]], [[cx - m, cy + m], [cx + m, cy - m]]]
    a = np.linspace(0, 2 * np.pi + 0.35, 20)  # a little past a full turn so the circle closes
    return [np.column_stack([cx + m * np.cos(a), cy + m * np.sin(a)]).round(2).tolist()]


def win_strokes(line, start=(50, 50)):
    """One straight line through three cells in a row, begun at the end nearer to `start` (where the pen is)."""
    a, b = np.array(cell_centre(line[0])), np.array(cell_centre(line[2]))
    over = (b - a) / np.linalg.norm(b - a) * WIN_OVER_MM
    ends = sorted((a - over, b + over), key=lambda p: np.linalg.norm(p - np.array(start)))
    return [[p.round(2).tolist() for p in ends]]


def view_matrix(crossings_px):
    """Matrix that turns a camera photo into a straight top-down picture of the drawing square. The four line
    crossings in the photo, in the order left, bottom, right, top: the camera stands so that these are the
    bottom-left, bottom-right, top-right and top-left corners of the middle cell."""
    target = np.column_stack([CROSSINGS_MM[:, 0], 100 - CROSSINGS_MM[:, 1]]) * PX_PER_MM
    return cv2.getPerspectiveTransform(np.float32(crossings_px), target.astype(np.float32))


def off_by_mm(crossings_px, matrix) -> float:
    """How far (at most) the crossings are from where the arm draws them, if `matrix` still holds."""
    seen = cv2.perspectiveTransform(np.float32(crossings_px).reshape(-1, 1, 2), matrix)[:, 0] / PX_PER_MM
    return float(np.linalg.norm(seen - np.column_stack([CROSSINGS_MM[:, 0], 100 - CROSSINGS_MM[:, 1]]), axis=1).max())


def top_view(photo, matrix):
    return cv2.warpPerspective(photo, matrix, (VIEW, VIEW), flags=cv2.INTER_CUBIC, borderValue=(255, 255, 255))


def labelled(view):
    """Top view with small cell numbers and plus signs at the expected crossings, for showing to Claude."""
    img = view.copy()
    for cell in range(1, 10):
        cx, cy = cell_centre(cell)
        cv2.putText(img, str(cell), (int((cx - CELL / 2 + 1) * PX_PER_MM), int((100 - cy - CELL / 2 + 4) * PX_PER_MM)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 140, 0), 2)
    for x, y in CROSSINGS_MM:
        cv2.drawMarker(img, (int(x * PX_PER_MM), int((100 - y) * PX_PER_MM)), (0, 200, 0), cv2.MARKER_CROSS, 22, 2)
    return img


def square_marks(photo, matrix):
    """The camera photo with green corner marks around the square in which the arm draws."""
    img, inv = photo.copy(), np.linalg.inv(matrix)
    a, b = EDGE - 3, 100 - EDGE + 3
    for x, y in ((a, a), (b, a), (b, b), (a, b)):
        ends = np.float32([[x, 100 - y], [x + (6 if x < 50 else -6), 100 - y], [x, 100 - y - (6 if y < 50 else -6)]]) * PX_PER_MM
        c, p, q = cv2.perspectiveTransform(ends.reshape(-1, 1, 2), inv).astype(int)[:, 0].tolist()
        cv2.line(img, c, p, (0, 200, 0), 2, cv2.LINE_AA)
        cv2.line(img, c, q, (0, 200, 0), 2, cv2.LINE_AA)
    return img
