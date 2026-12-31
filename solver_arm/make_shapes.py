"""Write the test drawings into strokes/: square, circle, grid, and all three together."""

from pathlib import Path

import numpy as np

from paper import render, save_strokes

OUT = Path(__file__).parent / "strokes"

square = [[[10, 10], [90, 10], [90, 90], [10, 90], [10, 10]]]
t = np.linspace(0, 2 * np.pi, 73)
circle = [np.column_stack([50 + 35 * np.cos(t), 50 + 35 * np.sin(t)])]
grid = [[[x, 10], [x, 90]] for x in (10, 30, 50, 70, 90)] + [[[10, y], [90, y]] for y in (10, 30, 50, 70, 90)]
cross = [[[10, 10], [90, 90]], [[10, 90], [90, 10]]]

for name, strokes in {
    "square": square,
    "circle": circle,
    "grid": grid,
    "test_all": square + circle + cross,
}.items():
    save_strokes(OUT / f"{name}.json", strokes)
    render([np.asarray(s) for s in strokes], OUT / f"{name}.png")
    print("wrote", OUT / f"{name}.json")
