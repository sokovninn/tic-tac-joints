# Notes for coding agents

- `agent_arm/real.py play`, `real.py park`, and in `solver_arm/` `draw_server.py` (without `DRAW_SERVER_TEST=1`),
  `calibrate_paper.py`, `probe_paper.py`, `test_rest.py` and `draw_strokes.py` MOVE A REAL ROBOT ARM. Do not run
  them unless the person at the arm asks for it.
- Safe to run: `agent_arm/test_sim.py` (limits and sandbox print within a minute; the 8 scripted picks after them are slow) and
  `EXAMPLE_CALIBRATION=1 python solver_arm/test_game.py <scenario>` (about 740 MB of memory per scenario; do not
  run many at once).
- `agent_arm/` and `solver_arm/` share no code. The only link is `solver_arm/paper_calibration.json`, which
  `agent_arm/real.py` reads for its paper limit.
- `agent_arm/safety.py` and the limits in `real.py` are deliberately outside the sandbox that runs model-written
  code. Keep it that way.
- The code says "noughts and crosses"; the README says "tic-tac-toe". Same game.
- Results in the READMEs are measured (one game each). Do not round them into stronger claims.
