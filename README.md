# rubiks-cube-solver-20261206

[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/museweilejing923/rubiks-cube-solver-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/museweilejing923/rubiks-cube-solver-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-20261206)

A two-phase Rubik's Cube solver written from scratch for make.fun's
"Build the best Rubik's Cube solver, 6 December 2026" bounty. It reads ten
scrambled cubes from `/input/<id>/cube.txt` and writes a solution for each
to `/output/<id>/solution.txt` (half-turn metric), inside a 60-second,
1-CPU, 512 MB sandbox.

## How it works

Everything is derived at startup from a 3D sticker model: the cubie
permutation/orientation tables for all 18 moves, the coordinate move tables
(twist, flip, slice, corner perm, UD-edge perm, slice perm), and the
projection pruning tables. No precomputed data ships with the entry.

The search is Kociemba-style two-phase, tuned for short solutions:

- **Phase 1** enumerates G1 states (orientations fixed, slice edges in the
  slice) up to depth 12 with a coordinate DFS. Children are ordered by
  heuristic, nodes are pruned by an exact phase-1 distance ball (complete
  BFS levels around G1) and by a total-length bound from corner-permutation
  × corner-orientation projection tables. Every G1 state found is collected
  with its phase-1 path and a phase-2 lower bound.
- **Phase 2** runs IDA* (with next-bound jumping) on the candidates in
  lower-bound order. Its heuristic combines two projection tables, an exact
  (corner, UD-edge) projection ball, and an exact full-state distance ball
  around solved; when the search reaches the ball, the rest of the solution
  is reconstructed by exact descent. Phase-2 solutions are cached per state
  — candidates that share a G1 state reuse them, re-evaluating only the
  phase-boundary merge (adjacent same-face moves are simplified, including
  cascading cancellations, which regularly saves a move).
- **Deep pass**: cubes still at 19+ moves get an exact-depth phase-1
  enumeration to depth 13–14 (paths may pass through G1 and re-enter),
  sliced by first move so a budget cut still covers the whole tree, with
  phase 2 run on the collected candidates in lower-bound order. The deep
  pass runs on all three axes with budgets scaled to the incumbent length,
  so the hardest cubes get the largest share of the node budget.
- **Three axes**: the whole search runs on the UD, RL and FB axes by
  rotating the cube (with colour relabelling) and mapping moves back.
- All budgets are deterministic node counts — never the clock — so two
  runs write byte-identical output. Answers are written as soon as each
  pass improves them, so a timeout cannot leave a cube unanswered.
