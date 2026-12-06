# Rubik's Cube Solver — Kociemba Two-Phase (entry 1)

[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/shincanx/rubiks-cube-solver-01-run-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/shincanx/rubiks-cube-solver-01-run-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

A Rubik's Cube solver built for the [make.fun "Build the best Rubik's Cube solver, 6 December 2026" bounty](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206).

One program, `main.ts` (Node 22, standard library only, no dependencies), solves
10 cubes per run. It is a Kociemba two-phase solver written from scratch:

- cubie move tables **derived at startup from a 3D facelet model** (each face
  turn is a rotation of its layer, applied to the solved net and parsed back
  into cubies — no permutation table is typed in by hand);
- coordinates (twist, flip, slice, corner/edge permutations) with BFS pruning
  tables: (twist,slice), (flip,slice), (twist,flip) for phase 1 and
  (corner-perm,slice-perm), (edge-perm,slice-perm) for phase 2;
- every phase-1 solution (depth ≤ 12) is finished with an **optimal phase-2
  IDA\***, so each pass returns the shortest total it can find;
- each cube is tried in **6 variants** (3 axes × normal/inverse): the cube is
  rotated so each axis becomes the UD axis, solved in that frame, and the
  moves are mapped back (verified against the original cube before accepting);
- budgets are **node counts only** — no clock, no randomness — so two runs
  write identical bytes.

## Run locally

```sh
MAKEFUN_INPUT_DIR=<kit>/practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

## Measured results (official kit scorer)

| Set | Mean moves | Score | Solved |
| --- | --- | --- | --- |
| Practice (kit) | 19.1 | **700,906** | 10/10 |
| Random set 1 (kit generator) | 18.3 | 725,668 | 10/10 |
| Random set 2 (kit generator) | 18.6 | 744,323 | 10/10 |

Practice lengths: 19, 20, 20, 19, 19, 19, 20, 19, 20, 16. House two-phase
1.0.0 baseline on the practice set: 585,405 (mean 21.9 moves). This entry
beats it by ~115,500 points. Runtime ~10 s local (limit 60 s), deterministic.
