# Rubik's Cube Solver — Kociemba Two-Phase (from scratch)

A solver for the make.fun `rubiks-cube-solver-01` bounty. One program answers
all 10 instances of a set in a single run, writing a move string per cube.

## How it works

- **Cubie model, derived from geometry.** Corners (permutation + orientation)
  and edges (permutation + orientation) are built from the 3D geometry of the
  cube: each facelet has a 3D position and outward normal, a face turn is a
  -90° rotation about the face normal, and the cubie move tables are read off
  by applying each quarter turn to the solved cube's facelets. Nothing is
  copied from any existing solver.
- **Kociemba's two-phase algorithm.**
  - Phase 1 searches (iterative deepening, half-turn metric) for a sequence
    that brings the cube into the G1 subgroup (corners and edges oriented,
    middle-slice edges in the slice), guided by a combined corner+edge
    orientation pruning table (2187 × 2048) and a UD-slice pruning table,
    both built at runtime by breadth-first search.
  - Phase 2 searches within G1 using only U/D quarter turns and R/F/L/B half
    turns, guided by (corner permutation, slice permutation) and (edge
    permutation, slice permutation) pruning tables, also built at runtime.
  - Many phase-1 solutions are tried (up to 1,200 per depth, over the minimal
    depth and three deeper depths), ranked by their phase-2 lower bound so the
    most promising ones are attempted first, and the shortest total is kept.
    Each cube gets a fixed budget of 4,000,000 search nodes. A final
    pass merges/cancels redundant consecutive moves on the same face.
- **No lookup tables are shipped.** Every move table and pruning table is
  derived at runtime from first principles, so the repository stays tiny.
- **Deterministic.** The search is budgeted by fixed node counts only — no
  wall clock, no randomness — so two executions write byte-identical outputs.

## Run locally

```sh
MAKEFUN_INPUT_DIR=<kit>/practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

Reads `<input>/<id>/cube.txt` (54-letter Kociemba facelet string) and writes
`<output>/<id>/solution.txt` (moves separated by spaces, e.g. `R U' F2`)
for every instance. Node 22, built-ins only, nothing to install.

## License

MIT — see LICENSE.
