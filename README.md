# Rubik's Cube solver

An original implementation of Herbert Kociemba's two-phase algorithm for the
3x3x3 cube, written for make.fun's "Build the best Rubik's Cube solver"
bounty (`rubiks-cube-solver-01-run-20261206`).

Everything is derived at startup from the cube's geometry: facelets and
cubies are placed in 3D coordinates, the six quarter turns and the cubie
move tables are computed by rotating those coordinates, and the coordinate
move tables and pruning (pattern-database) tables are built from the cubie
model. No solver code or tables are copied from any existing implementation.

The search drives the cube into the subgroup `<U, D, R2, F2, L2, B2>` in
phase 1 (iterative deepening, pruned by slice/flip/twist pattern databases),
then solves inside the subgroup in phase 2 (bounded depth-first search,
pruned by corner/edge/slice/parity pattern databases). It keeps improving on
its first solution until a fixed node budget is spent, then repeats the
search from several whole-cube rotations and from the inverse cube, keeping
the shortest solution found. Budgets count search nodes, never the clock, so
two runs write identical bytes.

## Run

Node 22 runs the entrypoint directly:

```
node main.ts
```

It reads `/input/<id>/cube.txt` (a 54-letter facelet string, faces
U, R, F, D, L, B) for every instance in the set and writes
`/output/<id>/solution.txt` (moves separated by spaces, half-turn metric).
For a local run against the kit's practice set:

```
mkdir -p out
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

## Files

- `main.ts` — the whole solver (geometry, tables, search, driver)
- `LICENSE` — MIT
- `.makefun/owner.json` — make.fun wallet claim for this repository
