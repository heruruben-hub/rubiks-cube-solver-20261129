# Rubik's Cube solver — make.fun entry

A from-scratch implementation of Kociemba's two-phase algorithm in plain
JavaScript (runs as `main.ts` under Node 22's type stripping, stdlib only).
One run answers a whole set of 10 cubes: it reads `/input/<id>/cube.txt`
(a 54-letter facelet string, Kociemba order U,R,F,D,L,B) and writes
`/output/<id>/solution.txt` (moves separated by whitespace, half-turn metric).

## Method

Phase 1 drives the cube into the subgroup H = <U, D, R2, F2, L2, B2> (all
edges oriented, all corners oriented, the four middle-slice edges in the
slice); phase 2 solves inside H. Both phases are iterative-deepening DFS
over coordinates with pruning tables built at startup:

- Phase 1: flip (2048), twist (2187), slice (495) with combined
  slice×flip, slice×twist and flip×twist pruning tables.
- Phase 2: corner permutation (40320), U/D-edge permutation (40320), slice
  permutation (24) with combined corner×slice and edge×slice tables.

The search keeps the shortest solution it finds within a fixed node budget
(12,000,000 nodes per cube), so it beats a first-solution-only two-phase
solver. It is deterministic: the budget counts search nodes, never the wall
clock, and the program reads no clock or environment for variation.

## Practice set (kit's `practice/`)

| cube | moves | points (of 1000) |
|------|-------|------------------|
| i001 | 16 | 812.5 |
| i002 | 20 | 650.0 |
| i003 | 20 | 592.0 |
| i004 | 21 | 555.6 |
| i005 | 19 | 767.3 |
| i006 | 20 | 592.0 |
| i007 | 20 | 592.0 |
| i008 | 19 | 698.6 |
| i009 | 20 | 712.0 |
| i010 | 20 | 650.0 |

Practice score **662,198** (house baseline two-phase 1.0.0: 564,967). All 10
solutions verified with the kit's checker. Runtime for the whole set is
about 18 s on one CPU, well under the 60 s limit; two runs produce
byte-identical output.

## Files

- `main.ts` — the solver (single file, no dependencies).
- `LICENSE` — MIT.
- `.makefun/owner.json` — the owner's wallet.
