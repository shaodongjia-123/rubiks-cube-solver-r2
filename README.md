# Rubik's Cube solver — make.fun run 20261206

A deterministic two-phase (Kociemba-style) solver for the make.fun
`rubiks-cube-solver-01-run-20261206` competition ($150, 50 paid places).
Written from scratch in this session; the search tables are all computed
at runtime, so the repository stays far below the 1 MiB limit.

## How it works

`main.ts` reads the ten scrambles from `MAKEFUN_INPUT_DIR` (default
`/input`) and writes one `solution.txt` per cube to `MAKEFUN_OUTPUT_DIR`
(default `/output`).

For each cube it searches **six views** — the cube in three orientations
(rotation about the R–L axis and about the F–B axis) and its inverse in
each — because the two-phase subgroup is tied to the U–D axis, and a
different axis (or the inverse scramble) often admits a shorter
decomposition. The best solution across all six views wins.

Each view is solved by a **complete two-phase enumeration** (`solver.mjs`):

- **Phase 1** — one depth-first search to depth 12 over the 18 face turns,
  guided by three pruning tables (flip×slice, twist×slice, and a joint
  twist×flip table) that are built by BFS at startup.
- **Phase 2** — at every state that reaches the subgroup
  H = ⟨U, D, R2, F2, L2, B2⟩, an IDA*-style search over the 10 subgroup
  turns, guided by two pruning tables (corner permutation × slice order ×
  parity, edge permutation × slice order × parity).
- The enumeration is complete, not budget-truncated: it keeps the
  shortest solution it finds (max 22 moves). Node counts, never the
  wall clock, bound the work, so two runs produce byte-identical output.
  A global node budget exists only as a safety valve; an emergency search
  guarantees no cube is ever left unanswered.

Coordinates are the standard Kociemba ones (twist 2187, flip 2048,
slice/FRtoBR 11880, URFtoDLF 20160, URtoDF 20160 inside H, plus
URtoUL/UBtoDF 1320 each, merged into URtoDF on H states). All move and
pruning tables are derived from the cubie model at startup (~3.5 s).

## Practice-set score (official kit scorer)

| cube | moves | score |
|------|-------|-------|
| i001 | 19 | 767,313 |
| i002 | 20 | 592,000 |
| i003 | 19 | 698,615 |
| i004 | 19 | 634,349 |
| i005 | 19 | 767,313 |
| i006 | 19 | 634,349 |
| i007 | 20 | 712,000 |
| i008 | 18 | 755,556 |
| i009 | 19 | 698,615 |
| i010 | 16 | 903,125 |

**Total: 716,323 / 1,000,000** (10 cubes, 10 answered, average 18.8 moves).
Local runtime ≈ 31 s for the whole set (limit 60 s); two runs are
byte-identical (deterministic).

For comparison: the house two-phase baseline scores 585,405 on this set,
and the previous round's solver scores 700,906. The top-50 line of the
previous round was 804,540 — this solver is ~88k short of that. The
binding limit is structural: a two-phase decomposition cannot reach the
optimal length (par ≈ 14–16) on these scrambles, because no decomposition
with a phase-1 prefix ≤ 12 exists at the optimal length. Stronger
pattern-database heuristics (e.g. a full corner PDB) were measured and
rejected: the corner PDB takes ~47 s to build in Node and its heuristic
peaks at 9, far too weak for a 17-move IDA* within the 60 s budget.

## Files

- `main.ts` — entry point (input/output, six views, node budget).
- `solver.mjs` — the two-phase engine (cubie model, tables, search).
- `views.mjs` — cube rotations / inversion and move mapping.
- `LICENSE` — MIT.
- `work/` — build notes and verification scripts (not part of the bot).

## Run locally

```bash
MAKEFUN_INPUT_DIR=<kit>/practice/input \
MAKEFUN_OUTPUT_DIR=/tmp/out node main.ts
```
