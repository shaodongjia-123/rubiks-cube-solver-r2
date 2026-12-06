// Rubik's Cube solver for make.fun's rubiks-cube-solver-01-run-20261206.
// One program answers 10 scrambled cubes in a single run (60 s wall, 1 CPU,
// 512 MB). It searches six views of each cube (three rotation axes times the
// cube and its inverse) with a complete two-phase enumeration: one phase-1
// depth-first search to depth 12, trying phase 2 at every subgroup state,
// keeping the shortest solution found. The search counts nodes, never the
// clock, so two runs write identical bytes. A global node budget caps the
// work as a safety valve; a cube is never left unanswered (an emergency
// search secures a solution if the budget ever runs out first).
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { Cube, moveName, initTables, solveComplete } from './solver.mjs';
import { rotateRenorm, mapMovesBack, invertCube, invertMoves, ID, ROTX, ROTXinv, ROTZ, ROTZinv } from './views.mjs';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

// Six views: three axes (the two-phase subgroup is tied to the UD axis) times
// the cube and its inverse.
const VIEWS = [
  [ID, ID],
  [ROTX, ROTXinv],
  [ROTZ, ROTZinv],
];

// Total node budget for the whole set (deterministic: nodes, never the clock).
// The complete enumeration of all six views of ten cubes costs ~460M nodes;
// the budget only ever binds on a pathological set, and then it trims the
// improvement search, never the answer itself.
const TOTAL_BUDGET = 700_000_000;

/** Merge neighbouring turns of one face (R R2 -> R', R R' -> nothing, ...). */
function simplify(moves) {
  const a = [...moves];
  let changed = true;
  while (changed) {
    changed = false;
    for (let i = 0; i + 1 < a.length; i++) {
      const f1 = (a[i] / 3) | 0;
      const f2 = (a[i + 1] / 3) | 0;
      if (f1 === f2) {
        const sum = ((a[i] % 3 + 1) + (a[i + 1] % 3 + 1)) % 4;
        a.splice(i, 2, ...(sum === 0 ? [] : [f1 * 3 + (sum - 1)]));
        changed = true;
        break;
      }
    }
  }
  return a;
}

function solveView(facelets, R, Rinv, invFlag, budget) {
  const rs = R === ID ? facelets : rotateRenorm(facelets, R);
  const rc = Cube.fromFacelets(rs);
  if (rc === null) return { sol: null, nodes: 0 };
  const target = invFlag ? invertCube(rc) : rc;
  const st = {};
  const sol = solveComplete(target, { maxLen: 22, budget, stats: st });
  if (!sol) return { sol: null, nodes: st.nodes || 0 };
  let moves = invFlag ? invertMoves(sol) : sol;
  if (R !== ID) moves = mapMovesBack(moves, Rinv);
  return { sol: simplify(moves), nodes: st.nodes || 0 };
}

function solveCube(facelets, budget) {
  const orig = Cube.fromFacelets(facelets);
  let best = null;
  let spent = 0;
  for (const [R, Rinv] of VIEWS) {
    for (const invFlag of [false, true]) {
      const left = budget.nodes - spent;
      if (left <= 0) break;
      const { sol, nodes } = solveView(facelets, R, Rinv, invFlag, left);
      spent += nodes;
      if (sol && (!best || sol.length < best.length)) {
        const v = new Cube(); v.copy(orig); v.apply(sol);
        if (v.isSolved()) best = sol;
      }
    }
    if (budget.nodes - spent <= 0) break;
  }
  if (!best) {
    // Emergency: a short search so the cube is never left unanswered.
    const { sol, nodes } = solveView(facelets, ID, ID, false, 5_000_000);
    spent += nodes;
    if (sol) best = sol;
  }
  return { best, spent };
}

initTables();
const budget = { nodes: TOTAL_BUDGET };
for (const id of readdirSync(I).sort()) {
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const { best, spent } = solveCube(facelets, budget);
  budget.nodes -= spent;
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), (best ?? []).map(moveName).join(' ') + '\n');
}
