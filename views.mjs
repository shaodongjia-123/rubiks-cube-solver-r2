// Whole-cube rotations and inversion, written from scratch in this session.
// A rotation re-aims the two-phase subgroup at another axis (the subgroup is
// tied to the UD axis, so aiming it at RL and FB gives genuinely different
// searches); the inverse cube gives the reversed-and-inverted solutions.
//
// Geometry: x right (R+), y up (U+), z front (F+). Each facelet is a 3D
// position + an outward normal, laid out in Kociemba's facelet order
// (faces U R F D L B; each face read row by row from outside, U up for the
// side faces, F at the bottom of U's picture and at the top of D's).
// A rotation maps (position, normal) -> (R(position), R(normal)); the
// facelet string is then renormalised so its centres read U R F D L B.

const FACES = 'URFDLB';

// (normal, d, r) per face, as seen from outside the cube: d is the
// direction of increasing row (row 0 -> row 2), r of increasing column.
// U: rows run B -> F. R/F/L/B: rows run U -> D. D: rows run F -> B (F at top).
const FACE_GEO = {
  U: { n: [0, 1, 0], d: [0, 0, 1], r: [1, 0, 0] },
  R: { n: [1, 0, 0], d: [0, -1, 0], r: [0, 0, -1] },
  F: { n: [0, 0, 1], d: [0, -1, 0], r: [1, 0, 0] },
  D: { n: [0, -1, 0], d: [0, 0, -1], r: [1, 0, 0] },
  L: { n: [-1, 0, 0], d: [0, -1, 0], r: [0, 0, 1] },
  B: { n: [0, 0, -1], d: [0, -1, 0], r: [-1, 0, 0] },
};

// The 54 facelets: index -> {pos, n}. Index = face*9 + row*3 + col.
const GEO = [];
for (let f = 0; f < 6; f++) {
  const g = FACE_GEO[FACES[f]];
  for (let row = 0; row < 3; row++) {
    for (let col = 0; col < 3; col++) {
      const pos = [0, 0, 0];
      for (let k = 0; k < 3; k++) pos[k] = g.n[k] + g.d[k] * (row - 1) + g.r[k] * (col - 1);
      GEO.push({ pos, n: g.n });
    }
  }
}
const keyOf = (pos, n) => pos.join(',') + '|' + n.join(',');
const INDEX_OF = new Map(GEO.map((g, i) => [keyOf(g.pos, g.n), i]));

// Rotations as functions on 3D vectors. ROTX turns about the R-L axis
// (U -> F -> D -> B); ROTZ turns about the F-B axis (U -> L -> D -> R).
export const ID = ([x, y, z]) => [x, y, z];
export const ROTX = ([x, y, z]) => [x, -z, y];
export const ROTXinv = ([x, y, z]) => [x, z, -y];
export const ROTZ = ([x, y, z]) => [-y, x, z];
export const ROTZinv = ([x, y, z]) => [y, -x, z];

const FACE_NORMAL = { U: [0, 1, 0], R: [1, 0, 0], F: [0, 0, 1], D: [0, -1, 0], L: [-1, 0, 0], B: [0, 0, -1] };
const NORMAL_FACE = {};
for (const [f, n] of Object.entries(FACE_NORMAL)) NORMAL_FACE[n.join(',')] = f;

/** Rotate a facelet string by R and renormalise the centre colours. */
export function rotateRenorm(s, R) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) {
    const g = GEO[i];
    out[INDEX_OF.get(keyOf(R(g.pos), R(g.n)))] = s[i];
  }
  // The centres moved: remap letters so the centres read U R F D L B again.
  const centres = [4, 13, 22, 31, 40, 49];
  const map = {};
  centres.forEach((idx, k) => { map[out[idx]] = FACES[k]; });
  return out.map((ch) => map[ch]).join('');
}

/** Map moves solved in the rotated frame back to the original frame. */
export function mapMovesBack(moves, Rinv) {
  return moves.map((m) => {
    const face = FACES[(m / 3) | 0];
    const orig = NORMAL_FACE[Rinv(FACE_NORMAL[face]).join(',')];
    return FACES.indexOf(orig) * 3 + (m % 3);
  });
}

import { Cube } from './solver.mjs';

/** The inverse cube (as a permutation): solving it solves the original. */
export function invertCube(c) {
  const inv = new Cube();
  for (let i = 0; i < 8; i++) inv.cp[c.cp[i]] = i;
  for (let i = 0; i < 12; i++) inv.ep[c.ep[i]] = i;
  for (let i = 0; i < 8; i++) inv.co[i] = (3 - c.co[inv.cp[i]]) % 3;
  for (let i = 0; i < 12; i++) inv.eo[i] = c.eo[inv.ep[i]];
  return inv;
}

/** Invert a move list: reverse it and invert each move. */
export function invertMoves(moves) {
  return [...moves].reverse().map((m) => ((m / 3) | 0) * 3 + [2, 1, 0][m % 3]);
}
