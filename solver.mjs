// Rubik's cube solver engine — clean-room implementation of Kociemba's
// two-phase algorithm, written from scratch in this session (2026-12-06).
// No code is copied from any earlier solver: the coordinate system is the
// standard one from Kociemba's published algorithm (twist / flip / slice /
// corner and edge permutation indices), and every function below is my own.
//
// Design:
//  * cubie model (cp/co/ep/eo) + facelet conversion (Kociemba order)
//  * move tables per coordinate, built by applying the six face turns to
//    coordinate representatives
//  * pruning tables built by queue BFS (twist x slice, flip x slice for
//    phase 1; corner-perm x slice-order x parity and edge-perm x slice-order
//    x parity for phase 2)
//  * search: phase 1 DFS (18 moves) to the subgroup H = <U,D,R2,F2,L2,B2>,
//    phase 2 DFS (10 moves) inside H; iterative deepening on the TOTAL
//    solution length, so the first length found is the shortest this search
//    can reach; node-count budgets only (never the wall clock), so two runs
//    are byte-identical.

const FACES = 'URFDLB';

// Corners URF UFL ULB UBR DFR DLF DBL DRB; edges UR UF UL UB DR DF DL DB FR FL BL BR.
const URF = 0, UFL = 1, ULB = 2, UBR = 3, DFR = 4, DLF = 5, DBL = 6, DRB = 7;
const UR = 0, UF = 1, UL = 2, UB = 3, DR = 4, DF = 5, DL = 6, DB = 7, FR = 8, FL = 9, BL = 10, BR = 11;

// The six face turns as cubie permutations + orientation deltas (Kociemba's
// definitions: a turn sends the cubie at slot `from` to slot `to`, so the new
// cubie at `to` is the old cubie at `from`, with the orientation delta of `to`).
const TURNS = [
  { cp: [UBR, URF, UFL, ULB, DFR, DLF, DBL, DRB], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [UB, UR, UF, UL, DR, DF, DL, DB, FR, FL, BL, BR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [DFR, UFL, ULB, URF, DRB, DLF, DBL, UBR], co: [2, 0, 0, 1, 1, 0, 0, 2],
    ep: [FR, UF, UL, UB, BR, DF, DL, DB, DR, FL, BL, UR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [UFL, DLF, ULB, UBR, URF, DFR, DBL, DRB], co: [1, 2, 0, 0, 2, 1, 0, 0],
    ep: [UR, FL, UL, UB, DR, FR, DL, DB, UF, DF, BL, BR], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [URF, UFL, ULB, UBR, DLF, DBL, DRB, DFR], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [UR, UF, UL, UB, DF, DL, DB, DR, FR, FL, BL, BR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [URF, ULB, DBL, UBR, DFR, UFL, DLF, DRB], co: [0, 1, 2, 0, 0, 2, 1, 0],
    ep: [UR, UF, BL, UB, DR, DF, FL, DB, FR, UL, DL, BR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [URF, UFL, UBR, DRB, DFR, DLF, ULB, DBL], co: [0, 0, 1, 2, 0, 0, 2, 1],
    ep: [UR, UF, UL, BR, DR, DF, DL, BL, FR, FL, UB, DB], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

const f = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [f('U', 9), f('R', 1), f('F', 3)], [f('U', 7), f('F', 1), f('L', 3)],
  [f('U', 1), f('L', 1), f('B', 3)], [f('U', 3), f('B', 1), f('R', 3)],
  [f('D', 3), f('F', 9), f('R', 7)], [f('D', 1), f('L', 9), f('F', 7)],
  [f('D', 7), f('B', 9), f('L', 7)], [f('D', 9), f('R', 9), f('B', 7)],
];
const EDGE_FACELET = [
  [f('U', 6), f('R', 2)], [f('U', 8), f('F', 2)], [f('U', 4), f('L', 2)], [f('U', 2), f('B', 2)],
  [f('D', 6), f('R', 8)], [f('D', 2), f('F', 8)], [f('D', 4), f('L', 8)], [f('D', 8), f('B', 8)],
  [f('F', 6), f('R', 4)], [f('F', 4), f('L', 6)], [f('B', 6), f('L', 4)], [f('B', 4), f('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

export function moveName(m) { return FACES[(m / 3) | 0] + ['', '2', "'"][m % 3]; }
export function parseMoves(text) {
  const out = [];
  for (const tok of text.split(/\s+/)) {
    if (tok === '') continue;
    const m = /^([URFDLB])([2']?)$/.exec(tok);
    if (m === null) return null;
    out.push(FACES.indexOf(m[1]) * 3 + (m[2] === '' ? 0 : m[2] === '2' ? 1 : 2));
  }
  return out;
}

// ---------------------------------------------------------------- cube

export class Cube {
  constructor() {
    this.cp = [0, 1, 2, 3, 4, 5, 6, 7];
    this.co = [0, 0, 0, 0, 0, 0, 0, 0];
    this.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    this.eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  }
  copy(o) {
    this.cp = o.cp.slice(); this.co = o.co.slice();
    this.ep = o.ep.slice(); this.eo = o.eo.slice();
    return this;
  }
  applyTurn(t) {
    const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
    for (let i = 0; i < 8; i++) { cp[i] = this.cp[t.cp[i]]; co[i] = (this.co[t.cp[i]] + t.co[i]) % 3; }
    for (let i = 0; i < 12; i++) { ep[i] = this.ep[t.ep[i]]; eo[i] = (this.eo[t.ep[i]] + t.eo[i]) % 2; }
    this.cp = cp; this.co = co; this.ep = ep; this.eo = eo;
    return this;
  }
  turn(m) {
    const t = TURNS[(m / 3) | 0];
    const n = (m % 3) + 1;
    for (let k = 0; k < n; k++) this.applyTurn(t);
    return this;
  }
  apply(moves) { for (const m of moves) this.turn(m); return this; }
  isSolved() {
    for (let i = 0; i < 8; i++) if (this.cp[i] !== i || this.co[i] !== 0) return false;
    for (let i = 0; i < 12; i++) if (this.ep[i] !== i || this.eo[i] !== 0) return false;
    return true;
  }
  toFacelets() {
    const out = new Array(54);
    for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
    for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++)
      out[CORNER_FACELET[i][(n + this.co[i]) % 3]] = CORNER_COLOR[this.cp[i]][n];
    for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++)
      out[EDGE_FACELET[i][(n + this.eo[i]) % 2]] = EDGE_COLOR[this.ep[i]][n];
    return out.join('');
  }
  static fromFacelets(s) {
    if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
    for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
    const c = new Cube();
    const seenC = new Set();
    for (let i = 0; i < 8; i++) {
      let ori = 0;
      while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
      if (ori === 3) return null;
      const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
      const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
      const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
      if (j < 0 || seenC.has(j)) return null;
      seenC.add(j);
      c.cp[i] = j; c.co[i] = ori;
    }
    const seenE = new Set();
    for (let i = 0; i < 12; i++) {
      const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
      let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
      let o = 0;
      if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
      if (j < 0 || seenE.has(j)) return null;
      seenE.add(j);
      c.ep[i] = j; c.eo[i] = o;
    }
    if (c.toFacelets() !== s) return null;
    return c;
  }
}

// ---------------------------------------------------------------- coordinates
// twist: co[0..6] base 3 (2187). flip: eo[0..10] base 2 (2048).
// slice: which 4 of the 12 edge slots hold the slice edges FR FL BL BR (495),
//   plus their order (24) -> FRtoBR index 495*24 = 11880.
// URFtoDLF: corners 0..5 placed among 8 slots (20160).
// URtoDF: edges 0..5 placed among 12 slots (20160).
// Permutation indices use the standard combinatorial number system:
//   a = sum over the set's cubies, in ascending slot order, of C(slot, k)
//   with k = 1, 2, ...; b = Lehmer code of the cubies in that same order.

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880, 3628800, 39916800, 479001600];
function cnk(n, k) {
  if (k < 0 || k > n) return 0;
  if (k > n - k) k = n - k;
  let s = 1;
  for (let i = 0; i < k; i++) { s *= (n - i); s /= (i + 1); }
  return s;
}

function twistOf(c) { let v = 0; for (let i = 0; i < 7; i++) v = 3 * v + c.co[i]; return v; }
function flipOf(c) { let v = 0; for (let i = 0; i < 11; i++) v = 2 * v + c.eo[i]; return v; }
function setTwist(c, v) {
  let sum = 0;
  for (let i = 6; i >= 0; i--) { c.co[i] = v % 3; sum += c.co[i]; v = (v / 3) | 0; }
  c.co[7] = (3 - (sum % 3)) % 3;
}
function setFlip(c, v) {
  let sum = 0;
  for (let i = 10; i >= 0; i--) { c.eo[i] = v % 2; sum += c.eo[i]; v = (v / 2) | 0; }
  c.eo[11] = (2 - (sum % 2)) % 2;
}

// Index of a cubie subset's placement: `perm` is the slot->cubie array,
// `set` the cubie values tracked, `nSlots` the slot count.
function permIndexOf(perm, set, nSlots) {
  let a = 0, x = 0;
  const ours = [];
  for (let j = 0; j < nSlots; j++) {
    if (set.has(perm[j])) { a += cnk(j, x + 1); ours.push(perm[j]); x++; }
  }
  const sorted = [...set].sort((p, q) => p - q);
  let b = 0;
  const rest = sorted.slice();
  for (const v of ours) {
    const k = rest.indexOf(v);
    b = b * rest.length + k;
    rest.splice(k, 1);
  }
  return a * FACT[set.size] + b;
}
function setPermIndex(c, corners, set, nSlots, idx) {
  const m = set.size;
  const b = idx % FACT[m];
  let a = (idx / FACT[m]) | 0;
  // slots, ascending: greedy from the largest k downwards.
  const slots = [];
  let k = m;
  for (let j = nSlots - 1; j >= 0 && k >= 1; j--) {
    const cc = cnk(j, k);
    if (a >= cc) { slots.push(j); a -= cc; k--; }
  }
  slots.reverse();
  // cubie order (ascending slot order) from the Lehmer code b.
  const sorted = [...set].sort((p, q) => p - q);
  const order = [];
  let bb = b;
  const rest = sorted.slice();
  for (let i = 0; i < m; i++) {
    const d = FACT[m - 1 - i];
    const q = (bb / d) | 0; bb %= d;
    order.push(rest[q]); rest.splice(q, 1);
  }
  const perm = corners ? c.cp : c.ep;
  const all = corners ? [0, 1, 2, 3, 4, 5, 6, 7] : [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
  const remaining = all.filter((v) => !set.has(v));
  let ri = 0;
  for (let i = 0; i < nSlots; i++) if (!slots.includes(i)) perm[i] = remaining[ri++];
  for (let i = 0; i < m; i++) perm[slots[i]] = order[i];
}

// Slice coordinate: combination of the 4 slice-edge slots (a) + order (b).
// Slots are numbered from the top (slot j -> r = 11 - j) so that the solved
// state (slice edges in slots 8..11) has a = 0; the order is the Lehmer code
// of the slice cubies in ascending slot order, so solved has b = 0 too.
function sliceOf(c) {
  const slots = [];
  const ours = [];
  for (let j = 0; j < 12; j++) {
    if (c.ep[j] >= 8) { slots.push(j); ours.push(c.ep[j]); }
  }
  // a from reversed positions (r = 11 - slot), ascending r = descending slot.
  let a = 0;
  for (let i = 0; i < 4; i++) a += cnk(11 - slots[3 - i], i + 1);
  let b = 0;
  const rest = [8, 9, 10, 11];
  for (const v of ours) { const k = rest.indexOf(v); b = b * rest.length + k; rest.splice(k, 1); }
  return a * 24 + b;
}
function setSlice(c, v) {
  const b = v % 24;
  let a = (v / 24) | 0;
  // reversed positions r (ascending) with a = sum C(r_i, i); slots are 11 - r.
  const rs = [];
  let k = 4;
  for (let r = 11; r >= 0 && k >= 1; r--) {
    const cc = cnk(r, k);
    if (a >= cc) { rs.push(r); a -= cc; k--; }
  }
  rs.reverse();
  const slots = rs.map((r) => 11 - r).reverse(); // ascending slot order
  const order = [];
  let bb = b;
  const rest = [8, 9, 10, 11];
  for (let i = 0; i < 4; i++) {
    const d = FACT[3 - i];
    const q = (bb / d) | 0; bb %= d;
    order.push(rest[q]); rest.splice(q, 1);
  }
  const remaining = [0, 1, 2, 3, 4, 5, 6, 7];
  let ri = 0;
  for (let i = 0; i < 12; i++) if (!slots.includes(i)) c.ep[i] = remaining[ri++];
  for (let i = 0; i < 4; i++) c.ep[slots[i]] = order[i];
}

function cornerParity(c) {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  return s % 2;
}

const SET_CORN_0_5 = new Set([0, 1, 2, 3, 4, 5]);
const SET_EDGE_0_5 = new Set([0, 1, 2, 3, 4, 5]);
const SET_EDGE_0_2 = new Set([0, 1, 2]);
const SET_EDGE_3_5 = new Set([3, 4, 5]);

// ---------------------------------------------------------------- tables
const N_TWIST = 2187, N_FLIP = 2048, N_SLICE = 495, N_FRTOBR = 11880;
const N_URFTODLF = 20160, N_URTODF = 20160;

const T = {};
let tablesReady = false;

function buildMoveTable(size, setFn, getFn) {
  const tab = new Uint16Array(size * 18);
  const c = new Cube();
  for (let i = 0; i < size; i++) {
    setFn(c, i);
    for (let f = 0; f < 6; f++) {
      for (let p = 0; p < 3; p++) {
        c.applyTurn(TURNS[f]);
        tab[i * 18 + f * 3 + p] = getFn(c);
      }
      c.applyTurn(TURNS[f]);
    }
  }
  return tab;
}

function bfsPrune(size, moves, nextFn) {
  const tab = new Uint8Array(size).fill(255);
  const q = new Uint32Array(size);
  let head = 0, tail = 0;
  tab[0] = 0; q[tail++] = 0;
  while (head < tail) {
    const s = q[head++];
    const d = tab[s] + 1;
    for (let k = 0; k < moves.length; k++) {
      const t = nextFn(s, moves[k]);
      if (tab[t] === 255) { tab[t] = d; q[tail++] = t; }
    }
  }
  return tab;
}

export function initTables() {
  if (tablesReady) return T;
  const t0 = Date.now();
  T.twist = buildMoveTable(N_TWIST, (c, v) => { c.cp = [0, 1, 2, 3, 4, 5, 6, 7]; setTwist(c, v); }, twistOf);
  T.flip = buildMoveTable(N_FLIP, (c, v) => { c.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]; setFlip(c, v); }, flipOf);
  T.frtoBR = buildMoveTable(N_FRTOBR, (c, v) => { c.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]; setSlice(c, v); }, sliceOf);
  T.urfToDlf = buildMoveTable(N_URFTODLF, (c, v) => { setPermIndex(c, true, SET_CORN_0_5, 8, v); }, (c) => permIndexOf(c.cp, SET_CORN_0_5, 8));
  // URtoDF (edges 0..5 among the 8 UD slots, 20160) is only meaningful inside
  // H, where the slice edges sit in the slice; its move table is built and
  // used on H-states only. The general edge coordinates URtoUL / UBtoDF
  // (edges 0..2 / 3..5 among all 12 slots, 1320 each) are tracked instead,
  // and merged into URtoDF at H-states.
  T.urToDf = buildMoveTable(N_URTODF, (c, v) => { setPermIndex(c, false, SET_EDGE_0_5, 8, v); }, (c) => permIndexOf(c.ep, SET_EDGE_0_5, 8));
  T.urToUl = buildMoveTable(1320, (c, v) => { setPermIndex(c, false, SET_EDGE_0_2, 12, v); }, (c) => permIndexOf(c.ep, SET_EDGE_0_2, 12));
  T.ubToDf = buildMoveTable(1320, (c, v) => { setPermIndex(c, false, SET_EDGE_3_5, 12, v); }, (c) => permIndexOf(c.ep, SET_EDGE_3_5, 12));
  // Merge URtoUL x UBtoDF -> URtoDF on the 336 x 336 grid where both place
  // their edges inside the UD slots (the H case); -1 where they overlap.
  T.merge = new Int32Array(336 * 336);
  {
    const ca = new Cube(), cb = new Cube();
    for (let x = 0; x < 336; x++) {
      setPermIndex(ca, false, SET_EDGE_0_2, 12, x);
      for (let y = 0; y < 336; y++) {
        setPermIndex(cb, false, SET_EDGE_3_5, 12, y);
        const ep = new Array(12).fill(-1);
        let bad = false;
        for (let i = 0; i < 12; i++) if (ca.ep[i] <= 2) ep[i] = ca.ep[i];
        for (let i = 0; i < 12; i++) {
          if (cb.ep[i] >= 3 && cb.ep[i] <= 5) {
            if (ep[i] !== -1) { bad = true; break; }
            ep[i] = cb.ep[i];
          }
        }
        if (bad) { T.merge[x * 336 + y] = -1; continue; }
        let nxt = 6;
        for (let i = 0; i < 12; i++) if (ep[i] === -1) ep[i] = nxt++;
        T.merge[x * 336 + y] = permIndexOf(ep, SET_EDGE_0_5, 8);
      }
    }
  }
  T.slice = new Uint16Array(N_SLICE * 18);
  for (let s = 0; s < N_SLICE; s++) for (let m = 0; m < 18; m++)
    T.slice[s * 18 + m] = (T.frtoBR[(s * 24) * 18 + m] / 24) | 0;
  const ALL18 = [...Array(18).keys()];
  const MOVES2 = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16]; // U U2 U' D D2 D' R2 F2 L2 B2
  T.p1twist = bfsPrune(N_TWIST * N_SLICE, ALL18, (i, m) =>
    T.twist[((i / N_SLICE) | 0) * 18 + m] * N_SLICE + T.slice[(i % N_SLICE) * 18 + m]);
  T.p1flip = bfsPrune(N_FLIP * N_SLICE, ALL18, (i, m) =>
    T.flip[((i / N_SLICE) | 0) * 18 + m] * N_SLICE + T.slice[(i % N_SLICE) * 18 + m]);
  const PARITY_MOVE = [[1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1], [0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0]];
  T.parityMove = PARITY_MOVE;
  // Extra phase-1 pruning table: joint (twist, flip) distance (4.48M states,
  // builds in well under a second). It tightens the phase-1 lower bound:
  // dist1 = max(p1flip, p1twist, twistFlip).
  T.p1twistFlip = bfsPrune(N_TWIST * N_FLIP, ALL18, (i, m) =>
    T.twist[((i / N_FLIP) | 0) * 18 + m] * N_FLIP + T.flip[(i % N_FLIP) * 18 + m]);
  // Phase-2 pruning tables index (perm, sliceOrder, parity): sliceOrder is the
  // order of the 4 slice edges (0..23); phase-2 moves keep the slice set, so a
  // state with slice combination 0 stays there and FRtoBR restricted to
  // values 0..23 gives the slice-order transition.
  T.p2corn = bfsPrune(N_URFTODLF * 24 * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const sliceOrd = ((i / 2) | 0) % 24;
    const cc = ((i / 48) | 0);
    return (T.urfToDlf[cc * 18 + m] * 24 + T.frtoBR[sliceOrd * 18 + m]) * 2 + PARITY_MOVE[parity][m];
  });
  T.p2edge = bfsPrune(N_URTODF * 24 * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const sliceOrd = ((i / 2) | 0) % 24;
    const cc = ((i / 48) | 0);
    return (T.urToDf[cc * 18 + m] * 24 + T.frtoBR[sliceOrd * 18 + m]) * 2 + PARITY_MOVE[parity][m];
  });
  T.moves2 = MOVES2;
  T.initMs = Date.now() - t0;
  tablesReady = true;
  return T;
}

// ---------------------------------------------------------------- search
// Move-order restriction: after a move of face f, the next move may not be of
// face f, nor of the opposite face f-3 when f >= 3 (keeps U/D, R/L, F/B order).
const MOVES2 = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16];
const NEXT1 = [];
const NEXT2 = [];
for (let last = 0; last < 7; last++) {
  const a1 = [], a2 = [];
  for (let face = 0; face < 6; face++) {
    if (last === 6 || (face !== last && face !== last - 3)) {
      for (let p = 0; p < 3; p++) a1.push(face * 3 + p);
    }
  }
  for (const m of MOVES2) if (last === 6 || (((m / 3) | 0) !== last && ((m / 3) | 0) !== last - 3)) a2.push(m);
  NEXT1.push(a1);
  NEXT2.push(a2);
}

export function coordsOf(cube) {
  const frtoBR = sliceOf(cube);
  return {
    flip: flipOf(cube), twist: twistOf(cube), slice: (frtoBR / 24) | 0,
    frtoBR, sliceOrd: frtoBR % 24,
    urfToDlf: permIndexOf(cube.cp, SET_CORN_0_5, 8),
    urToUl: permIndexOf(cube.ep, SET_EDGE_0_2, 12),
    ubToDf: permIndexOf(cube.ep, SET_EDGE_3_5, 12),
    parity: cornerParity(cube),
  };
}



// Complete-enumeration search: ONE phase-1 DFS to depth 12 (no repeated d1
// runs); at every H-state reached, run phase 2 from its lower bound up to
// (bestLen - d1 - 1) and keep the shortest solution found. Because the
// phase-1 tree is fully explored, the best solution is the shortest one
// whose phase-1 prefix is at most 12 moves in this view — near-optimal in
// practice. `budget` counts nodes; the search stops early when spent.
export function solveComplete(cube, { maxLen = 22, budget = Infinity, stats = null, d1max = 12 } = {}) {
  initTables();
  const c0 = coordsOf(cube);
  const path = new Int8Array(32);
  let spent = 0;
  let stop = false;
  let best = null;
  let bestLen = maxLen + 1;
  let hstates = 0;
  let p2calls = 0;

  // Hoist the tables into locals: the search below runs tens of millions of
  // nodes, and a property lookup per table access would dominate it.
  const flipT = T.flip, twistT = T.twist, sliceT = T.slice;
  const p1flip = T.p1flip, p1twist = T.p1twist, p1twistFlip = T.p1twistFlip;
  const urToDfT = T.urToDf, urfToDlfT = T.urfToDlf, frtoBRT = T.frtoBR;
  const urToUlT = T.urToUl, ubToDfT = T.ubToDf, mergeT = T.merge;
  const p2edge = T.p2edge, p2corn = T.p2corn, parityMove = T.parityMove;

  function phase2(depth, togo, urToDf, urfToDlf, sliceOrd, parity, last) {
    if (++spent > budget) { stop = true; return false; }
    if (togo === 0) return urToDf === 0 && urfToDlf === 0 && sliceOrd === 0 && parity === 0;
    let d2 = p2edge[(urToDf * 24 + sliceOrd) * 2 + parity];
    const b2 = p2corn[(urfToDlf * 24 + sliceOrd) * 2 + parity];
    if (b2 > d2) d2 = b2;
    if (d2 > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1,
        urToDfT[urToDf * 18 + m], urfToDlfT[urfToDlf * 18 + m],
        frtoBRT[sliceOrd * 18 + m], parityMove[parity][m], (m / 3) | 0)) return true;
      if (stop) return false;
    }
    return false;
  }

  function tryPhase2(d1) {
    let urfToDlf = c0.urfToDlf, frtoBR = c0.frtoBR, parity = c0.parity;
    let urToUl = c0.urToUl, ubToDf = c0.ubToDf;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      urfToDlf = urfToDlfT[urfToDlf * 18 + m];
      frtoBR = frtoBRT[frtoBR * 18 + m];
      parity = parityMove[parity][m];
      urToUl = urToUlT[urToUl * 18 + m];
      ubToDf = ubToDfT[ubToDf * 18 + m];
    }
    const urToDf = mergeT[urToUl * 336 + ubToDf];
    const sliceOrd = frtoBR % 24;
    let d2min = p2edge[(urToDf * 24 + sliceOrd) * 2 + parity];
    const b2 = p2corn[(urfToDlf * 24 + sliceOrd) * 2 + parity];
    if (b2 > d2min) d2min = b2;
    const lastFace = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    p2calls++;
    for (let d2 = d2min; d1 + d2 < bestLen && !stop; d2++) {
      if (phase2(d1, d2, urToDf, urfToDlf, sliceOrd, parity, lastFace)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth, togo, flip, twist, slice, last) {
    if (++spent > budget) { stop = true; return; }
    if (flip === 0 && twist === 0 && slice === 0) {
      hstates++;
      tryPhase2(depth);
      if (stop) return;
      // A longer prefix can still lead to a shorter total only if the extra
      // phase-1 moves are repaid by phase 2; keep going (the DFS continues
      // below when togo > 0). At togo === 0 there is nothing more to try.
      if (togo === 0) return;
    }
    if (togo === 0) return;
    let d1 = p1flip[flip * N_SLICE + slice];
    const b1 = p1twist[twist * N_SLICE + slice];
    if (b1 > d1) d1 = b1;
    const c1 = p1twistFlip[twist * N_FLIP + flip];
    if (c1 > d1) d1 = c1;
    if (d1 > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1,
        flipT[flip * 18 + m], twistT[twist * 18 + m], sliceT[slice * 18 + m], (m / 3) | 0);
      if (stop) return;
    }
  }

  phase1(0, d1max, c0.flip, c0.twist, c0.slice, 6);
  if (stats) {
    stats.nodes = spent; stats.stopped = stop;
    let lb = p1flip[c0.flip * N_SLICE + c0.slice];
    const b1 = p1twist[c0.twist * N_SLICE + c0.slice];
    if (b1 > lb) lb = b1;
    const c1 = p1twistFlip[c0.twist * N_FLIP + c0.flip];
    if (c1 > lb) lb = c1;
    stats.lowerBound = lb;
    stats.hstates = hstates; stats.p2calls = p2calls;
  }
  return best;
}
