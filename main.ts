// Rubik's Cube solver — a from-scratch implementation of Kociemba's two-phase
// algorithm in plain JavaScript (runs as main.ts under Node's type stripping).
//
// One run answers a whole set of 10 cubes: it reads /input/<id>/cube.txt (a
// 54-letter facelet string, Kociemba order U,R,F,D,L,B) and writes
// /output/<id>/solution.txt (moves separated by whitespace, half-turn metric).
//
// Method: phase 1 drives the cube into the subgroup H = <U, D, R2, F2, L2, B2>
// (all edges oriented, all corners oriented, the four middle-slice edges in the
// slice); phase 2 solves inside H. Both phases are iterative-deepening DFS over
// coordinates with pruning tables built at startup. The search keeps the
// shortest solution it finds within a fixed node budget, so it beats a
// first-solution-only two-phase solver. Deterministic: the budget counts
// search nodes, never the wall clock; no clock or environment is read for
// variation (the input/output directories follow the kit starter's env
// overrides, defaulting to /input and /output).
//
// Node budget per cube: NODES_PER_CUBE. Total wall for a set stays well under
// the 60 s limit on one CPU.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const FACES = 'URFDLB';
const NODES_PER_CUBE = 12000000;

// ---------------------------------------------------------------- cube model
// Corners URF UFL ULB UBR DFR DLF DBL DRB (0..7); edges UR UF UL UB DR DF DL
// DB FR FL BL BR (0..11). A move is face*3+power: power 0 a quarter turn,
// 1 a half turn, 2 a counter-quarter turn. Applying a move M to a state S:
//   newCp[i] = S.cp[M.cp[i]], newCo[i] = (S.co[M.cp[i]] + M.co[i]) % 3
//   newEp[i] = S.ep[M.ep[i]], newEo[i] = (S.eo[M.ep[i]] + M.eo[i]) % 2
// The six clockwise face turns below are the standard Kociemba tables.
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];

// Compose two moves (apply A, then B) in the convention above.
function composeMove(A, B) {
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    cp[i] = A.cp[B.cp[i]];
    co[i] = (A.co[B.cp[i]] + B.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    ep[i] = A.ep[B.ep[i]];
    eo[i] = (A.eo[B.ep[i]] + B.eo[i]) % 2;
  }
  return { cp, co, ep, eo };
}

// The 18 moves as flat tables: CPM[m*8+i], COM[m*8+i], EPM[m*12+i], EOM[m*12+i].
const CPM = new Int8Array(18 * 8);
const COM = new Int8Array(18 * 8);
const EPM = new Int8Array(18 * 12);
const EOM = new Int8Array(18 * 12);
for (let f = 0; f < 6; f++) {
  let acc = BASIC[f];
  for (let p = 0; p < 3; p++) {
    const m = f * 3 + p;
    for (let i = 0; i < 8; i++) {
      CPM[m * 8 + i] = acc.cp[i];
      COM[m * 8 + i] = acc.co[i];
    }
    for (let i = 0; i < 12; i++) {
      EPM[m * 12 + i] = acc.ep[i];
      EOM[m * 12 + i] = acc.eo[i];
    }
    acc = composeMove(acc, BASIC[f]);
  }
}
// Inverse of move m: a quarter turn inverts to a counter-quarter (power 0 <->
// 2); a half turn is its own inverse.
const INV = new Int8Array(18);
for (let m = 0; m < 18; m++) INV[m] = ((m / 3) | 0) * 3 + (2 - (m % 3));

const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// Phase 2's moves: U U2 U' R2 F2 D D2 D' L2 B2.
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const MOVE2IDX = new Int8Array(18).fill(-1);
for (let j = 0; j < MOVES2.length; j++) MOVE2IDX[MOVES2[j]] = j;

// Moves allowed after a move of face `last` (6 = start): never the same face
// twice running, and opposite faces only in the order U D, R L, F B, which
// drops sequences that repeat work.
function allowedMoves(last, phase2) {
  const out = [];
  const pool = phase2 ? MOVES2 : [...Array(18).keys()];
  for (const m of pool) {
    const f = (m / 3) | 0;
    if (last !== 6 && (f === last || f === last - 3)) continue;
    out.push(m);
  }
  return out;
}
const NEXT1 = Array.from({ length: 7 }, (_, last) => allowedMoves(last, false));
const NEXT2 = Array.from({ length: 7 }, (_, last) => allowedMoves(last, true));

// ---------------------------------------------------------------- facelets
// Facelet positions of each corner / edge (Kociemba order, 0-based).
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25],
  [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// The cubie state a 54-letter facelet string names, or null when it names
// none a cube can be in. A corner's orientation is the position of its U/D
// colour among its three facelets; an edge's is whether its colours appear in
// canonical order.
function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  const seenC = new Set();
  const seenE = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const key = s[CORNER_FACELET[i][ori]] + s[CORNER_FACELET[i][(ori + 1) % 3]] + s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.indexOf(key);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    cp[i] = j;
    co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.indexOf(a + b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.indexOf(b + a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    ep[i] = j;
    eo[i] = o;
  }
  return { cp, co, ep, eo };
}

// ---------------------------------------------------------------- coordinates
// flip: edge orientation as an 11-bit number (eo[11] follows from parity).
// twist: corner orientation as a base-3 number over co[0..6].
// slice: the set of positions holding the four middle-slice edges (FR FL BL
//   BR, edges 8..11), ranked in colex order; solved (positions 8,9,10,11)
//   ranks 494.
// Phase 2: cpIdx = corner permutation (8!), epIdx = permutation of the eight
//   U/D edges (8!), spIdx = permutation of the four slice edges (4!).
const N_FLIP = 2048;
const N_TWIST = 2187;
const N_SLICE = 495;
const SLICE_SOLVED = 494;
const N_CP = 40320;
const N_SP = 24;

const CNK = Array.from({ length: 13 }, () => new Array(6).fill(0));
for (let n = 0; n <= 12; n++) {
  CNK[n][0] = 1;
  for (let k = 1; k <= 5 && k <= n; k++) CNK[n][k] = CNK[n - 1][k - 1] + CNK[n - 1][k];
}
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

function flipOf(eo) {
  let v = 0;
  for (let i = 0; i <= 10; i++) v = 2 * v + eo[i];
  return v;
}
function twistOf(co) {
  let v = 0;
  for (let i = 0; i <= 6; i++) v = 3 * v + co[i];
  return v;
}
function sliceOf(ep) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  return CNK[pos[0]][1] + CNK[pos[1]][2] + CNK[pos[2]][3] + CNK[pos[3]][4];
}
function permIndexOf(a, n) {
  let idx = 0;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (a[j] < a[i]) c++;
    idx = idx * (n - i) + c;
  }
  return idx;
}
function cpIndexOf(cp) { return permIndexOf(cp, 8); }
function ep8IndexOf(ep) { return permIndexOf(ep.slice(0, 8), 8); }
function spIndexOf(ep) {
  return permIndexOf([ep[8] - 8, ep[9] - 8, ep[10] - 8, ep[11] - 8], 4);
}

// Decode a coordinate back into cubie arrays (used only while building the
// move tables, never in the search).
function flipSet(v, eo) {
  let parity = 0;
  for (let i = 10; i >= 0; i--) {
    eo[i] = v % 2;
    v = (v / 2) | 0;
    parity += eo[i];
  }
  eo[11] = parity % 2;
}
function twistSet(v, co) {
  let parity = 0;
  for (let i = 6; i >= 0; i--) {
    co[i] = v % 3;
    v = (v / 3) | 0;
    parity += co[i];
  }
  co[7] = (3 - (parity % 3)) % 3;
}
function sliceSet(rank, ep) {
  const pos = new Array(4);
  for (let k = 4; k >= 1; k--) {
    let p = k - 1;
    while (p < 12 && CNK[p + 1][k] <= rank) p++;
    pos[k - 1] = p;
    rank -= CNK[p][k];
  }
  let s = 8;
  let u = 0;
  for (let i = 0; i < 12; i++) ep[i] = pos.includes(i) ? s++ : u++;
}
function permSet(idx, n, out) {
  const rest = [];
  for (let i = 0; i < n; i++) rest.push(i);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const c = (idx / f) | 0;
    idx -= c * f;
    out[i] = rest.splice(c, 1)[0];
  }
}

// Apply move m to cubie arrays held in `st` (cp/co/ep/eo), writing into `tmp`.
function applyToState(st, m, tmp) {
  const cb = m * 8;
  const eb = m * 12;
  for (let i = 0; i < 8; i++) {
    tmp.cp[i] = st.cp[CPM[cb + i]];
    tmp.co[i] = (st.co[CPM[cb + i]] + COM[cb + i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    tmp.ep[i] = st.ep[EPM[eb + i]];
    tmp.eo[i] = (st.eo[EPM[eb + i]] + EOM[eb + i]) % 2;
  }
  for (let i = 0; i < 8; i++) {
    st.cp[i] = tmp.cp[i];
    st.co[i] = tmp.co[i];
  }
  for (let i = 0; i < 12; i++) {
    st.ep[i] = tmp.ep[i];
    st.eo[i] = tmp.eo[i];
  }
}

// ---------------------------------------------------------------- move tables
// FLIPM[flip*18+m], TWISTM[twist*18+m], SLICEM[slice*18+m]: phase-1 moves.
// CPM2[cp*10+j], EPM2[ep*10+j], SPM2[sp*10+j]: phase-2 moves, j an index
// into MOVES2.
let FLIPM;
let TWISTM;
let SLICEM;
let CPM2;
let EPM2;
let SPM2;

function buildMoveTables() {
  FLIPM = new Int32Array(N_FLIP * 18);
  TWISTM = new Int32Array(N_TWIST * 18);
  SLICEM = new Int32Array(N_SLICE * 18);
  CPM2 = new Int32Array(N_CP * 10);
  EPM2 = new Int32Array(N_CP * 10);
  SPM2 = new Int32Array(N_SP * 10);
  const st = {
    cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
  const tmp = {
    cp: new Array(8), co: new Array(8), ep: new Array(12), eo: new Array(12),
  };
  // Restoring by the inverse move is exact (a permutation) and allocates
  // nothing.
  const unapply = (m) => applyToState(st, INV[m], tmp);
  for (let v = 0; v < N_FLIP; v++) {
    flipSet(v, st.eo);
    for (let m = 0; m < 18; m++) {
      applyToState(st, m, tmp);
      FLIPM[v * 18 + m] = flipOf(st.eo);
      unapply(m);
    }
  }
  for (let v = 0; v < N_TWIST; v++) {
    twistSet(v, st.co);
    for (let m = 0; m < 18; m++) {
      applyToState(st, m, tmp);
      TWISTM[v * 18 + m] = twistOf(st.co);
      unapply(m);
    }
  }
  for (let v = 0; v < N_SLICE; v++) {
    sliceSet(v, st.ep);
    for (let m = 0; m < 18; m++) {
      applyToState(st, m, tmp);
      SLICEM[v * 18 + m] = sliceOf(st.ep);
      unapply(m);
    }
  }
  const cpArr = new Array(8);
  const epArr = new Array(12);
  for (let v = 0; v < N_CP; v++) {
    permSet(v, 8, cpArr);
    st.cp = cpArr.slice();
    st.co = [0, 0, 0, 0, 0, 0, 0, 0];
    st.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    st.eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
    for (let j = 0; j < 10; j++) {
      applyToState(st, MOVES2[j], tmp);
      CPM2[v * 10 + j] = cpIndexOf(st.cp);
      unapply(MOVES2[j]);
    }
  }
  for (let v = 0; v < N_CP; v++) {
    permSet(v, 8, epArr);
    st.ep = epArr.slice(0, 8).concat([8, 9, 10, 11]);
    st.eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
    st.cp = [0, 1, 2, 3, 4, 5, 6, 7];
    st.co = [0, 0, 0, 0, 0, 0, 0, 0];
    for (let j = 0; j < 10; j++) {
      applyToState(st, MOVES2[j], tmp);
      EPM2[v * 10 + j] = ep8IndexOf(st.ep);
      unapply(MOVES2[j]);
    }
  }
  for (let v = 0; v < N_SP; v++) {
    permSet(v, 4, epArr);
    st.ep = [0, 1, 2, 3, 4, 5, 6, 7, epArr[0] + 8, epArr[1] + 8, epArr[2] + 8, epArr[3] + 8];
    st.eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
    st.cp = [0, 1, 2, 3, 4, 5, 6, 7];
    st.co = [0, 0, 0, 0, 0, 0, 0, 0];
    for (let j = 0; j < 10; j++) {
      applyToState(st, MOVES2[j], tmp);
      SPM2[v * 10 + j] = spIndexOf(st.ep);
      unapply(MOVES2[j]);
    }
  }
}

// ---------------------------------------------------------------- pruning tables
// Breadth-first depths from the solved state. sliceFlip / sliceTwist are
// combined phase-1 tables (flip x slice and twist x slice): a much tighter
// bound than either coordinate alone. FLIPTWIST is the combined flip x twist
// table (2048 x 2187); together the three make phase 1's bound tight.
let SLICE_FLIP;
let SLICE_TWIST;
let FLIP_TWIST;
let CPSP;
let EPSP;

// BFS over a combined (a, b) coordinate: state index a*nB + b.
function bfsCombined(nA, nB, tableA, tableB) {
  const size = nA * nB;
  const dist = new Uint8Array(size).fill(255);
  const q = new Int32Array(size);
  const start = 0 * nB + SLICE_SOLVED;
  dist[start] = 0;
  q[0] = start;
  let head = 0;
  let tail = 1;
  while (head < tail) {
    const s = q[head++];
    const a = (s / nB) | 0;
    const b = s - a * nB;
    const d = dist[s] + 1;
    const baseA = a * 18;
    const baseB = b * 18;
    for (let m = 0; m < 18; m++) {
      const t = tableA[baseA + m] * nB + tableB[baseB + m];
      if (dist[t] === 255) {
        dist[t] = d;
        q[tail++] = t;
      }
    }
  }
  return dist;
}

// BFS over a combined (a, b) coordinate under the ten phase-2 moves:
// state index a*nB + b, solved state 0.
function bfsCombined2(nA, nB, tableA, tableB) {
  const size = nA * nB;
  const dist = new Uint8Array(size).fill(255);
  const q = new Int32Array(size);
  dist[0] = 0;
  q[0] = 0;
  let head = 0;
  let tail = 1;
  while (head < tail) {
    const s = q[head++];
    const a = (s / nB) | 0;
    const b = s - a * nB;
    const d = dist[s] + 1;
    const baseA = a * 10;
    const baseB = b * 10;
    for (let j = 0; j < 10; j++) {
      const t = tableA[baseA + j] * nB + tableB[baseB + j];
      if (dist[t] === 255) {
        dist[t] = d;
        q[tail++] = t;
      }
    }
  }
  return dist;
}

function buildPruningTables() {
  SLICE_FLIP = bfsCombined(N_FLIP, N_SLICE, FLIPM, SLICEM);
  SLICE_TWIST = bfsCombined(N_TWIST, N_SLICE, TWISTM, SLICEM);
  FLIP_TWIST = bfsCombinedFT();
  CPSP = bfsCombined2(N_CP, N_SP, CPM2, SPM2);
  EPSP = bfsCombined2(N_CP, N_SP, EPM2, SPM2);
}

// BFS over the combined (flip, twist) coordinate: state flip*2187 + twist.
function bfsCombinedFT() {
  const nB = N_TWIST;
  const size = N_FLIP * nB;
  const dist = new Uint8Array(size).fill(255);
  const q = new Int32Array(size);
  dist[0] = 0;
  q[0] = 0;
  let head = 0;
  let tail = 1;
  while (head < tail) {
    const s = q[head++];
    const a = (s / nB) | 0;
    const b = s - a * nB;
    const d = dist[s] + 1;
    const baseA = a * 18;
    const baseB = b * 18;
    for (let m = 0; m < 18; m++) {
      const t = FLIPM[baseA + m] * nB + TWISTM[baseB + m];
      if (dist[t] === 255) {
        dist[t] = d;
        q[tail++] = t;
      }
    }
  }
  return dist;
}

function dist1(flip, twist, slice) {
  let d = SLICE_FLIP[flip * N_SLICE + slice];
  const b = SLICE_TWIST[twist * N_SLICE + slice];
  if (b > d) d = b;
  const c = FLIP_TWIST[flip * N_TWIST + twist];
  if (c > d) d = c;
  return d;
}
function dist2(cp, ep, sp) {
  const a = CPSP[cp * N_SP + sp];
  const b = EPSP[ep * N_SP + sp];
  return a > b ? a : b;
}

// ---------------------------------------------------------------- the search
// Per-cube state for the two-phase search. Phase 1 walks (flip, twist, slice)
// coordinates; it also carries the corner/edge permutations (cpA, epA) so
// that when phase 1 reaches H, phase 2's coordinates are read off directly.
const path = new Int8Array(32);
let spent = 0;
let stopSearch = false;
let best = null;
let bestLen = 23;
let cpA = new Int8Array(8);
let epA = new Int8Array(12);
const tmpCp = new Int8Array(8);
const tmpEp = new Int8Array(12);

// Apply move m to (cpA, epA) in place.
function applyArrays(m) {
  const cb = m * 8;
  const eb = m * 12;
  for (let i = 0; i < 8; i++) tmpCp[i] = cpA[CPM[cb + i]];
  for (let i = 0; i < 12; i++) tmpEp[i] = epA[EPM[eb + i]];
  for (let i = 0; i < 8; i++) cpA[i] = tmpCp[i];
  for (let i = 0; i < 12; i++) epA[i] = tmpEp[i];
}

function phase2(depth, togo, cp, ep, sp, last) {
  if (++spent > NODES_PER_CUBE) {
    stopSearch = true;
    return false;
  }
  if (togo === 0) return cp === 0 && ep === 0 && sp === 0;
  if (dist2(cp, ep, sp) > togo) return false;
  const next = NEXT2[last];
  for (let k = 0; k < next.length; k++) {
    const m = next[k];
    path[depth] = m;
    const j = MOVE2IDX[m];
    if (phase2(depth + 1, togo - 1, CPM2[cp * 10 + j], EPM2[ep * 10 + j], SPM2[sp * 10 + j], (m / 3) | 0)) return true;
    if (stopSearch) return false;
  }
  return false;
}

function startPhase2(d1) {
  const cp = cpIndexOf(cpA);
  const ep = ep8IndexOf(epA);
  const sp = spIndexOf(epA);
  const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
  const d2min = dist2(cp, ep, sp);
  for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
    if (phase2(d1, d2, cp, ep, sp, last)) {
      best = Array.from(path.subarray(0, d1 + d2));
      bestLen = d1 + d2;
      return;
    }
    if (stopSearch) return;
  }
}

function phase1(depth, togo, flip, twist, slice, last) {
  if (++spent > NODES_PER_CUBE) {
    stopSearch = true;
    return;
  }
  if (togo === 0) {
    // In H, and the last phase-1 move is no phase-2 move: the same sequence
    // with that move counted in phase 2 is enumerated at a shorter d1.
    if (dist1(flip, twist, slice) === 0 && (depth === 0 || MOVE2IDX[path[depth - 1]] < 0)) startPhase2(depth);
    return;
  }
  if (dist1(flip, twist, slice) > togo) return;
  const next = NEXT1[last];
  for (let k = 0; k < next.length; k++) {
    const m = next[k];
    path[depth] = m;
    applyArrays(m);
    phase1(
      depth + 1, togo - 1,
      FLIPM[flip * 18 + m], TWISTM[twist * 18 + m], SLICEM[slice * 18 + m],
      (m / 3) | 0,
    );
    applyArrays(INV[m]);
    if (stopSearch) return;
  }
}

// Solve one cube (facelet string) -> array of move numbers, or null.
function solveCube(facelets) {
  const cube = fromFacelets(facelets);
  if (cube === null) return null;
  const flip0 = flipOf(cube.eo);
  const twist0 = twistOf(cube.co);
  const slice0 = sliceOf(cube.ep);
  for (let i = 0; i < 8; i++) cpA[i] = cube.cp[i];
  for (let i = 0; i < 12; i++) epA[i] = cube.ep[i];
  spent = 0;
  stopSearch = false;
  best = null;
  bestLen = 23;
  for (let d1 = 0; d1 <= 12 && d1 < bestLen && !stopSearch; d1++) {
    phase1(0, d1, flip0, twist0, slice0, 6);
  }
  return best;
}

// ---------------------------------------------------------------- driver
buildMoveTables();
buildPruningTables();

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
for (const id of readdirSync(I).sort()) {
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const moves = solveCube(facelets);
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), (moves ?? []).map(moveName).join(' ') + '\n');
  console.error(`${id}: ${moves === null ? 'FAILED' : `${moves.length} moves, ${spent} nodes`}`);
}
