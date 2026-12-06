// Rubik's Cube solver — Kociemba two-phase, written from scratch.
//
// Approach (from the competition spec, no code copied from anywhere):
//  * Cubie model (corners cp/co, edges ep/eo) with move tables DERIVED at
//    startup from the cube's 3D geometry: each face turn is a rotation of
//    the facelets in its layer, applied to the solved net and parsed back
//    into cubies. So no permutation table below is typed in by hand.
//  * Kociemba two-phase search (IDA*): phase 1 reaches the subgroup G1
//    (oriented corners/edges, UD-slice edges in the slice) with pruning
//    tables (twist,slice) and (flip,slice); phase 2 finishes inside G1
//    with optimal IDA* and pruning tables (corner-perm,slice-perm) and
//    (edge-perm,slice-perm). All tables are built by BFS at startup.
//  * Every cube is tried in 6 variants (3 axes x normal/inverse) and the
//    shortest verified solution wins. Search is budgeted by NODE COUNT
//    only (never the wall clock), so two runs write identical bytes.
//  * One run answers 10 cubes; total node budget is shared across them.
//
// Input:  /input/<id>/cube.txt  (54-letter Kociemba facelet string)
// Output: /output/<id>/solution.txt (moves separated by spaces, HTM)

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';

const FACES = 'URFDLB';
const SOLVED = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';
const MOVE_NAME = [];
for (let f = 0; f < 6; f++) for (const s of ['', '2', "'"]) MOVE_NAME.push(FACES[f] + s);
// Phase-2 moves (G1): U, U2, U', D, D2, D', R2, L2, F2, B2 (as 18-move numbers).
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

// ---------------------------------------------------------------------------
// 3D geometry of the net. Facelet index = face*9 + row*3 + col, faces
// U,R,F,D,L,B. Axes: x L(-1)..R(+1), y D(-1)..U(+1), z B(-1)..F(+1).
// Each face is viewed from outside with U up (U: F at the bottom of its
// picture; D: F at the top of its picture).
// ---------------------------------------------------------------------------
function geom(face, row, col) {
  switch (face) {
    case 0: return [col - 1, 1, row - 1, 0, 1, 0];      // U
    case 1: return [1, 1 - row, 1 - col, 1, 0, 0];      // R
    case 2: return [col - 1, 1 - row, 1, 0, 0, 1];      // F
    case 3: return [col - 1, -1, 1 - row, 0, -1, 0];    // D
    case 4: return [-1, 1 - row, col - 1, -1, 0, 0];    // L
    default: return [1 - col, 1 - row, -1, 0, 0, -1];   // B
  }
}
const POS = new Array(54);
const NORM = new Array(54);
const GEOM_KEY = new Map();
for (let f = 0; f < 6; f++) {
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      const i = f * 9 + r * 3 + c;
      const g = geom(f, r, c);
      POS[i] = [g[0], g[1], g[2]];
      NORM[i] = [g[3], g[4], g[5]];
      GEOM_KEY.set(g.join(','), i);
    }
  }
}
// Quarter turns, clockwise as seen looking at the face from outside:
// a clockwise turn is a -90 degree rotation about the face's outward normal.
const ROT = [
  (x, y, z) => [-z, y, x],   // U: about +y by -90
  (x, y, z) => [x, z, -y],   // R: about +x by -90
  (x, y, z) => [y, -x, z],   // F: about +z by -90
  (x, y, z) => [z, y, -x],   // D: about +y by +90 (outward normal is -y)
  (x, y, z) => [x, -z, y],   // L: about +x by +90 (outward normal is -x)
  (x, y, z) => [-y, x, z],   // B: about +z by +90 (outward normal is -z)
];
const IN_LAYER = [
  (x, y, z) => y === 1, (x, y, z) => x === 1, (x, y, z) => z === 1,
  (x, y, z) => y === -1, (x, y, z) => x === -1, (x, y, z) => z === -1,
];
// FACELET_PERM[b][dst] = src: after a clockwise quarter turn of face b, the
// sticker now at facelet dst came from facelet src.
const FACELET_PERM = [];
for (let b = 0; b < 6; b++) {
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) perm[i] = i;
  for (let i = 0; i < 54; i++) {
    const p = POS[i];
    if (!IN_LAYER[b](p[0], p[1], p[2])) continue;
    const q = ROT[b](p[0], p[1], p[2]);
    const n = NORM[i];
    const m = ROT[b](n[0], n[1], n[2]);
    const dst = GEOM_KEY.get([q[0], q[1], q[2], m[0], m[1], m[2]].join(','));
    perm[dst] = i;
  }
  FACELET_PERM.push(perm);
}
function applyFaceletPerm(s, perm) {
  const out = new Array(54);
  for (let j = 0; j < 54; j++) out[j] = s[perm[j]];
  return out.join('');
}

// ---------------------------------------------------------------------------
// Cubie model. Corners URF,UFL,ULB,UBR,DFR,DLF,DBL,DRB; edges
// UR,UF,UL,UB,DR,DF,DL,DB,FR,FL,BL,BR. Facelet positions from the net:
// corner i's three facelets, first one on the U/D face; edge i's two.
// ---------------------------------------------------------------------------
const F = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [F('U', 9), F('R', 1), F('F', 3)], [F('U', 7), F('F', 1), F('L', 3)],
  [F('U', 1), F('L', 1), F('B', 3)], [F('U', 3), F('B', 1), F('R', 3)],
  [F('D', 3), F('F', 9), F('R', 7)], [F('D', 1), F('L', 9), F('F', 7)],
  [F('D', 7), F('B', 9), F('L', 7)], [F('D', 9), F('R', 9), F('B', 7)],
];
const EDGE_FACELET = [
  [F('U', 6), F('R', 2)], [F('U', 8), F('F', 2)], [F('U', 4), F('L', 2)], [F('U', 2), F('B', 2)],
  [F('D', 6), F('R', 8)], [F('D', 2), F('F', 8)], [F('D', 4), F('L', 8)], [F('D', 8), F('B', 8)],
  [F('F', 6), F('R', 4)], [F('F', 4), F('L', 6)], [F('B', 6), F('L', 4)], [F('B', 4), F('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// A cubie state: cp[8], co[8], ep[12], eo[12]. Identity = solved cube.
function identity() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
           ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}
function cloneState(s) {
  return { cp: s.cp.slice(), co: s.co.slice(), ep: s.ep.slice(), eo: s.eo.slice() };
}
function isSolved(s) {
  for (let i = 0; i < 8; i++) if (s.cp[i] !== i || s.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (s.ep[i] !== i || s.eo[i] !== 0) return false;
  return true;
}
function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const st = identity();
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const c1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const c2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === c1 && cc[2] === c2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    st.cp[i] = j;
    st.co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    st.ep[i] = j;
    st.eo[i] = o;
  }
  if (toFacelets(st) !== s) return null;
  return st;
}
function toFacelets(st) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) {
    for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + st.co[i]) % 3]] = CORNER_COLOR[st.cp[i]][n];
  }
  for (let i = 0; i < 12; i++) {
    for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + st.eo[i]) % 2]] = EDGE_COLOR[st.ep[i]][n];
  }
  return out.join('');
}
// The inverse cube state: applying it after the state (or before) undoes it.
function invertState(st) {
  const inv = identity();
  for (let i = 0; i < 8; i++) {
    inv.cp[st.cp[i]] = i;
    inv.co[st.cp[i]] = (3 - st.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    inv.ep[st.ep[i]] = i;
    inv.eo[st.ep[i]] = st.eo[i];
  }
  return inv;
}

// ---------------------------------------------------------------------------
// Move tables. A move transform T: newCp[i] = oldCp[T.cp[i]],
// newCo[i] = (oldCo[T.cp[i]] + T.co[i]) % 3 (same shape for edges).
// The six quarter turns are DERIVED: apply the geometric facelet
// permutation to the solved net and parse the result back into cubies.
// ---------------------------------------------------------------------------
function composeMove(a, b) {
  // apply a, then b
  const cp = new Array(8); const co = new Array(8);
  const ep = new Array(12); const eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[i] = a.cp[b.cp[i]]; co[i] = (a.co[b.cp[i]] + b.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[i] = a.ep[b.ep[i]]; eo[i] = (a.eo[b.ep[i]] + b.eo[i]) % 2; }
  return { cp, co, ep, eo };
}
function applyMoveToState(st, t) {
  const cp = new Array(8); const co = new Array(8);
  const ep = new Array(12); const eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[i] = st.cp[t.cp[i]]; co[i] = (st.co[t.cp[i]] + t.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[i] = st.ep[t.ep[i]]; eo[i] = (st.eo[t.ep[i]] + t.eo[i]) % 2; }
  return { cp, co, ep, eo };
}
const QUARTER = [];
for (let b = 0; b < 6; b++) {
  const parsed = fromFacelets(applyFaceletPerm(SOLVED, FACELET_PERM[b]));
  if (!parsed) throw new Error('geometry derivation failed for face ' + FACES[b]);
  QUARTER.push({ cp: parsed.cp, co: parsed.co, ep: parsed.ep, eo: parsed.eo });
}
// The 18 moves: face*3 + power (0 quarter, 1 half, 2 counter-quarter).
const MOVES = [];
for (let f = 0; f < 6; f++) {
  const q = QUARTER[f];
  MOVES.push(q);
  MOVES.push(composeMove(q, q));
  MOVES.push(composeMove(MOVES[f * 3 + 1], q));
}
function applyMoves(st, seq) {
  let cur = st;
  for (const m of seq) cur = applyMoveToState(cur, MOVES[m]);
  return cur;
}
// Invert a move sequence: reverse order, invert each move (quarter <->
// counter-quarter, half stays).
function invertSequence(seq) {
  const out = [];
  for (let i = seq.length - 1; i >= 0; i--) {
    const m = seq[i];
    out.push(m % 3 === 1 ? m : (m % 3 === 0 ? m + 2 : m - 2));
  }
  return out;
}

// ---------------------------------------------------------------------------
// Kociemba coordinates.
//   twist  : corner orientation, 2187 (co[0..6] base 3; co[7] fixed by sum)
//   flip   : edge orientation, 2048 (eo[0..10] base 2; eo[11] fixed by parity)
//   slice  : which 4 of the 12 edge slots hold slice edges (FR,FL,BL,BR), 495
//   cperm  : corner permutation, Lehmer code, 40320
//   eperm8 : permutation of the 8 U/D edges, Lehmer code, 40320
//   sperm  : permutation of the 4 slice edges, Lehmer code, 24
// ---------------------------------------------------------------------------
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const POW3 = [1, 3, 9, 27, 81, 243, 729, 2187];
const POW2 = [1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 2048];
function binom(n, k) {
  if (k < 0 || k > n) return 0;
  if (k > n - k) k = n - k;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
}
function twistOf(st) {
  let v = 0;
  for (let i = 0; i < 7; i++) v += st.co[i] * POW3[6 - i];
  return v;
}
function twistToCo(v) {
  const co = new Array(8).fill(0);
  let sum = 0;
  for (let i = 0; i < 7; i++) { co[i] = Math.floor(v / POW3[6 - i]) % 3; sum += co[i]; }
  co[7] = (3 - (sum % 3)) % 3;
  return co;
}
function flipOf(st) {
  let v = 0;
  for (let i = 0; i < 11; i++) v += st.eo[i] * POW2[10 - i];
  return v;
}
function flipToEo(v) {
  const eo = new Array(12).fill(0);
  let sum = 0;
  for (let i = 0; i < 11; i++) { eo[i] = Math.floor(v / POW2[10 - i]) % 2; sum += eo[i]; }
  eo[11] = sum % 2;
  return eo;
}
function sliceOf(st) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (st.ep[i] >= 8) pos.push(i);
  return binom(pos[0], 1) + binom(pos[1], 2) + binom(pos[2], 3) + binom(pos[3], 4);
}
function sliceToSlots(v) {
  // invert the combination ranking: find p3 > p2 > p1 > p0 with
  // C(p0,1)+C(p1,2)+C(p2,3)+C(p3,4) = v
  const pos = [0, 0, 0, 0];
  let rem = v;
  for (let k = 4; k >= 1; k--) {
    let p = k - 1;
    while (binom(p + 1, k) <= rem) p++;
    pos[k - 1] = p;
    rem -= binom(p, k);
  }
  return pos;
}
function permToLehmer(arr) {
  // arr: permutation of 0..n-1 -> Lehmer code (factorial number system)
  const n = arr.length;
  let v = 0;
  for (let i = 0; i < n; i++) {
    let smaller = 0;
    for (let j = i + 1; j < n; j++) if (arr[j] < arr[i]) smaller++;
    v += smaller * FACT[n - 1 - i];
  }
  return v;
}
function lehmerToPerm(v, n) {
  const pool = [];
  for (let i = 0; i < n; i++) pool.push(i);
  const out = new Array(n);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const q = Math.floor(v / f);
    v -= q * f;
    out[i] = pool.splice(q, 1)[0];
  }
  return out;
}
function cpermOf(st) { return permToLehmer(st.cp); }
function eperm8Of(st) {
  const seq = [];
  for (let i = 0; i < 8; i++) seq.push(st.ep[i]);
  return permToLehmer(seq);
}
function spermOf(st) {
  const seq = [];
  for (let i = 8; i < 12; i++) seq.push(st.ep[i] - 8);
  return permToLehmer(seq);
}

// ---------------------------------------------------------------------------
// Coordinate move tables, computed at startup by decode -> apply move ->
// encode. twist/flip/slice use all 18 moves; cperm/eperm8/sperm use the 10
// phase-2 moves only (P2_MOVES order).
// ---------------------------------------------------------------------------
const TWIST_MOVE = new Uint16Array(2187 * 18);
const FLIP_MOVE = new Uint16Array(2048 * 18);
const SLICE_MOVE = new Uint16Array(495 * 18);
const CPERM_MOVE = new Uint16Array(40320 * 10);
const EPERM8_MOVE = new Uint16Array(40320 * 10);
const SPERM_MOVE = new Uint8Array(24 * 10);
function buildCoordTables() {
  for (let tw = 0; tw < 2187; tw++) {
    const co = twistToCo(tw);
    for (let m = 0; m < 18; m++) {
      const t = MOVES[m];
      let v = 0;
      for (let i = 0; i < 7; i++) v += ((co[t.cp[i]] + t.co[i]) % 3) * POW3[6 - i];
      TWIST_MOVE[tw * 18 + m] = v;
    }
  }
  for (let fl = 0; fl < 2048; fl++) {
    const eo = flipToEo(fl);
    for (let m = 0; m < 18; m++) {
      const t = MOVES[m];
      let v = 0;
      for (let i = 0; i < 11; i++) v += ((eo[t.ep[i]] + t.eo[i]) % 2) * POW2[10 - i];
      FLIP_MOVE[fl * 18 + m] = v;
    }
  }
  for (let sl = 0; sl < 495; sl++) {
    const slots = sliceToSlots(sl);
    const isSlice = new Array(12).fill(false);
    for (const p of slots) isSlice[p] = true;
    for (let m = 0; m < 18; m++) {
      const t = MOVES[m];
      const pos = [];
      for (let i = 0; i < 12; i++) if (isSlice[t.ep[i]]) pos.push(i);
      SLICE_MOVE[sl * 18 + m] = binom(pos[0], 1) + binom(pos[1], 2) + binom(pos[2], 3) + binom(pos[3], 4);
    }
  }
  for (let cp = 0; cp < 40320; cp++) {
    const perm = lehmerToPerm(cp, 8);
    for (let mi = 0; mi < 10; mi++) {
      const t = MOVES[P2_MOVES[mi]];
      const np = new Array(8);
      for (let i = 0; i < 8; i++) np[i] = perm[t.cp[i]];
      CPERM_MOVE[cp * 10 + mi] = permToLehmer(np);
    }
  }
  for (let ep = 0; ep < 40320; ep++) {
    const perm = lehmerToPerm(ep, 8);
    for (let mi = 0; mi < 10; mi++) {
      const t = MOVES[P2_MOVES[mi]];
      const np = new Array(8);
      for (let i = 0; i < 8; i++) np[i] = perm[t.ep[i]];
      EPERM8_MOVE[ep * 10 + mi] = permToLehmer(np);
    }
  }
  for (let sp = 0; sp < 24; sp++) {
    const perm = lehmerToPerm(sp, 4);
    for (let mi = 0; mi < 10; mi++) {
      const t = MOVES[P2_MOVES[mi]];
      const np = new Array(4);
      for (let i = 0; i < 4; i++) np[i] = perm[t.ep[8 + i] - 8];
      SPERM_MOVE[sp * 10 + mi] = permToLehmer(np);
    }
  }
}

// ---------------------------------------------------------------------------
// Pruning tables by BFS from the solved state.
//   P1_TWIST_SLICE[tw*495 + sl], P1_FLIP_SLICE[fl*495 + sl]  (18 moves)
//   P2_CP_SLICE[cp*24 + sp],    P2_EP_SLICE[ep*24 + sp]     (10 moves)
// ---------------------------------------------------------------------------
function bfsPrune(nA, nB, startA, startB, moveA, moveB, nMoves, indexFn) {
  const size = nA * nB;
  const dist = new Uint8Array(size).fill(255);
  const qA = new Int32Array(size);
  const qB = new Int32Array(size);
  let head = 0; let tail = 0;
  dist[startA * nB + startB] = 0;
  qA[tail] = startA; qB[tail] = startB; tail++;
  while (head < tail) {
    const a = qA[head]; const b = qB[head]; head++;
    const d = dist[a * nB + b] + 1;
    for (let m = 0; m < nMoves; m++) {
      const na = moveA[a * nMoves + m];
      const nb = moveB[b * nMoves + m];
      const idx = na * nB + nb;
      if (dist[idx] === 255) {
        dist[idx] = d;
        qA[tail] = na; qB[tail] = nb; tail++;
      }
    }
  }
  return { dist, reached: tail };
}
let P1_TS; let P1_FS; let P1_TF; let P2_CS; let P2_ES;
function buildPruneTables() {
  const solvedSlice = sliceOf(identity());
  const r1 = bfsPrune(2187, 495, 0, solvedSlice, TWIST_MOVE, SLICE_MOVE, 18);
  P1_TS = r1.dist;
  const r2 = bfsPrune(2048, 495, 0, solvedSlice, FLIP_MOVE, SLICE_MOVE, 18);
  P1_FS = r2.dist;
  const r0 = bfsPrune(2187, 2048, 0, 0, TWIST_MOVE, FLIP_MOVE, 18);
  P1_TF = r0.dist;
  const r3 = bfsPrune(40320, 24, 0, 0, CPERM_MOVE, SPERM_MOVE, 10);
  P2_CS = r3.dist;
  const r4 = bfsPrune(40320, 24, 0, 0, EPERM8_MOVE, SPERM_MOVE, 10);
  P2_ES = r4.dist;
  return { solvedSlice, reached: [r1.reached, r2.reached, r3.reached, r4.reached, r0.reached] };
}

// ---------------------------------------------------------------------------
// Whole-cube rotations, as facelet permutations. rotZ(+90) maps R->U (axis
// RL: the old R/L faces become the new U/D); rotX(-90) maps F->U (axis FB).
// A solution found in the rotated frame maps back by the inverse face map.
// ---------------------------------------------------------------------------
const AXIS_ROTS = [
  null, // UD: identity
  (x, y, z) => [-y, x, z],   // RL: about +z by +90 (R -> U)
  (x, y, z) => [x, z, -y],   // FB: about +x by -90 (F -> U)
];
const AXIS_FACE_MAP = [null, null, null]; // rotated face -> original face
const AXIS_INV_FACE_MAP = [null, null, null]; // original face -> rotated face
function buildAxisMaps() {
  for (let a = 1; a <= 2; a++) {
    const rot = AXIS_ROTS[a];
    const fwd = new Array(6); // rotated face index -> original face index
    const inv = new Array(6);
    for (let f = 0; f < 6; f++) {
      // centre facelet of face f: position = its normal
      const n = NORM[f * 9 + 4];
      const r = rot(n[0], n[1], n[2]);
      // which face has this rotated normal?
      let g = -1;
      for (let h = 0; h < 6; h++) {
        const m = NORM[h * 9 + 4];
        if (m[0] === r[0] && m[1] === r[1] && m[2] === r[2]) { g = h; break; }
      }
      fwd[g] = f; // rotated face g came from original face f
      inv[f] = g;
    }
    AXIS_FACE_MAP[a] = fwd;
    AXIS_INV_FACE_MAP[a] = inv;
  }
}
function rotateFacelets(s, axis) {
  if (axis === 0) return s;
  const rot = AXIS_ROTS[axis];
  const inv = (x, y, z) => {
    // inverse rotation: RL is rotZ(+90), inverse rotZ(-90): (x,y,z)->(y,-x,z)
    // FB is rotX(-90), inverse rotX(+90): (x,y,z)->(x,-z,y)
    return axis === 1 ? [y, -x, z] : [x, -z, y];
  };
  // The rotation moves stickers (and centres) to new spatial positions. The
  // facelet convention fixes the centres (U centre is always 'U', ...), so
  // the colours are renamed as well: a sticker of old face f, now lying on
  // the face R maps f to, is renamed to that face's letter. (Without the
  // rename the rotated string would not even parse: its centres moved.)
  const rename = AXIS_INV_FACE_MAP[axis]; // old face -> face it rotates to
  const out = new Array(54);
  for (let j = 0; j < 54; j++) {
    const p = POS[j]; const n = NORM[j];
    const q = inv(p[0], p[1], p[2]);
    const m = inv(n[0], n[1], n[2]);
    const src = GEOM_KEY.get([q[0], q[1], q[2], m[0], m[1], m[2]].join(','));
    out[j] = FACES[rename[FACES.indexOf(s[src])]];
  }
  return out.join('');
}
function mapMovesBack(seq, axis) {
  if (axis === 0) return seq;
  const fwd = AXIS_FACE_MAP[axis]; // rotated face -> original face
  return seq.map((m) => fwd[Math.floor(m / 3)] * 3 + (m % 3));
}

// ---------------------------------------------------------------------------
// Search. Budgets are NODE COUNTS only (never the wall clock), so runs are
// deterministic. G.limit is set per variant; exceeding it throws BUDGET_EXC.
// ---------------------------------------------------------------------------
const BUDGET_EXC = { budget: true };
const P2CAP_EXC = { p2cap: true };
const G = { nodes: 0, limit: 0 };
function tick() { if (++G.nodes > G.limit) throw BUDGET_EXC; }

let SOLVED_SLICE = 494;

// Tunables (edit between test runs; the shipped values are the defaults).
const CFG = {
  totalNodes: 70000000,
  maxD1: 12,
  solCap: 100000,      // G1 states tried per (variant, d1); large = enumerate (nearly) all
  p2NodeCap: 100000,   // nodes allowed per phase-2 search
  pass2D1: 12,         // pass-2 re-runs the same d1 range with more budget (d1=13 does not pay)
};
// Instrumentation (local runs only; main() prints a summary line per cube).
const STATS = { p1: 0, p2: 0, p2calls: 0, p2ok: 0, p2cap: 0, improved: [] };

// Phase-2 optimal search. seq holds P2_MOVES indices (0..9). Returns
// {len, seq} or null. p2cap bounds the nodes spent on this one call.
function p2Search(cp, ep, sp, maxLen, p2cap) {
  STATS.p2calls++;
  const lb = Math.max(P2_CS[cp * 24 + sp], P2_ES[ep * 24 + sp]);
  for (let lim = lb; lim <= maxLen; lim++) {
    const seq = [];
    const st = { cap: p2cap, nodes: 0 };
    try {
      if (p2Dfs(cp, ep, sp, 0, lim, -1, seq, st)) { STATS.p2ok++; return { len: lim, seq }; }
    } catch (e) {
      if (e !== P2CAP_EXC) throw e;
      STATS.p2cap++;
      return null;
    }
  }
  return null;
}
function p2Dfs(cp, ep, sp, depth, lim, lastMi, seq, st) {
  tick();
  STATS.p2++;
  if (++st.nodes > st.cap) throw P2CAP_EXC;
  const h = Math.max(P2_CS[cp * 24 + sp], P2_ES[ep * 24 + sp]);
  if (depth + h > lim) return false;
  if (cp === 0 && ep === 0 && sp === 0) return true;
  if (depth === lim) return false;
  for (let mi = 0; mi < 10; mi++) {
    if (lastMi >= 0) {
      const lface = Math.floor(P2_MOVES[lastMi] / 3);
      const face = Math.floor(P2_MOVES[mi] / 3);
      if (face === lface) continue;
      if (lface < 3 && face === lface + 3) continue; // D after U, L2 after R2, B2 after F2
    }
    seq.push(mi);
    if (p2Dfs(CPERM_MOVE[cp * 10 + mi], EPERM8_MOVE[ep * 10 + mi], SPERM_MOVE[sp * 10 + mi],
              depth + 1, lim, mi, seq, st)) return true;
    seq.pop();
  }
  return false;
}

// Phase-1 enumeration. CP_STACK/EP_STACK hold the full permutation at each
// depth (no allocation, no restore: each depth has its own slot).
const CP_STACK = [];
const EP_STACK = [];
for (let d = 0; d <= 16; d++) { CP_STACK.push(new Array(8)); EP_STACK.push(new Array(12)); }
function p1Dfs(tw, fl, sl, depth, d1, lastFace, ctx) {
  tick();
  STATS.p1++;
  const h = Math.max(P1_TS[tw * 495 + sl], P1_FS[fl * 495 + sl], P1_TF[tw * 2048 + fl]);
  if (depth + h > d1) return;
  if (depth === d1) {
    if (tw === 0 && fl === 0 && sl === SOLVED_SLICE) {
      ctx.count++;
      if (ctx.onG1(ctx.seq.slice(0, d1), CP_STACK[d1], EP_STACK[d1])) ctx.stop = true;
    }
    return;
  }
  const cpArr = CP_STACK[depth];
  const epArr = EP_STACK[depth];
  const cpNext = CP_STACK[depth + 1];
  const epNext = EP_STACK[depth + 1];
  for (let m = 0; m < 18; m++) {
    if (ctx.stop || ctx.count >= ctx.tryCap) return;
    const face = (m / 3) | 0;
    if (face === lastFace) continue;
    if (lastFace >= 0 && lastFace < 3 && face === lastFace + 3) continue;
    const t = MOVES[m];
    for (let i = 0; i < 8; i++) cpNext[i] = cpArr[t.cp[i]];
    for (let i = 0; i < 12; i++) epNext[i] = epArr[t.ep[i]];
    ctx.seq[depth] = m;
    p1Dfs(TWIST_MOVE[tw * 18 + m], FLIP_MOVE[fl * 18 + m], SLICE_MOVE[sl * 18 + m],
          depth + 1, d1, face, ctx);
  }
}
function enumP1Level(st, d1, tryCap, onG1) {
  const ctx = { seq: new Array(16), count: 0, stop: false, tryCap, onG1 };
  for (let i = 0; i < 8; i++) CP_STACK[0][i] = st.cp[i];
  for (let i = 0; i < 12; i++) EP_STACK[0][i] = st.ep[i];
  p1Dfs(twistOf(st), flipOf(st), sliceOf(st), 0, d1, -1, ctx);
  return ctx.count;
}
function eperm8OfArr(epArr) { return permToLehmer(epArr.slice(0, 8)); }
function spermOfArr(epArr) {
  const a = new Array(4);
  for (let i = 0; i < 4; i++) a[i] = epArr[8 + i] - 8;
  return permToLehmer(a);
}

// Try the phase-2 completion of one G1 state. If it beats the current best
// (verified against the ORIGINAL cube), record it and return true.
function tryP2(p1seq, cpArr, epArr, d1, maxP2Len, orig, axis, inv, best) {
  if (maxP2Len < 0) return false;
  const cp = permToLehmer(cpArr);
  const ep = eperm8OfArr(epArr);
  const sp = spermOfArr(epArr);
  const lb = Math.max(P2_CS[cp * 24 + sp], P2_ES[ep * 24 + sp]);
  if (d1 + lb >= best.len) return false;
  const r = p2Search(cp, ep, sp, Math.min(maxP2Len, best.len - d1 - 1), CFG.p2NodeCap);
  if (!r) return false;
  const full = p1seq.slice();
  for (const mi of r.seq) full.push(P2_MOVES[mi]);
  let cand = inv ? invertSequence(full) : full;
  cand = mapMovesBack(cand, axis);
  if (!isSolved(applyMoves(orig, cand))) return false;
  if (cand.length < best.len) {
    best.len = cand.length; best.seq = cand;
    STATS.improved.push({ d1, len: cand.length, nodes: G.nodes });
    return true;
  }
  return false;
}

// Solve one variant state (already rotated / inverted as needed).
// d1lo..d1hi: phase-1 depths to enumerate; quick: also do the cheap
// first-solution pass (needed when no best exists yet).
function solveVariant(st, orig, axis, inv, best, limit, d1lo, d1hi, quick) {
  G.limit = limit;
  const tw0 = twistOf(st);
  const fl0 = flipOf(st);
  const sl0 = sliceOf(st);
  const lb = Math.max(P1_TS[tw0 * 495 + sl0], P1_FS[fl0 * 495 + sl0], P1_TF[tw0 * 2048 + fl0]);
  const lo = Math.max(d1lo, lb);
  if (quick && best.len === Infinity) {
    for (let d1 = lo; d1 <= 12; d1++) {
      let got = false;
      enumP1Level(st, d1, 10, (seq, cpArr, epArr) => {
        if (tryP2(seq, cpArr, epArr, d1, 22, orig, axis, inv, best)) { got = true; return true; }
        return false;
      });
      if (got) break;
    }
  }
  if (best.len === Infinity) return;
  for (let d1 = lo; d1 <= d1hi; d1++) {
    if (d1 + 4 >= best.len) continue; // even a near-perfect phase 2 cannot improve
    enumP1Level(st, d1, CFG.solCap, (seq, cpArr, epArr) => {
      tryP2(seq, cpArr, epArr, d1, best.len - d1 - 1, orig, axis, inv, best);
      return false;
    });
  }
}

const VARIANTS = [
  [0, false], [0, true], [1, false], [1, true], [2, false], [2, true],
];
function solveOne(facelets, cubeLimit) {
  const orig = fromFacelets(facelets);
  if (!orig) return { len: Infinity, seq: null };
  const best = { len: Infinity, seq: null };
  for (let vi = 0; vi < VARIANTS.length; vi++) {
    if (G.nodes >= cubeLimit) break;
    const axis = VARIANTS[vi][0];
    const inv = VARIANTS[vi][1];
    let st = orig;
    if (axis !== 0) {
      st = fromFacelets(rotateFacelets(facelets, axis));
      if (!st) continue;
    }
    if (inv) st = invertState(st);
    const vLimit = G.nodes + Math.floor((cubeLimit - G.nodes) / (VARIANTS.length - vi));
    try {
      solveVariant(st, orig, axis, inv, best, vLimit, 0, CFG.maxD1, true);
    } catch (e) {
      if (e !== BUDGET_EXC) throw e;
    }
  }
  return best;
}
// Extra pass for a bad cube: re-run the same d1 range with a bigger budget
// (more G1 states sampled). d1=13 was tried and does not pay: it needs a
// phase-2 length <= 5 to improve on 19, which essentially never happens.
function improveOne(facelets, best, cubeLimit) {
  const orig = fromFacelets(facelets);
  if (!orig || best.len === Infinity) return best;
  for (let vi = 0; vi < VARIANTS.length; vi++) {
    if (G.nodes >= cubeLimit) break;
    const axis = VARIANTS[vi][0];
    const inv = VARIANTS[vi][1];
    let st = orig;
    if (axis !== 0) {
      st = fromFacelets(rotateFacelets(facelets, axis));
      if (!st) continue;
    }
    if (inv) st = invertState(st);
    const vLimit = G.nodes + Math.floor((cubeLimit - G.nodes) / (VARIANTS.length - vi));
    try {
      solveVariant(st, orig, axis, inv, best, vLimit, 0, CFG.pass2D1, false);
    } catch (e) {
      if (e !== BUDGET_EXC) throw e;
    }
  }
  return best;
}

// ---------------------------------------------------------------------------
// Driver: build tables, solve the 10 cubes, write the answers.
// ---------------------------------------------------------------------------
function main() {
  const t0nodes = G.nodes;
  buildCoordTables();
  buildAxisMaps();
  const info = buildPruneTables();
  SOLVED_SLICE = info.solvedSlice;
  const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  const ids = readdirSync(I, { withFileTypes: true })
    .filter((e) => e.isDirectory())
    .map((e) => e.name)
    .sort();
  const results = [];
  for (let ci = 0; ci < ids.length; ci++) {
    const id = ids[ci];
    const facelets = readFileSync(I + '/' + id + '/cube.txt', 'utf8').trim();
    const cubesLeft = ids.length - ci;
    const cubeLimit = G.nodes + Math.floor((CFG.totalNodes - G.nodes) / cubesLeft);
    const best = solveOne(facelets, cubeLimit);
    results.push({ id, best });
  }
  // Spend leftover budget on the worst cubes (deep phase-1 pass).
  const worst = results.filter((r) => r.best.len >= 20).sort((a, b) => b.best.len - a.best.len);
  for (const r of worst) {
    if (G.nodes >= CFG.totalNodes) break;
    const facelets = readFileSync(I + '/' + r.id + '/cube.txt', 'utf8').trim();
    const cubeLimit = G.nodes + Math.floor((CFG.totalNodes - G.nodes) / Math.max(1, worst.length));
    improveOne(facelets, r.best, cubeLimit);
  }
  for (const r of results) {
    const moves = r.best.seq ? r.best.seq.map((m) => MOVE_NAME[m]).join(' ') : '';
    mkdirSync(O + '/' + r.id, { recursive: true });
    writeFileSync(O + '/' + r.id + '/solution.txt', moves + '\n');
    console.log(r.id + ' len=' + (r.best.seq ? r.best.seq.length : 'FAIL') + ' nodes=' + G.nodes);
  }
  console.log('total nodes=' + (G.nodes - t0nodes) + ' tables reached=' + info.reached.join(','));
}

const isMain = process.argv[1] && process.argv[1].endsWith('main.ts');
if (isMain) main();

export { CFG, STATS, fromFacelets, toFacelets, applyMoves, invertState, rotateFacelets, mapMovesBack,
         buildCoordTables, buildAxisMaps, buildPruneTables, solveOne, improveOne, p2Search, enumP1Level, G,
         twistOf, flipOf, sliceOf, cpermOf, eperm8Of, spermOf, MOVES, MOVE_NAME };
