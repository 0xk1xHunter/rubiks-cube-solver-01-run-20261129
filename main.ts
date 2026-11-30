// Rubik's Cube solver — Kociemba two-phase, written from scratch.
// No lookup tables are shipped: every move table and pruning table is
// derived at runtime from first principles (3D geometry of the cube).
// Deterministic: fixed node budgets, no clock, no randomness.
//
// I/O: reads /input/<id>/cube.txt (or MAKEFUN_INPUT_DIR), writes
// /output/<id>/solution.txt (or MAKEFUN_OUTPUT_DIR) for every instance.
// Moves are in the half-turn metric: U, U2, U' etc., space separated.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- geometry
// Faces: 0=U 1=R 2=F 3=D 4=L 5=B. Facelet index = face*9 + row*3 + col,
// rows/cols as the face is seen from outside (U up for R,F,L,B; F at the
// bottom of U's picture and at the top of D's). 3D axes: x right, y up,
// z out of the front face. A facelet is a (position, outward normal) pair.
const FACE_LETTER = ['U', 'R', 'F', 'D', 'L', 'B'];

function faceletPosNorm(face, row, col) {
  switch (face) {
    case 0: return [[col - 1, 1, row - 1], [0, 1, 0]];       // U
    case 1: return [[1, 1 - row, 1 - col], [1, 0, 0]];       // R
    case 2: return [[col - 1, 1 - row, 1], [0, 0, 1]];       // F
    case 3: return [[col - 1, -1, 1 - row], [0, -1, 0]];     // D
    case 4: return [[-1, 1 - row, col - 1], [-1, 0, 0]];     // L
    default: return [[1 - col, 1 - row, -1], [0, 0, -1]];    // B
  }
}
function faceletIndex(pos, n) {
  const [x, y, z] = pos;
  let face, row, col;
  if (n[1] === 1) { face = 0; col = x + 1; row = z + 1; }
  else if (n[1] === -1) { face = 3; col = x + 1; row = 1 - z; }
  else if (n[2] === 1) { face = 2; col = x + 1; row = 1 - y; }
  else if (n[2] === -1) { face = 5; col = 1 - x; row = 1 - y; }
  else if (n[0] === 1) { face = 1; col = 1 - z; row = 1 - y; }
  else { face = 4; col = z + 1; row = 1 - y; }
  return face * 9 + row * 3 + col;
}
// Rotate vector v by -90 degrees about unit axis a (right-hand rule):
// v' = a*(a.v) - (a x v). This is a clockwise turn as seen from outside
// the face whose outward normal is a.
function rotM90(v, a) {
  const d = v[0] * a[0] + v[1] * a[1] + v[2] * a[2];
  const cx = a[1] * v[2] - a[2] * v[1];
  const cy = a[2] * v[0] - a[0] * v[2];
  const cz = a[0] * v[1] - a[1] * v[0];
  return [a[0] * d - cx, a[1] * d - cy, a[2] * d - cz];
}
const FACE_NORMAL = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
// faceletPerm[f][i] = destination index of facelet i under a clockwise
// quarter turn of face f.
const FACELET_PERM = [];
for (let f = 0; f < 6; f++) {
  const n = FACE_NORMAL[f];
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) {
    const face = (i / 9) | 0, rem = i % 9;
    const [p, nn] = faceletPosNorm(face, (rem / 3) | 0, rem % 3);
    if (p[0] * n[0] + p[1] * n[1] + p[2] * n[2] === 1) {
      perm[i] = faceletIndex(rotM90(p, n), rotM90(nn, n));
    } else perm[i] = i;
  }
  FACELET_PERM.push(perm);
}

// ------------------------------------------------------------- cubie model
// Corners (home positions): URF UFL ULB UBR DFR DLF DBL DRB.
// Edges: UR UF UL UB DR DF DL DB FR FL BL BR.
const CORNER_POS = [[1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1],
  [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1]];
const EDGE_POS = [[1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1],
  [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1],
  [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1]];

function det3(a, b, c) {
  return a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
    + a[2] * (b[0] * c[1] - b[1] * c[0]);
}
// Ordered facelets of a corner position: U/D facelet first, then the other
// two ordered so the frame (n0,n1,n2) has determinant +1. A corner's
// orientation is the index of its U/D colour in this ordered triple.
const CORNER_FACELETS = CORNER_POS.map(([sx, sy, sz]) => {
  const p = [sx, sy, sz];
  const n0 = [0, sy, 0];
  let n1 = [sx, 0, 0], n2 = [0, 0, sz];
  if (det3(n0, n1, n2) < 0) { const t = n1; n1 = n2; n2 = t; }
  return [faceletIndex(p, n0), faceletIndex(p, n1), faceletIndex(p, n2)];
});
// Edge facelets: [reference, other]. Reference is the U/D facelet for
// U/D-layer edges, the F/B facelet for middle-slice edges. An edge is
// oriented when its primary colour (U/D colour, or F/B colour for middle
// edges) sits on the reference facelet.
const EDGE_FACELETS = EDGE_POS.map(([sx, sy, sz]) => {
  const p = [sx, sy, sz];
  if (sy !== 0) return [faceletIndex(p, [0, sy, 0]), faceletIndex(p, [sx, 0, sz])];
  return [faceletIndex(p, [0, 0, sz]), faceletIndex(p, [sx, 0, 0])];
});
function homeColors(pos) {
  const out = [];
  if (pos[1] === 1) out.push(0); else if (pos[1] === -1) out.push(3);
  if (pos[0] === 1) out.push(1); else if (pos[0] === -1) out.push(4);
  if (pos[2] === 1) out.push(2); else if (pos[2] === -1) out.push(5);
  return out;
}
const cornerPieceByKey = new Map();
const cornerUDColor = new Array(8);
CORNER_POS.forEach((p, i) => {
  const cols = homeColors(p).slice().sort((a, b) => a - b);
  cornerPieceByKey.set(cols.join(','), i);
  cornerUDColor[i] = cols.includes(0) ? 0 : 3;
});
const edgePieceByKey = new Map();
const edgePrimaryColor = new Array(12);
EDGE_POS.forEach((p, i) => {
  const cols = homeColors(p).slice().sort((a, b) => a - b);
  edgePieceByKey.set(cols.join(','), i);
  edgePrimaryColor[i] = cols.includes(0) ? 0 : cols.includes(3) ? 3 : cols.includes(2) ? 2 : 5;
});
function keyOf(colors) { return colors.slice().sort((a, b) => a - b).join(','); }

// Derive the cubie tables of a clockwise quarter turn of face f from the
// facelet permutation: apply it to the solved cube's facelets, then read
// off which piece lands at each position and how it is twisted/flipped.
// Table meaning: newCp[i] = oldCp[cp[i]], newCo[i] = (oldCo[cp[i]]+co[i])%3.
function deriveQuarterTables(face) {
  const perm = FACELET_PERM[face];
  const after = new Array(54);
  for (let i = 0; i < 54; i++) after[perm[i]] = (i / 9) | 0;
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const fl = CORNER_FACELETS[i];
    const cols = fl.map(j => after[j]);
    const piece = cornerPieceByKey.get(keyOf(cols));
    cp[i] = piece;
    co[i] = cols.indexOf(cornerUDColor[piece]);
  }
  for (let i = 0; i < 12; i++) {
    const fl = EDGE_FACELETS[i];
    const cols = fl.map(j => after[j]);
    const piece = edgePieceByKey.get(keyOf(cols));
    ep[i] = piece;
    eo[i] = cols[0] === edgePrimaryColor[piece] ? 0 : 1;
  }
  return { cp, co, ep, eo };
}
function composeTables(a, b) {
  // apply a, then b
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[i] = a.cp[b.cp[i]]; co[i] = (a.co[b.cp[i]] + b.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[i] = a.ep[b.ep[i]]; eo[i] = (a.eo[b.ep[i]] + b.eo[i]) % 2; }
  return { cp, co, ep, eo };
}
// 18 moves: move m = face*3 + (quarterTurns-1), quarterTurns 1..3.
const MOVE_TABLES = [];
for (let f = 0; f < 6; f++) {
  const q = deriveQuarterTables(f);
  MOVE_TABLES.push(q);
  MOVE_TABLES.push(composeTables(q, q));
  MOVE_TABLES.push(composeTables(MOVE_TABLES[f * 3 + 1], q));
}
const MOVE_NAME = [];
for (let f = 0; f < 6; f++) for (let p = 0; p < 3; p++)
  MOVE_NAME.push(FACE_LETTER[f] + (p === 0 ? '' : p === 1 ? '2' : "'"));
const OPP_FACE = [3, 4, 5, 0, 1, 2];

// ------------------------------------------------------- cubie <-> facelets
function parseCube(str) {
  const s = str.trim();
  const col = new Array(54);
  for (let i = 0; i < 54; i++) col[i] = FACE_LETTER.indexOf(s[i]);
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const fl = CORNER_FACELETS[i];
    const cols = fl.map(j => col[j]);
    const piece = cornerPieceByKey.get(keyOf(cols));
    cp[i] = piece; co[i] = cols.indexOf(cornerUDColor[piece]);
  }
  for (let i = 0; i < 12; i++) {
    const fl = EDGE_FACELETS[i];
    const cols = fl.map(j => col[j]);
    const piece = edgePieceByKey.get(keyOf(cols));
    ep[i] = piece; eo[i] = cols[0] === edgePrimaryColor[piece] ? 0 : 1;
  }
  return { cp, co, ep, eo };
}
function applyMove(cube, m) {
  const t = MOVE_TABLES[m];
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[i] = cube.cp[t.cp[i]]; co[i] = (cube.co[t.cp[i]] + t.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[i] = cube.ep[t.ep[i]]; eo[i] = (cube.eo[t.ep[i]] + t.eo[i]) % 2; }
  return { cp, co, ep, eo };
}

// -------------------------------------------------------------- coordinates
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const POW3 = [1, 3, 9, 27, 81, 243, 729];
function binom(n, k) {
  if (k < 0 || k > n || n < 0) return 0;
  let r = 1;
  for (let i = 0; i < k; i++) r = r * (n - i) / (i + 1);
  return r;
}
function permRank(arr) {
  const n = arr.length;
  let rank = 0;
  const used = new Array(n).fill(false);
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let v = 0; v < arr[i]; v++) if (!used[v]) c++;
    rank += c * FACT[n - 1 - i];
    used[arr[i]] = true;
  }
  return rank;
}
function permUnrank(rank, n) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const out = new Array(n);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const idx = (rank / f) | 0;
    rank -= idx * f;
    out[i] = avail.splice(idx, 1)[0];
  }
  return out;
}
function twistCoord(co) { let t = 0; for (let i = 0; i < 7; i++) t += co[i] * POW3[i]; return t; }
function flipCoord(eo) { let f = 0; for (let i = 0; i < 11; i++) f += eo[i] << i; return f; }
function sliceCoord(ep) {
  const pos = [], pcs = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) { pos.push(i); pcs.push(ep[i] - 8); }
  let comb = 0;
  for (let k = 0; k < 4; k++) comb += binom(pos[k], k + 1);
  return comb * 24 + permRank(pcs);
}
function cpCoord(cp) { return permRank(cp); }
function epCoord(ep) {
  const seq = [];
  for (let i = 0; i < 12; i++) if (ep[i] < 8) seq.push(ep[i]);
  return permRank(seq);
}
function slicePermCoord(ep) {
  const seq = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) seq.push(ep[i] - 8);
  return permRank(seq);
}
const SLICE_HOME_COMB = 494; // positions {8,9,10,11}: C(8,1)+C(9,2)+C(10,3)+C(11,4)
const ID_CP = [0, 1, 2, 3, 4, 5, 6, 7];
const ID_EP = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
const ZERO8 = [0, 0, 0, 0, 0, 0, 0, 0];
const ZERO12 = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
function cubeFromTwist(t) {
  const co = new Array(8);
  let s = 0;
  for (let i = 0; i < 7; i++) { co[i] = t % 3; t = (t / 3) | 0; s += co[i]; }
  co[7] = (3 - (s % 3)) % 3;
  return { cp: ID_CP.slice(), co, ep: ID_EP.slice(), eo: ZERO12.slice() };
}
function cubeFromFlip(f) {
  const eo = new Array(12);
  let s = 0;
  for (let i = 0; i < 11; i++) { eo[i] = f & 1; f >>= 1; s += eo[i]; }
  eo[11] = s % 2;
  return { cp: ID_CP.slice(), co: ZERO8.slice(), ep: ID_EP.slice(), eo };
}
function combDecode(idx) {
  const pos = new Array(4);
  for (let k = 3; k >= 0; k--) {
    let p = k;
    while (binom(p + 1, k + 1) <= idx) p++;
    pos[k] = p;
    idx -= binom(p, k + 1);
  }
  return pos;
}
function cubeFromSlice(s) {
  const comb = (s / 24) | 0, perm = s % 24;
  const pos = combDecode(comb);
  const pcs = permUnrank(perm, 4);
  const ep = new Array(12);
  let u = 0;
  for (let i = 0; i < 12; i++) ep[i] = -1;
  for (let k = 0; k < 4; k++) ep[pos[k]] = 8 + pcs[k];
  for (let i = 0; i < 12; i++) if (ep[i] === -1) ep[i] = u++;
  return { cp: ID_CP.slice(), co: ZERO8.slice(), ep, eo: ZERO12.slice() };
}
function cubeFromCp(r) {
  return { cp: permUnrank(r, 8), co: ZERO8.slice(), ep: ID_EP.slice(), eo: ZERO12.slice() };
}
function cubeFromEp(r) {
  const seq = permUnrank(r, 8);
  const ep = ID_EP.slice();
  for (let i = 0; i < 8; i++) ep[i] = seq[i];
  return { cp: ID_CP.slice(), co: ZERO8.slice(), ep, eo: ZERO12.slice() };
}
function cubeFromSlicePerm(r) {
  const pcs = permUnrank(r, 4);
  const ep = ID_EP.slice();
  for (let i = 0; i < 4; i++) ep[8 + i] = 8 + pcs[i];
  return { cp: ID_CP.slice(), co: ZERO8.slice(), ep, eo: ZERO12.slice() };
}

// ------------------------------------------------- coordinate move tables
function buildCoordMoveTables() {
  const twistMove = new Int16Array(2187 * 18);
  const flipMove = new Int16Array(2048 * 18);
  const sliceMove = new Int16Array(11880 * 18);
  for (let m = 0; m < 18; m++) {
    for (let t = 0; t < 2187; t++) twistMove[t * 18 + m] = twistCoord(applyMove(cubeFromTwist(t), m).co);
    for (let f = 0; f < 2048; f++) flipMove[f * 18 + m] = flipCoord(applyMove(cubeFromFlip(f), m).eo);
    for (let s = 0; s < 11880; s++) sliceMove[s * 18 + m] = sliceCoord(applyMove(cubeFromSlice(s), m).ep);
  }
  return { twistMove, flipMove, sliceMove };
}
// Phase-2 moves: U U2 U' D D2 D' R2 F2 L2 B2 (move indices into the 18).
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16];
function buildPhase2MoveTables() {
  const cpMove = new Int32Array(40320 * 10);
  const epMove = new Int32Array(40320 * 10);
  const spMove = new Int8Array(24 * 10);
  for (let k = 0; k < 10; k++) {
    const m = P2_MOVES[k];
    for (let c = 0; c < 40320; c++) {
      cpMove[c * 10 + k] = cpCoord(applyMove(cubeFromCp(c), m).cp);
      epMove[c * 10 + k] = epCoord(applyMove(cubeFromEp(c), m).ep);
    }
    for (let s = 0; s < 24; s++) spMove[s * 10 + k] = slicePermCoord(applyMove(cubeFromSlicePerm(s), m).ep);
  }
  return { cpMove, epMove, spMove };
}

// ------------------------------------------------------------ pruning tables
function bfsPrune(nStates, nMoves, moveAt, starts) {
  const prun = new Int8Array(nStates).fill(-1);
  const queue = new Int32Array(nStates);
  let head = 0, tail = 0;
  for (const s of starts) { prun[s] = 0; queue[tail++] = s; }
  while (head < tail) {
    const cur = queue[head++];
    const d = prun[cur];
    for (let m = 0; m < nMoves; m++) {
      const nxt = moveAt(cur, m);
      if (nxt >= 0 && prun[nxt] < 0) { prun[nxt] = d + 1; queue[tail++] = nxt; }
    }
  }
  return prun;
}

// ------------------------------------------------------------------- search
// Fixed node budgets only — never the wall clock, so runs are deterministic.
const NODE_BUDGET_PER_CUBE = 4000000;
const P2_ATTEMPT_NODES = 300000; // max nodes spent on one phase-1 solution's phase 2
const MAX_P1_EXTRA = 3;   // search phase-1 depths lb1 .. lb1+2
const MAX_P1_DEPTH = 13;
const MAX_P2_DEPTH = 14;

function makeSolver() {
  const { twistMove, flipMove, sliceMove } = buildCoordMoveTables();
  const { cpMove, epMove, spMove } = buildPhase2MoveTables();
  // Phase-1 pruning: combined corner+edge orientation (2187*2048).
  const twistFlipPrun = new Int8Array(2187 * 2048).fill(-1);
  {
    const queue = new Int32Array(2187 * 2048);
    let head = 0, tail = 0;
    twistFlipPrun[0] = 0; queue[tail++] = 0;
    // All 18 moves: U/D turns permute the orientation values among their
    // positions, so they change the twist/flip coordinates too.
    const moves = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
    while (head < tail) {
      const cur = queue[head++];
      const d = twistFlipPrun[cur];
      const tw = cur >> 11, fl = cur & 2047;
      const bt = tw * 18, bf = fl * 18;
      for (let i = 0; i < 18; i++) {
        const m = moves[i];
        const nxt = (twistMove[bt + m] << 11) | flipMove[bf + m];
        if (twistFlipPrun[nxt] < 0) { twistFlipPrun[nxt] = d + 1; queue[tail++] = nxt; }
      }
    }
  }
  // Phase-1 slice pruning: multi-source BFS from every state whose four
  // middle edges are in the slice positions (any order).
  const sliceStarts = [];
  for (let p = 0; p < 24; p++) sliceStarts.push(SLICE_HOME_COMB * 24 + p);
  const slicePrun = bfsPrune(11880, 12, (cur, i) => {
    const m = [3, 4, 5, 6, 7, 8, 12, 13, 14, 15, 16, 17][i];
    return sliceMove[cur * 18 + m];
  }, sliceStarts);
  // Phase-2 pruning: (corner perm, slice perm) and (edge perm, slice perm).
  const cpSlicePrun = bfsPrune(40320 * 24, 10, (cur, k) =>
    cpMove[((cur / 24) | 0) * 10 + k] * 24 + spMove[(cur % 24) * 10 + k], [0]);
  const epSlicePrun = bfsPrune(40320 * 24, 10, (cur, k) =>
    epMove[((cur / 24) | 0) * 10 + k] * 24 + spMove[(cur % 24) * 10 + k], [0]);

  const h1 = (tw, fl, sl) => Math.max(twistFlipPrun[(tw << 11) | fl], slicePrun[sl]);
  const h2 = (cp, ep, sp) => Math.max(cpSlicePrun[cp * 24 + sp], epSlicePrun[ep * 24 + sp]);

  function solveCube(cube) {
    const budget = { n: 0, limit: NODE_BUDGET_PER_CUBE };
    let best = null, bestLen = 99;
    const startTw = twistCoord(cube.co), startFl = flipCoord(cube.eo), startSl = sliceCoord(cube.ep);
    const lb1 = h1(startTw, startFl, startSl);

    // --- phase 1: DFS (IDA*) collecting up to `maxSols` solutions at depth d.
    // Children are tried in ascending child-heuristic order (deterministic).
    function dfsP1(tw, fl, sl, depth, lastFace, path, sols, maxSols) {
      if (budget.n >= budget.limit) return true; // aborted
      budget.n++;
      if (h1(tw, fl, sl) > depth) return false;
      if (depth === 0) {
        if (tw === 0 && fl === 0 && ((sl / 24) | 0) === SLICE_HOME_COMB) {
          sols.push(path.slice());
          return sols.length >= maxSols;
        }
        return false;
      }
      const cands = [];
      for (let m = 0; m < 18; m++) {
        const face = (m / 3) | 0;
        if (face === lastFace) continue;
        if (lastFace >= 0 && face === OPP_FACE[lastFace] && face < lastFace) continue;
        const nt = twistMove[tw * 18 + m], nf = flipMove[fl * 18 + m], ns = sliceMove[sl * 18 + m];
        const h = h1(nt, nf, ns);
        if (h > depth - 1) continue;
        cands.push([h, m, nt, nf, ns]);
      }
      cands.sort((a, b) => (a[0] - b[0]) || (a[1] - b[1]));
      for (const [, m, nt, nf, ns] of cands) {
        const face = (m / 3) | 0;
        path.push(m);
        const stop = dfsP1(nt, nf, ns, depth - 1, face, path, sols, maxSols);
        path.pop();
        if (stop) return true;
        if (budget.n >= budget.limit) return true;
      }
      return false;
    }
    // --- phase 2: DFS (IDA*) for the first solution at depth d.
    // Returns 1 = found, 0 = not found, 2 = node budget exhausted.
    // `deadline` is a node-count cap for this attempt (<= global limit).
    function dfsP2(cp, ep, sp, depth, lastFace, path, deadline) {
      if (depth < 0) return 0;
      if (budget.n >= deadline) return 2;
      budget.n++;
      if (h2(cp, ep, sp) > depth) return 0;
      if (depth === 0) return (cp === 0 && ep === 0 && sp === 0) ? 1 : 0;
      const cands = [];
      for (let k = 0; k < 10; k++) {
        const m = P2_MOVES[k];
        const face = (m / 3) | 0;
        if (face === lastFace) continue;
        if (lastFace >= 0 && face === OPP_FACE[lastFace] && face < lastFace) continue;
        const nc = cpMove[cp * 10 + k], ne = epMove[ep * 10 + k], ns = spMove[sp * 10 + k];
        const h = h2(nc, ne, ns);
        if (h > depth - 1) continue;
        cands.push([h, k, nc, ne, ns]);
      }
      cands.sort((a, b) => (a[0] - b[0]) || (a[1] - b[1]));
      for (const [, k, nc, ne, ns] of cands) {
        path.push(P2_MOVES[k]);
        const r = dfsP2(nc, ne, ns, depth - 1, (P2_MOVES[k] / 3) | 0, path, deadline);
        if (r === 1) return 1;
        if (r === 2) return 2;
        path.pop();
      }
      return 0;
    }

    // Phase 1: find the smallest depth with a solution, then try up to two
    // deeper phase-1 depths as well (a longer phase 1 can give a shorter
    // total once phase 2 is added).
    let firstD1 = -1;
    let firstSols = [];
    for (let d1 = lb1; d1 <= MAX_P1_DEPTH; d1++) {
      if (budget.n >= budget.limit) break;
      const sols = [];
      dfsP1(startTw, startFl, startSl, d1, -1, [], sols, 1200);
      if (sols.length) { firstD1 = d1; firstSols = sols; break; }
    }
    if (firstD1 < 0) return [];
    for (let d1 = firstD1; d1 <= Math.min(firstD1 + MAX_P1_EXTRA, MAX_P1_DEPTH); d1++) {
      if (budget.n >= budget.limit) break;
      if (d1 >= bestLen) break; // phase 1 alone already cannot improve
      let sols;
      if (d1 === firstD1) sols = firstSols;
      else { sols = []; dfsP1(startTw, startFl, startSl, d1, -1, [], sols, 1200); }
      // Try the most promising phase-1 solutions first: rank them by
      // their phase-2 lower bound (deterministic tie-break on discovery
      // order). Since the list is sorted, the first solution that cannot
      // beat the incumbent ends the scan for this depth.
      const ranked = sols.map((p1, idx) => {
        let state = cube;
        for (const m of p1) state = applyMove(state, m);
        const cp = cpCoord(state.cp), ep = epCoord(state.ep), sp = slicePermCoord(state.ep);
        return { p1, cp, ep, sp, lb2: Math.max(0, h2(cp, ep, sp)), idx };
      });
      ranked.sort((a, b) => (a.lb2 - b.lb2) || (a.idx - b.idx));
      for (const { p1, cp, ep, sp, lb2 } of ranked) {
        if (budget.n >= budget.limit) break;
        if (d1 + lb2 >= bestLen) break;
        const maxD2 = Math.min(bestLen - 1 - d1, MAX_P2_DEPTH);
        // Cap the nodes spent on this one phase-1 solution so a single hard
        // phase-2 state cannot eat the whole per-cube budget.
        const deadline = Math.min(budget.limit, budget.n + P2_ATTEMPT_NODES);
        for (let d2 = lb2; d2 <= maxD2; d2++) {
          const path = [];
          const r = dfsP2(cp, ep, sp, d2, -1, path, deadline);
          if (r === 1) {
            best = p1.concat(path);
            bestLen = d1 + d2;
            break;
          }
          if (r === 2 || budget.n >= budget.limit) break;
        }
      }
    }
    if (!best) return [];
    return shorten(best);
  }
  return { solveCube };
}

// Merge consecutive moves on the same face (U U -> U2, U U' -> cancel...).
function shorten(moves) {
  let arr = moves.slice();
  let changed = true;
  while (changed) {
    changed = false;
    const out = [];
    for (const m of arr) {
      const f = (m / 3) | 0, q = (m % 3) + 1;
      const last = out.length ? out[out.length - 1] : -1;
      if (last >= 0 && ((last / 3) | 0) === f) {
        const lq = (last % 3) + 1;
        const nq = (lq + q) % 4;
        out.pop();
        if (nq !== 0) out.push(f * 3 + nq - 1);
        changed = true;
      } else out.push(m);
    }
    arr = out;
  }
  return arr;
}

// ---------------------------------------------------------------------- main
const INPUT = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const solver = makeSolver();
for (const id of readdirSync(INPUT).sort()) {
  let moves = [];
  try {
    const str = readFileSync(join(INPUT, id, 'cube.txt'), 'utf8');
    moves = solver.solveCube(parseCube(str));
  } catch { moves = []; }
  mkdirSync(join(OUTPUT, id), { recursive: true });
  writeFileSync(join(OUTPUT, id, 'solution.txt'),
    moves.map(m => MOVE_NAME[m]).join(' ') + '\n');
}
