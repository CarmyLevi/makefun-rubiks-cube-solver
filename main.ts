// Rubik's Cube solver for make.fun's rubiks-cube-solver-01 (program/v1, Node 22).
//
// An original implementation of Herbert Kociemba's two-phase algorithm, written from the
// cube's geometry: every table below is generated at startup from 3D coordinates of the
// facelets and cubies, not copied from any existing solver. Phase 1 drives the cube into
// the subgroup <U, D, R2, F2, L2, B2> (zero corner/edge orientation, UD-slice edges in the
// slice); phase 2 solves inside that subgroup. The search keeps improving on its first
// solution until a fixed node budget is spent, and repeats the whole search from several
// whole-cube rotations and from the inverse cube, keeping the shortest solution found.
//
// Deterministic by construction: budgets count search nodes, never the clock; there is no
// randomness, no network, no environment input. Two runs write identical bytes.
//
// Input:  /input/<id>/cube.txt   54-letter facelet string (faces U, R, F, D, L, B)
// Output: /output/<id>/solution.txt   moves separated by spaces, half-turn metric

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- geometry
// Axes: x toward R, y toward U, z toward F. Face order U R F D L B (indices 0..5).
const FACES = 'URFDLB';
const FACE_NORMAL = [
  [0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1],
];

// Position and outward normal of facelet (face, row, col), rows/cols as the face is seen
// from outside the cube (U up for the side faces, F at the bottom of U's picture and at
// the top of D's picture) -- the facelet order of cube.txt.
function faceletGeom(face, r, c) {
  switch (face) {
    case 0: return [[c - 1, 1, r - 1], [0, 1, 0]];   // U
    case 1: return [[1, 1 - r, 1 - c], [1, 0, 0]];   // R
    case 2: return [[c - 1, 1 - r, 1], [0, 0, 1]];   // F
    case 3: return [[c - 1, -1, 1 - r], [0, -1, 0]]; // D
    case 4: return [[-1, 1 - r, c - 1], [-1, 0, 0]]; // L
    default: return [[1 - c, 1 - r, -1], [0, 0, -1]]; // B
  }
}

const FACELET_INDEX = new Map();
for (let f = 0; f < 6; f++) {
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      const [p, n] = faceletGeom(f, r, c);
      FACELET_INDEX.set(p.join(',') + '|' + n.join(','), f * 9 + r * 3 + c);
    }
  }
}
const faceletAt = (p, n) => FACELET_INDEX.get(p.join(',') + '|' + n.join(','));

// Rotate a vector by a quarter turn about an axis (0=x, 1=y, 2=z); dir +1 is the
// right-hand-rule positive quarter turn, -1 its inverse.
function rotVec(v, axis, dir) {
  const [x, y, z] = v;
  if (axis === 0) return dir > 0 ? [x, -z, y] : [x, z, -y];
  if (axis === 1) return dir > 0 ? [z, y, -x] : [-z, y, x];
  return dir > 0 ? [-y, x, z] : [y, -x, z];
}

// Facelet permutation of a quarter turn of `face` (clockwise seen from outside):
// perm[i] is where the sticker at facelet i moves to.
function faceTurnPerm(face) {
  const n = FACE_NORMAL[face];
  const axis = n[0] !== 0 ? 0 : n[1] !== 0 ? 1 : 2;
  const dir = -n[axis]; // clockwise from outside = negative quarter turn about the outward normal
  const perm = new Int8Array(54);
  for (let f = 0; f < 6; f++) {
    for (let r = 0; r < 3; r++) {
      for (let c = 0; c < 3; c++) {
        const [p, nn] = faceletGeom(f, r, c);
        const i = f * 9 + r * 3 + c;
        if (p[axis] === n[axis]) perm[i] = faceletAt(rotVec(p, axis, dir), rotVec(nn, axis, dir));
        else perm[i] = i;
      }
    }
  }
  return perm;
}

// Facelet permutation of a whole-cube rotation (quarter turns about `axis`, dir as above).
function rotationPerm(axis, dir, times) {
  let perm = Int8Array.from({ length: 54 }, (_, i) => i);
  for (let t = 0; t < times; t++) {
    const next = new Int8Array(54);
    for (let f = 0; f < 6; f++) {
      for (let r = 0; r < 3; r++) {
        for (let c = 0; c < 3; c++) {
          const [p, nn] = faceletGeom(f, r, c);
          next[f * 9 + r * 3 + c] = faceletAt(rotVec(p, axis, dir), rotVec(nn, axis, dir));
        }
      }
    }
    const composed = new Int8Array(54);
    for (let i = 0; i < 54; i++) composed[i] = next[perm[i]];
    perm = composed;
  }
  return perm;
}

function applyFaceletPerm(s, perm) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[perm[i]] = s[i];
  return out.join('');
}

// Where a whole-cube rotation sends each face's normal: faceMap[f] = f'.
function rotationFaceMap(axis, dir, times) {
  const map = [];
  for (let f = 0; f < 6; f++) {
    let n = FACE_NORMAL[f];
    for (let t = 0; t < times; t++) n = rotVec(n, axis, dir);
    map.push(FACE_NORMAL.findIndex((m) => m[0] === n[0] && m[1] === n[1] && m[2] === n[2]));
  }
  return map;
}

// ---------------------------------------------------------------- cubie model
// Corner positions URF UFL ULB UBR DFR DLF DBL DRB; edge positions
// UR UF UL UB DR DF DL DB FR FL BL BR. Coordinates as above.
const CORNER_POS = [
  [1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1],
  [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1],
];
const EDGE_POS = [
  [1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1],
  [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1],
  [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1],
];
const normalFace = (n) => FACE_NORMAL.findIndex((m) => m[0] === n[0] && m[1] === n[1] && m[2] === n[2]);

// Slot normals of a corner position: the U/D normal first, then the other two in a
// consistent cyclic order around the corner (so orientation deltas add up under moves).
function cornerSlotNormals(pos) {
  const yN = [0, pos[1], 0];
  const rest = [[pos[0], 0, 0], [0, 0, pos[2]]];
  const cross = [
    yN[1] * rest[0][2] - yN[2] * rest[0][1],
    yN[2] * rest[0][0] - yN[0] * rest[0][2],
    yN[0] * rest[0][1] - yN[1] * rest[0][0],
  ];
  const dot = cross[0] * pos[0] + cross[1] * pos[1] + cross[2] * pos[2];
  return dot > 0 ? [yN, rest[0], rest[1]] : [yN, rest[1], rest[0]];
}
// Slot normals of an edge position: the primary normal first (U/D if the edge touches
// U or D, else F/B), then the other.
function edgeSlotNormals(pos) {
  const ns = [];
  if (pos[0] !== 0) ns.push([pos[0], 0, 0]);
  if (pos[1] !== 0) ns.push([0, pos[1], 0]);
  if (pos[2] !== 0) ns.push([0, 0, pos[2]]);
  ns.sort((a, b) => {
    const rank = (n) => (n[1] !== 0 ? 0 : n[2] !== 0 ? 1 : 2);
    return rank(a) - rank(b);
  });
  return ns;
}

const CORNER_FACELET = CORNER_POS.map((pos) => cornerSlotNormals(pos).map((n) => faceletAt(pos, n)));
const EDGE_FACELET = EDGE_POS.map((pos) => edgeSlotNormals(pos).map((n) => faceletAt(pos, n)));
const CORNER_COLOR = CORNER_POS.map((pos) => cornerSlotNormals(pos).map((n) => FACES[normalFace(n)]).join(''));
const EDGE_COLOR = EDGE_POS.map((pos) => edgeSlotNormals(pos).map((n) => FACES[normalFace(n)]).join(''));

function solvedCube() {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}
function cloneCube(c) {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}
function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedCube();
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const key = s[CORNER_FACELET[i][ori]] + s[CORNER_FACELET[i][(ori + 1) % 3]] + s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.indexOf(key);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j;
    c.co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.indexOf(a + b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.indexOf(b + a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j;
    c.eo[i] = o;
  }
  return toFacelets(c) === s ? c : null;
}

function toFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) {
    for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  }
  for (let i = 0; i < 12; i++) {
    for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  }
  return out.join('');
}

// Cubie move tables for the six quarter turns, derived by rotating the solved cube's
// cubies in 3D: for each destination position, which position its cubie came from and
// the orientation delta the turn adds there.
function quarterMoveTables() {
  const tables = [];
  for (let face = 0; face < 6; face++) {
    const n = FACE_NORMAL[face];
    const axis = n[0] !== 0 ? 0 : n[1] !== 0 ? 1 : 2;
    const dir = -n[axis];
    const cpFrom = new Int8Array(8);
    const coDelta = new Int8Array(8);
    const epFrom = new Int8Array(12);
    const eoDelta = new Int8Array(12);
    const posKey = (p) => p.join(',');
    const cornerIndex = new Map(CORNER_POS.map((p, i) => [posKey(p), i]));
    const edgeIndex = new Map(EDGE_POS.map((p, i) => [posKey(p), i]));
    for (let i = 0; i < 8; i++) {
      const pos = CORNER_POS[i];
      if (pos[axis] !== n[axis]) { cpFrom[i] = i; coDelta[i] = 0; continue; }
      const dest = cornerIndex.get(posKey(rotVec(pos, axis, dir)));
      const primary = rotVec(cornerSlotNormals(pos)[0], axis, dir);
      const slots = cornerSlotNormals(CORNER_POS[dest]);
      cpFrom[dest] = i;
      coDelta[dest] = slots.findIndex((s) => s[0] === primary[0] && s[1] === primary[1] && s[2] === primary[2]);
    }
    for (let i = 0; i < 12; i++) {
      const pos = EDGE_POS[i];
      if (pos[axis] !== n[axis]) { epFrom[i] = i; eoDelta[i] = 0; continue; }
      const dest = edgeIndex.get(posKey(rotVec(pos, axis, dir)));
      const primary = rotVec(edgeSlotNormals(pos)[0], axis, dir);
      const slots = edgeSlotNormals(EDGE_POS[dest]);
      epFrom[dest] = i;
      eoDelta[dest] = slots.findIndex((s) => s[0] === primary[0] && s[1] === primary[1] && s[2] === primary[2]);
    }
    tables.push({ cpFrom, coDelta, epFrom, eoDelta });
  }
  return tables;
}
const QUARTER = quarterMoveTables();

function applyQuarter(c, face) {
  const t = QUARTER[face];
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  for (let to = 0; to < 8; to++) {
    const from = t.cpFrom[to];
    cp[to] = c.cp[from];
    co[to] = (c.co[from] + t.coDelta[to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    const from = t.epFrom[to];
    ep[to] = c.ep[from];
    eo[to] = (c.eo[from] + t.eoDelta[to]) % 2;
  }
  c.cp = cp; c.co = co; c.ep = ep; c.eo = eo;
  return c;
}
// Move number m = face*3 + power (power 0: quarter, 1: half, 2: counter-quarter).
function applyMove(c, m) {
  const face = (m / 3) | 0;
  for (let k = 0; k <= m % 3; k++) applyQuarter(c, face);
  return c;
}
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// The inverse cube (the state that undoes c).
function invertCube(c) {
  const inv = solvedCube();
  for (let i = 0; i < 8; i++) {
    inv.cp[c.cp[i]] = i;
    inv.co[c.cp[i]] = (3 - c.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    inv.ep[c.ep[i]] = i;
    inv.eo[c.ep[i]] = c.eo[i];
  }
  return inv;
}

// Rotated view of a cube: the conjugate state rho * c * rho^-1 for a whole-cube
// rotation rho, so the centres stay home. A solution of the rotated cube maps back
// move by move through the inverse face map.
function rotateCube(c, axis, dir, times) {
  const perm = rotationPerm(axis, dir, times);
  const faceMap = rotationFaceMap(axis, dir, times);
  const s = applyFaceletPerm(toFacelets(c), perm);
  let out = '';
  for (const ch of s) out += FACES[faceMap[FACES.indexOf(ch)]];
  return fromFacelets(out);
}

// ---------------------------------------------------------------- coordinates
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const CNK = [];
for (let n = 0; n <= 12; n++) {
  CNK.push([]);
  for (let k = 0; k <= 12; k++) {
    CNK[n].push(k === 0 || k === n ? 1 : (k > n ? 0 : CNK[n - 1][k - 1] + CNK[n - 1][k]));
  }
}

const N_TWIST = 2187;   // 3^7 corner orientations
const N_FLIP = 2048;    // 2^11 edge orientations
const N_SLICE = 495;    // C(12,4) UD-slice edge positions
const N_CORNER = 40320; // 8! corner permutations
const N_UDEDGE = 40320; // 8! UD-edge permutations
const N_SLICEPERM = 24; // 4! slice-edge permutations
const SLICE_GOAL = 494; // slice coordinate when the slice edges sit in the slice

function twistGet(co) { let v = 0; for (let i = 0; i < 7; i++) v = v * 3 + co[i]; return v; }
function twistSet(co, v) {
  let sum = 0;
  for (let i = 6; i >= 0; i--) { co[i] = v % 3; sum += co[i]; v = (v / 3) | 0; }
  co[7] = (3 - (sum % 3)) % 3;
}
function flipGet(eo) { let v = 0; for (let i = 0; i < 11; i++) v = v * 2 + eo[i]; return v; }
function flipSet(eo, v) {
  let sum = 0;
  for (let i = 10; i >= 0; i--) { eo[i] = v % 2; sum += eo[i]; v = (v / 2) | 0; }
  eo[11] = sum % 2;
}
function sliceGet(ep) {
  let rank = 0;
  let k = 0;
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) { k++; rank += CNK[i][k]; }
  return rank;
}
function sliceSet(ep, rank) {
  const pos = [];
  for (let k = 4; k >= 1; k--) {
    let p = k - 1;
    while (CNK[p + 1][k] <= rank) p++;
    rank -= CNK[p][k];
    pos.push(p);
  }
  pos.reverse();
  let s = 8;
  let u = 0;
  for (let i = 0; i < 12; i++) ep[i] = pos.includes(i) ? s++ : u++;
}
function permRank(seq) {
  const n = seq.length;
  let rank = 0;
  let used = 0;
  for (let i = 0; i < n; i++) {
    const v = seq[i];
    let smaller = 0;
    for (let u = 0; u < v; u++) if (!(used & (1 << u))) smaller++;
    rank += smaller * FACT[n - 1 - i];
    used |= 1 << v;
  }
  return rank;
}
function permUnrank(rank, n, base) {
  let avail = (1 << n) - 1;
  const out = [];
  for (let i = n - 1; i >= 0; i--) {
    let idx = (rank / FACT[i]) | 0;
    rank -= idx * FACT[i];
    let v = 0;
    while (true) {
      if (avail & (1 << v)) {
        if (idx === 0) break;
        idx--;
      }
      v++;
    }
    avail &= ~(1 << v);
    out.push(base + v);
  }
  return out;
}
function permParity(seq) {
  let inv = 0;
  for (let i = 0; i < seq.length; i++) for (let j = i + 1; j < seq.length; j++) if (seq[j] < seq[i]) inv++;
  return inv % 2;
}
const cornerGet = (cp) => permRank(cp);
function cornerSet(cp, rank) { const p = permUnrank(rank, 8, 0); for (let i = 0; i < 8; i++) cp[i] = p[i]; }
const udEdgeGet = (ep) => permRank(ep.slice(0, 8));
function udEdgeSet(ep, rank) {
  const p = permUnrank(rank, 8, 0);
  for (let i = 0; i < 8; i++) ep[i] = p[i];
  for (let i = 8; i < 12; i++) ep[i] = i;
}
const slicePermGet = (ep) => permRank([ep[8] - 8, ep[9] - 8, ep[10] - 8, ep[11] - 8]);
function slicePermSet(ep, rank) {
  const p = permUnrank(rank, 4, 8);
  for (let i = 0; i < 8; i++) ep[i] = i;
  for (let i = 0; i < 4; i++) ep[8 + i] = p[i];
}

// ---------------------------------------------------------------- tables
// Phase 2 moves: U, U2, U', R2, F2, D, D2, D', L2, B2.
const PHASE2_MOVES = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_PHASE2 = new Uint8Array(18);
for (const m of PHASE2_MOVES) IN_PHASE2[m] = 1;
const ALL_MOVES = Array.from({ length: 18 }, (_, m) => m);

// Moves allowed after a move of face `last` (6 = none yet): never the same face twice,
// and opposite faces only in the order U D, R L, F B (they commute, so one order suffices).
function nextMoves(phase2) {
  const out = [];
  for (let last = 0; last < 7; last++) {
    const list = [];
    const candidates = phase2 ? PHASE2_MOVES : ALL_MOVES;
    for (const m of candidates) {
      const face = (m / 3) | 0;
      if (last === 6 || (face !== last && !(face === (last + 3) % 6 && last >= 3))) list.push(m);
    }
    out.push(Int8Array.from(list));
  }
  return out;
}
const NEXT1 = nextMoves(false);
const NEXT2 = nextMoves(true);

function moveTable(size, set, get) {
  const table = new Int32Array(size * 18);
  const cube = solvedCube();
  for (let v = 0; v < size; v++) {
    set(cube, v);
    for (let face = 0; face < 6; face++) {
      for (let p = 0; p < 3; p++) {
        applyQuarter(cube, face);
        table[v * 18 + face * 3 + p] = get(cube);
      }
      applyQuarter(cube, face); // fourth quarter restores the representative
    }
  }
  return table;
}

// Breadth-first distances from the goal over a product of two coordinates
// (index = a * bSize + b), each coordinate moved by its own move table.
function bfsTable(aSize, bSize, goal, moves, aMove, bMove) {
  const size = aSize * bSize;
  const dist = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  let head = 0;
  let tail = 0;
  dist[goal] = 0;
  queue[tail++] = goal;
  while (head < tail) {
    const cur = queue[head++];
    const d = dist[cur] + 1;
    const a = (cur / bSize) | 0;
    const b = cur % bSize;
    const aBase = a * 18;
    const bBase = b * 18;
    for (const m of moves) {
      const nxt = aMove[aBase + m] * bSize + bMove[bBase + m];
      if (dist[nxt] === 255) {
        dist[nxt] = d;
        queue[tail++] = nxt;
      }
    }
  }
  return dist;
}

// As bfsTable, with a parity bit appended (index = (a * bSize + b) * 2 + parity);
// quarter turns flip the parity, half turns keep it.
function bfsTableParity(aSize, bSize, goal, moves, aMove, bMove) {
  const size = aSize * bSize * 2;
  const dist = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  let head = 0;
  let tail = 0;
  dist[goal] = 0;
  queue[tail++] = goal;
  while (head < tail) {
    const cur = queue[head++];
    const d = dist[cur] + 1;
    const parity = cur & 1;
    const tmp = cur >> 1;
    const a = (tmp / bSize) | 0;
    const b = tmp % bSize;
    const aBase = a * 18;
    const bBase = b * 18;
    for (const m of moves) {
      const nxt = (aMove[aBase + m] * bSize + bMove[bBase + m]) * 2 + (parity ^ (m % 3 !== 1 ? 1 : 0));
      if (dist[nxt] === 255) {
        dist[nxt] = d;
        queue[tail++] = nxt;
      }
    }
  }
  return dist;
}

const T = {};
function initTables() {
  if (T.ready) return;
  T.twist = moveTable(N_TWIST, (c, v) => twistSet(c.co, v), (c) => twistGet(c.co));
  T.flip = moveTable(N_FLIP, (c, v) => flipSet(c.eo, v), (c) => flipGet(c.eo));
  T.slice = moveTable(N_SLICE, (c, v) => sliceSet(c.ep, v), (c) => sliceGet(c.ep));
  T.corner = moveTable(N_CORNER, (c, v) => cornerSet(c.cp, v), (c) => cornerGet(c.cp));
  T.udEdge = moveTable(N_UDEDGE, (c, v) => udEdgeSet(c.ep, v), (c) => udEdgeGet(c.ep));
  T.slicePerm = moveTable(N_SLICEPERM, (c, v) => slicePermSet(c.ep, v), (c) => {
    for (let i = 8; i < 12; i++) if (c.ep[i] < 8) return -1;
    return slicePermGet(c.ep);
  });
  // Edge permutation effect of each of the 18 moves (for phase-2 coordinates at a
  // phase-1 leaf): EP_FROM[m][to] = position the edge at `to` came from.
  T.epFrom = [];
  for (let m = 0; m < 18; m++) {
    const cube = solvedCube();
    applyMove(cube, m);
    const from = new Int8Array(12);
    for (let to = 0; to < 12; to++) from[to] = cube.ep[to];
    T.epFrom.push(from);
  }
  T.sliceTwist = bfsTable(N_TWIST, N_SLICE, SLICE_GOAL, ALL_MOVES, T.twist, T.slice);
  T.sliceFlip = bfsTable(N_FLIP, N_SLICE, SLICE_GOAL, ALL_MOVES, T.flip, T.slice);
  T.flipTwist = bfsTable(N_FLIP, N_TWIST, 0, ALL_MOVES, T.flip, T.twist);
  T.cornerSlice = bfsTableParity(N_CORNER, N_SLICEPERM, 0, PHASE2_MOVES, T.corner, T.slicePerm);
  T.udEdgeSlice = bfsTableParity(N_UDEDGE, N_SLICEPERM, 0, PHASE2_MOVES, T.udEdge, T.slicePerm);
  T.ready = true;
}

// ---------------------------------------------------------------- search
// Two-phase search for one cube: iterative deepening on the phase-1 depth; at each
// phase-1 solution, iterative deepening inside phase 2. Keeps the shortest solution
// found within `maxLen` moves until `nodeBudget` search nodes are spent (or, with
// `first`, stops at the first solution). Returns {moves, nodes}; moves null if none.
function solveTwoPhase(cube, maxLen, nodeBudget, first) {
  initTables();
  const flip0 = flipGet(cube.eo);
  const twist0 = twistGet(cube.co);
  const slice0 = sliceGet(cube.ep);
  const corner0 = cornerGet(cube.cp);
  const parity0 = permParity(cube.cp);
  const ep0 = cube.ep;

  const sliceTwist = T.sliceTwist;
  const sliceFlip = T.sliceFlip;
  const flipTwist = T.flipTwist;
  const cornerSlice = T.cornerSlice;
  const udEdgeSlice = T.udEdgeSlice;
  const twistMove = T.twist;
  const flipMove = T.flip;
  const sliceMove = T.slice;
  const cornerMove = T.corner;
  const udEdgeMove = T.udEdge;
  const slicePermMove = T.slicePerm;

  const path = new Int8Array(40);
  let best = null;
  let bestLen = maxLen + 1;
  let nodes = 0;
  let stop = false;

  function dist1(flip, twist, slice) {
    const a = sliceFlip[flip * N_SLICE + slice];
    const b = sliceTwist[twist * N_SLICE + slice];
    const c = flipTwist[flip * N_TWIST + twist];
    return a > b ? (a > c ? a : c) : (b > c ? b : c);
  }
  function dist2(corner, udEdge, sp, parity) {
    const a = cornerSlice[(corner * N_SLICEPERM + sp) * 2 + parity];
    const b = udEdgeSlice[(udEdge * N_SLICEPERM + sp) * 2 + parity];
    return a > b ? a : b;
  }

  // Bounded depth-first search inside phase 2: the first solution of at most
  // `remaining` further moves, or -1. One pass per phase-1 leaf (no iterative
  // deepening restarts); the global best bound tightens as solutions improve.
  function phase2(depth, remaining, corner, udEdge, sp, parity, last) {
    if (++nodes > nodeBudget) { stop = true; return -1; }
    if (corner === 0 && udEdge === 0 && sp === 0) return depth;
    if (remaining === 0 || dist2(corner, udEdge, sp, parity) > remaining) return -1;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      const r = phase2(depth + 1, remaining - 1, cornerMove[corner * 18 + m], udEdgeMove[udEdge * 18 + m], slicePermMove[sp * 18 + m], parity ^ (m % 3 !== 1 ? 1 : 0), (m / 3) | 0);
      if (r >= 0) return r;
      if (stop) return -1;
    }
    return -1;
  }

  function startPhase2(d1) {
    let corner = corner0;
    let parity = parity0;
    let ep = ep0;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      corner = cornerMove[corner * 18 + m];
      parity ^= m % 3 !== 1 ? 1 : 0;
      const from = T.epFrom[m];
      const next = new Array(12);
      for (let to = 0; to < 12; to++) next[to] = ep[from[to]];
      ep = next;
    }
    const udEdge = udEdgeGet(ep);
    const sp = slicePermGet(ep);
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    if (d1 + dist2(corner, udEdge, sp, parity) >= bestLen) return;
    const total = phase2(d1, bestLen - 1 - d1, corner, udEdge, sp, parity, last);
    if (total >= 0) {
      best = Array.from(path.subarray(0, total));
      bestLen = total;
      if (first) stop = true;
    }
  }

  function phase1(depth, togo, flip, twist, slice, last) {
    if (++nodes > nodeBudget) { stop = true; return; }
    if (togo === 0) {
      if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN_PHASE2[path[depth - 1]])) startPhase2(depth);
      return;
    }
    if (dist1(flip, twist, slice) > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1, flipMove[flip * 18 + m], twistMove[twist * 18 + m], sliceMove[slice * 18 + m], (m / 3) | 0);
      if (stop) return;
    }
  }

  for (let d1 = dist1(flip0, twist0, slice0); d1 < bestLen && !stop; d1++) {
    phase1(0, d1, flip0, twist0, slice0, 6);
  }
  return { moves: best, nodes: Math.min(nodes, nodeBudget) };
}

// Shorten a solution by merging same-face neighbours (also across a commuting
// opposite-face move). Purely local; never lengthens.
function simplify(moves) {
  const quarters = (m) => [1, 2, 3][m % 3];
  const fromQuarters = (face, q) => face * 3 + (q === 1 ? 0 : q === 2 ? 1 : 2);
  let list = moves.slice();
  let changed = true;
  while (changed) {
    changed = false;
    const out = [];
    for (const m of list) {
      const face = (m / 3) | 0;
      if (out.length > 0 && ((out[out.length - 1] / 3) | 0) === face) {
        const q = (quarters(out.pop()) + quarters(m)) % 4;
        if (q !== 0) out.push(fromQuarters(face, q));
        changed = true;
      } else out.push(m);
    }
    list = out;
    for (let i = 0; i + 2 < list.length; i++) {
      const a = (list[i] / 3) | 0;
      const b = (list[i + 1] / 3) | 0;
      const c = (list[i + 2] / 3) | 0;
      if (a === c && b === (a + 3) % 6) {
        const tmp = list[i + 1];
        list[i + 1] = list[i + 2];
        list[i + 2] = tmp;
        changed = true;
      }
    }
  }
  return list;
}

// ---------------------------------------------------------------- multi-view driver
// Whole-cube rotations tried as extra views, best first: the two other phase-1 axes,
// then 180-degree turns, then spins about the UD axis.
const VIEWS = [
  { axis: 0, dir: 1, times: 1 }, // UD axis -> FB axis
  { axis: 2, dir: 1, times: 1 }, // UD axis -> RL axis
  { axis: 0, dir: 1, times: 3 },
  { axis: 2, dir: 1, times: 3 },
  { axis: 0, dir: 1, times: 2 },
  { axis: 2, dir: 1, times: 2 },
  { axis: 1, dir: 1, times: 1 },
  { axis: 1, dir: 1, times: 3 },
  { axis: 1, dir: 1, times: 2 },
];
// Deterministic node budgets (search nodes, never wall time).
const BUDGET_MAIN = 5000000;   // first view, improving search
const BUDGET_VIEW = 1100000;   // each extra view
const BUDGET_INVERSE = 1100000; // inverse cube, first view
const BUDGET_EMERGENCY = 15000000; // first-solution guarantee if the main search found none

function solveCube(cube) {
  if (isSolved(cube)) return [];
  let best = null;
  const consider = (moves) => {
    if (moves === null) return;
    const s = simplify(moves);
    if (best === null || s.length < best.length) best = s;
  };
  const main = solveTwoPhase(cube, 22, BUDGET_MAIN, false);
  consider(main.moves);
  if (best === null) {
    // No solution yet: guarantee one before spending nodes on extra views.
    consider(solveTwoPhase(cube, 22, BUDGET_EMERGENCY, true).moves);
  }
  if (best !== null && best.length <= 14) return best;
  for (const view of VIEWS) {
    if (best !== null && best.length <= 14) break;
    const rotated = rotateCube(cube, view.axis, view.dir, view.times);
    if (rotated === null) continue;
    const faceMap = rotationFaceMap(view.axis, view.dir, view.times);
    const invMap = [];
    faceMap.forEach((v, i) => { invMap[v] = i; });
    const maxLen = best === null ? 22 : best.length - 1;
    if (maxLen < 0) break;
    const r = solveTwoPhase(rotated, maxLen, BUDGET_VIEW, false);
    if (r.moves !== null) consider(r.moves.map((m) => invMap[(m / 3) | 0] * 3 + (m % 3)));
  }
  if (best === null || best.length > 14) {
    const inv = invertCube(cube);
    const maxLen = best === null ? 22 : best.length - 1;
    if (maxLen >= 0) {
      const r = solveTwoPhase(inv, maxLen, BUDGET_INVERSE, false);
      if (r.moves !== null) {
        consider(r.moves.slice().reverse().map((m) => ((m / 3) | 0) * 3 + (m % 3 === 1 ? 1 : m % 3 === 0 ? 2 : 0)));
      }
    }
  }
  if (best === null) {
    const r = solveTwoPhase(cube, 22, BUDGET_EMERGENCY, true);
    consider(r.moves);
  }
  // best is still null only if every search ran out of nodes before a first
  // solution; the caller then writes an empty (valid, scoreless) answer.
  return best === null ? [] : best;
}

// ---------------------------------------------------------------- driver
const INPUT_DIR = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT_DIR = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

initTables();
for (const id of readdirSync(INPUT_DIR).sort()) {
  let answer = '';
  try {
    const text = readFileSync(join(INPUT_DIR, id, 'cube.txt'), 'utf8').trim();
    const cube = fromFacelets(text);
    if (cube !== null) answer = solveCube(cube).map(moveName).join(' ');
  } catch {
    answer = '';
  }
  mkdirSync(join(OUTPUT_DIR, id), { recursive: true });
  writeFileSync(join(OUTPUT_DIR, id, 'solution.txt'), answer + '\n');
}
