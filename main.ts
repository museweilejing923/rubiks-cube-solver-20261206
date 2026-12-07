// Rubik's Cube solver for make.fun rubiks-cube-solver-01-run-20261206.
//
// A two-phase (Kociemba-style) solver written from scratch for this entry:
//   - the cubie model, facelet conversion and all move tables are derived at
//     startup from a small 3D sticker geometry (positions + normals), so no
//     move table is copied from anywhere;
//   - phase 1 drives twist/flip/UD-slice coordinates to the G1 subgroup;
//   - phase 2 solves G1 states with IDA* guided by projection pruning tables
//     plus an exact distance ball around the solved phase-2 state;
//   - improvement search iterates on the total solution length, enumerating
//     G1 states and running phase 2 only for candidates whose lower bound
//     can beat the incumbent, with same-face merging across the boundary;
//   - the search runs on three whole-cube axes (UD, RL, FB) and the shortest
//     result wins;
//   - all budgeting is by deterministic node counts, never by the clock, so
//     two runs on the same input produce byte-identical output.
//
// Input:  MAKEFUN_INPUT_DIR/<id>/cube.txt   (54-letter Kociemba facelet string)
// Output: MAKEFUN_OUTPUT_DIR/<id>/solution.txt (space-separated HTM moves)

import { chmodSync, mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- geometry
// Axes: x = R(+)/L(-), y = U(+)/D(-), z = F(+)/B(-). Faces U,R,F,D,L,B = 0..5.
const FACES = 'URFDLB';
const NORM = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
// "Up" of each face picture (toward row 1): U up for R,F,L,B; F at the bottom
// of U's picture (row 1 toward B); F at the top of D's picture.
const UP = [[0, 0, -1], [0, 1, 0], [0, 1, 0], [0, 0, 1], [0, 1, 0], [0, 1, 0]];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const RIGHT = NORM.map((n, i) => cross(UP[i], n));

// Facelet slots 0..53: face-major, row-major inside a face.
const SLOT_POS = [];
const SLOT_NORM = [];
const SLOT_OF = new Map();
for (let f = 0; f < 6; f++) {
  for (let r = 0; r < 3; r++) {
    for (let c = 0; c < 3; c++) {
      const p = [0, 0, 0];
      for (let a = 0; a < 3; a++) p[a] = NORM[f][a] + UP[f][a] * (1 - r) + RIGHT[f][a] * (c - 1);
      SLOT_POS.push(p);
      SLOT_NORM.push(NORM[f]);
      SLOT_OF.set(p.join(',') + '|' + NORM[f].join(','), SLOT_POS.length - 1);
    }
  }
}
const slotAt = (p, n) => SLOT_OF.get(p.join(',') + '|' + n.join(','));

// One +90-degree rotation about a positive coordinate axis (right-hand rule).
function rotPlus(v, axis) {
  if (axis === 0) return [v[0], -v[2], v[1]];
  if (axis === 1) return [v[2], v[1], -v[0]];
  return [-v[1], v[0], v[2]];
}
function rotTurns(v, axis, turns) {
  let out = v;
  const t = ((turns % 4) + 4) % 4;
  for (let i = 0; i < t; i++) out = rotPlus(out, axis);
  return out;
}
// Rotate vector v by `turns` quarter turns about the unit axis vector n.
function rotAbout(v, n, turns) {
  const axis = n[0] !== 0 ? 0 : n[1] !== 0 ? 1 : 2;
  return rotTurns(v, axis, turns * n[axis]);
}

// Corner and edge positions, in the usual Kociemba numbering.
const CORNER_POS = [
  [1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1],
  [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1],
]; // URF UFL ULB UBR DFR DLF DBL DRB
const EDGE_POS = [
  [1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1],
  [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1],
  [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1],
]; // UR UF UL UB DR DF DL DB FR FL BL BR

// Slot triples per corner position: U/D slot first, then the other two in
// clockwise order as seen from outside the vertex.
const CORNER_SLOTS = CORNER_POS.map((p) => {
  const normals = [];
  for (let a = 0; a < 3; a++) {
    const n = [0, 0, 0];
    n[a] = p[a];
    normals.push(n);
  }
  const ud = normals[1];
  const rest = [normals[0], normals[2]];
  const s = dot(cross(ud, rest[0]), p);
  const ordered = s < 0 ? [ud, rest[0], rest[1]] : [ud, rest[1], rest[0]];
  return ordered.map((n) => slotAt(p, n));
});
// Slot pairs per edge position: primary slot first (U/D for UD edges, F/B
// for the four slice edges).
const EDGE_SLOTS = EDGE_POS.map((p) => {
  const normals = [];
  for (let a = 0; a < 3; a++) {
    if (p[a] === 0) continue;
    const n = [0, 0, 0];
    n[a] = p[a];
    normals.push(n);
  }
  const primaryAxis = p[1] !== 0 ? 1 : 2;
  normals.sort((x, y) => Math.abs(y[primaryAxis]) - Math.abs(x[primaryAxis]));
  return normals.map((n) => slotAt(p, n));
});
const faceOfNormal = (n) => NORM.findIndex((m) => m[0] === n[0] && m[1] === n[1] && m[2] === n[2]);
// Cubie colours in slot order, read off the home position.
const CORNER_COLORS = CORNER_SLOTS.map((slots) => slots.map((s) => faceOfNormal(SLOT_NORM[s])));
const EDGE_COLORS = EDGE_SLOTS.map((slots) => slots.map((s) => faceOfNormal(SLOT_NORM[s])));
const colorKey = (arr) => arr.slice().sort((a, b) => a - b).join(',');
const CORNER_BY_COLORS = new Map(CORNER_COLORS.map((c, i) => [colorKey(c), i]));
const EDGE_BY_COLORS = new Map(EDGE_COLORS.map((c, i) => [colorKey(c), i]));

// ------------------------------------------------------------- conversions
function faceletsToCubie(fl) {
  const cp = new Int8Array(8), co = new Int8Array(8);
  const ep = new Int8Array(12), eo = new Int8Array(12);
  for (let i = 0; i < 8; i++) {
    const slots = CORNER_SLOTS[i];
    const cols = [fl[slots[0]], fl[slots[1]], fl[slots[2]]];
    const cubie = CORNER_BY_COLORS.get(colorKey(cols));
    if (cubie === undefined) return null;
    cp[i] = cubie;
    co[i] = (3 - CORNER_COLORS[cubie].indexOf(cols[0])) % 3;
  }
  for (let i = 0; i < 12; i++) {
    const slots = EDGE_SLOTS[i];
    const cols = [fl[slots[0]], fl[slots[1]]];
    const cubie = EDGE_BY_COLORS.get(colorKey(cols));
    if (cubie === undefined) return null;
    ep[i] = cubie;
    eo[i] = cols[0] === EDGE_COLORS[cubie][0] ? 0 : 1;
  }
  return { cp, co, ep, eo };
}
function cubieToFacelets(st) {
  const fl = new Int8Array(54);
  for (let f = 0; f < 6; f++) fl[f * 9 + 4] = f;
  for (let i = 0; i < 8; i++) {
    const cols = CORNER_COLORS[st.cp[i]];
    for (let n = 0; n < 3; n++) fl[CORNER_SLOTS[i][(n + st.co[i]) % 3]] = cols[n];
  }
  for (let i = 0; i < 12; i++) {
    const cols = EDGE_COLORS[st.ep[i]];
    for (let n = 0; n < 2; n++) fl[EDGE_SLOTS[i][(n + st.eo[i]) % 2]] = cols[n];
  }
  return fl;
}
function parseFacelets(text) {
  const t = text.trim();
  if (t.length !== 54) return null;
  const fl = new Int8Array(54);
  for (let i = 0; i < 54; i++) {
    const f = FACES.indexOf(t[i]);
    if (f < 0) return null;
    fl[i] = f;
  }
  for (let f = 0; f < 6; f++) if (fl[f * 9 + 4] !== f) return null;
  return faceletsToCubie(fl);
}

// ------------------------------------------------------------------- moves
// Move m = face*3 + power; power 0 = clockwise quarter, 1 = half, 2 = ccw.
const SOLVED_FL = cubieToFacelets({
  cp: Int8Array.from([0, 1, 2, 3, 4, 5, 6, 7]), co: new Int8Array(8),
  ep: Int8Array.from([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]), eo: new Int8Array(12),
});
function applyStickerMove(fl, m) {
  const face = (m / 3) | 0, power = m % 3;
  const n = NORM[face];
  const turns = power === 0 ? -1 : power === 1 ? 2 : 1; // about +n, CW is -90
  const out = Int8Array.from(fl);
  for (let s = 0; s < 54; s++) {
    if (dot(SLOT_POS[s], n) !== 1) continue;
    const p2 = rotAbout(SLOT_POS[s], n, turns);
    const n2 = rotAbout(SLOT_NORM[s], n, turns);
    out[slotAt(p2, n2)] = fl[s];
  }
  return out;
}
const MOVE_CP = [], MOVE_CO = [], MOVE_EP = [], MOVE_EO = [];
for (let m = 0; m < 18; m++) {
  const st = faceletsToCubie(applyStickerMove(SOLVED_FL, m));
  MOVE_CP.push(st.cp); MOVE_CO.push(st.co); MOVE_EP.push(st.ep); MOVE_EO.push(st.eo);
}
const invMove = (m) => ((m / 3) | 0) * 3 + (m % 3 === 1 ? 1 : 2 - (m % 3));

// Edge permutation of the working state, maintained along the phase-1 path
// (phase 2 needs the edge coordinates of every G1 state reached).
const EP = new Int8Array(12);
const TEP = new Int8Array(12);
function applyEdges(m) {
  const mep = MOVE_EP[m];
  for (let i = 0; i < 12; i++) TEP[i] = EP[mep[i]];
  EP.set(TEP);
}

// -------------------------------------------------------------- coordinates
const POW3 = [1, 3, 9, 27, 81, 243, 729];
const CHOOSE = [];
for (let n = 0; n <= 12; n++) {
  CHOOSE.push([]);
  for (let k = 0; k <= 12; k++) {
    CHOOSE[n][k] = k === 0 || k === n ? 1 : k > n ? 0 : CHOOSE[n - 1][k - 1] + CHOOSE[n - 1][k];
  }
}
const POPC = new Uint8Array(256);
for (let i = 1; i < 256; i++) POPC[i] = POPC[i >> 1] + (i & 1);
function twistOf(co) { let t = 0; for (let i = 0; i < 7; i++) t += co[i] * POW3[i]; return t; }
function flipOf(eo) { let t = 0; for (let i = 0; i < 11; i++) t += eo[i] << i; return t; }
function sliceOf(ep) {
  const pos = [0, 0, 0, 0];
  let q = 0;
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos[q++] = i;
  return 494 - (CHOOSE[pos[0]][1] + CHOOSE[pos[1]][2] + CHOOSE[pos[2]][3] + CHOOSE[pos[3]][4]);
}
// Lehmer rank of a permutation of 0..n-1 held in arr[offset..offset+n-1].
function permRank(arr, n, offset) {
  let idx = 0, used = 0;
  for (let i = 0; i < n; i++) {
    const v = arr[offset + i];
    idx = idx * (n - i) + POPC[((1 << v) - 1) & ~used & 255];
    used |= 1 << v;
  }
  return idx;
}
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
function permUnrank(idx, n, out, offset, base) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(base + i);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const k = (idx / f) | 0;
    idx -= k * f;
    out[offset + i] = avail.splice(k, 1)[0];
  }
}

// Coordinate move tables.
const TWIST_MOVE = new Int16Array(2187 * 18);
const FLIP_MOVE = new Int16Array(2048 * 18);
const SLICE_MOVE = new Int16Array(495 * 18);
const CORNER_MOVE = new Int32Array(40320 * 18);
const UDEDGE_MOVE = new Int32Array(40320 * 18);
const SLICEPERM_MOVE = new Int16Array(24 * 18);
(function buildMoveTables() {
  const co = new Int8Array(8), co2 = new Int8Array(8);
  for (let t = 0; t < 2187; t++) {
    let x = t, sum = 0;
    for (let i = 0; i < 7; i++) { co[i] = x % 3; x = (x / 3) | 0; sum += co[i]; }
    co[7] = (3 - (sum % 3)) % 3;
    for (let m = 0; m < 18; m++) {
      for (let i = 0; i < 8; i++) co2[i] = (co[MOVE_CP[m][i]] + MOVE_CO[m][i]) % 3;
      TWIST_MOVE[t * 18 + m] = twistOf(co2);
    }
  }
  const eo = new Int8Array(12), eo2 = new Int8Array(12);
  for (let t = 0; t < 2048; t++) {
    let sum = 0;
    for (let i = 0; i < 11; i++) { eo[i] = (t >> i) & 1; sum += eo[i]; }
    eo[11] = sum & 1;
    for (let m = 0; m < 18; m++) {
      for (let i = 0; i < 12; i++) eo2[i] = (eo[MOVE_EP[m][i]] + MOVE_EO[m][i]) & 1;
      FLIP_MOVE[t * 18 + m] = flipOf(eo2);
    }
  }
  const ep = new Int8Array(12), ep2 = new Int8Array(12);
  for (let s = 0; s < 495; s++) {
    let k = 494 - s;
    const pos = [0, 0, 0, 0];
    for (let q = 3; q >= 0; q--) {
      let p = q;
      while (CHOOSE[p + 1][q + 1] <= k) p++;
      pos[q] = p;
      k -= CHOOSE[p][q + 1];
    }
    let ud = 0, sl = 8;
    for (let i = 0; i < 12; i++) ep[i] = pos.includes(i) ? sl++ : ud++;
    for (let m = 0; m < 18; m++) {
      for (let i = 0; i < 12; i++) ep2[i] = ep[MOVE_EP[m][i]];
      SLICE_MOVE[s * 18 + m] = sliceOf(ep2);
    }
  }
  const cp = new Int8Array(8), cp2 = new Int8Array(8);
  for (let c = 0; c < 40320; c++) {
    permUnrank(c, 8, cp, 0, 0);
    for (let m = 0; m < 18; m++) {
      for (let i = 0; i < 8; i++) cp2[i] = cp[MOVE_CP[m][i]];
      CORNER_MOVE[c * 18 + m] = permRank(cp2, 8, 0);
    }
  }
  for (let e = 0; e < 40320; e++) {
    permUnrank(e, 8, ep, 0, 0);
    for (let i = 8; i < 12; i++) ep[i] = i;
    for (let m = 0; m < 18; m++) {
      for (let i = 0; i < 8; i++) ep2[i] = ep[MOVE_EP[m][i]];
      UDEDGE_MOVE[e * 18 + m] = permRank(ep2, 8, 0);
    }
  }
  const sp4 = new Int8Array(4);
  for (let s = 0; s < 24; s++) {
    for (let i = 0; i < 8; i++) ep[i] = i;
    permUnrank(s, 4, ep, 8, 8);
    for (let m = 0; m < 18; m++) {
      for (let i = 0; i < 4; i++) sp4[i] = ep[MOVE_EP[m][8 + i]] - 8;
      SLICEPERM_MOVE[s * 18 + m] = permRank(sp4, 4, 0);
    }
  }
})();

// Phase-2 moves: U/D any power, R/L/F/B half only.
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16];
const FACE_OF = new Int8Array(18);
const AXIS_OF = new Int8Array(18);
for (let m = 0; m < 18; m++) { FACE_OF[m] = (m / 3) | 0; AXIS_OF[m] = FACE_OF[m] % 3; }

// Projection pruning tables by BFS from the solved coordinate.
function bfsPair(sizeA, sizeB, moveA, moveB, moves) {
  const dist = new Uint8Array(sizeA * sizeB).fill(255);
  const queue = new Int32Array(sizeA * sizeB);
  let head = 0, tail = 0;
  dist[0] = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const cur = queue[head++];
    const a = (cur / sizeB) | 0, b = cur % sizeB;
    const d = dist[cur] + 1;
    const aBase = a * 18, bBase = b * 18;
    for (let i = 0; i < moves.length; i++) {
      const m = moves[i];
      const nxt = moveA[aBase + m] * sizeB + moveB[bBase + m];
      if (dist[nxt] === 255) { dist[nxt] = d; queue[tail++] = nxt; }
    }
  }
  // Unreached projection pairs never occur in a real search state; map the
  // sentinel to 0 so the table stays admissible everywhere.
  for (let i = 0; i < dist.length; i++) if (dist[i] === 255) dist[i] = 0;
  return dist;
}
const ALL_MOVES = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
const PRUNE_TWIST_SLICE = bfsPair(2187, 495, TWIST_MOVE, SLICE_MOVE, ALL_MOVES);
const PRUNE_FLIP_SLICE = bfsPair(2048, 495, FLIP_MOVE, SLICE_MOVE, ALL_MOVES);
const PRUNE_TWIST_FLIP = bfsPair(2187, 2048, TWIST_MOVE, FLIP_MOVE, ALL_MOVES);
const PRUNE_CORNER_SP = bfsPair(40320, 24, CORNER_MOVE, SLICEPERM_MOVE, P2_MOVES);
const PRUNE_UDEDGE_SP = bfsPair(40320, 24, UDEDGE_MOVE, SLICEPERM_MOVE, P2_MOVES);

// Corner perm x orientation-of-4-cubies projections (closed coordinates).
function buildCpO4(base) {
  const delta = new Int8Array(40320 * 18);
  const cp = new Int8Array(8);
  for (let c = 0; c < 40320; c++) {
    permUnrank(c, 8, cp, 0, 0);
    for (let m = 0; m < 18; m++) {
      let packed = 0;
      for (let i = 0; i < 8; i++) {
        const cub = cp[MOVE_CP[m][i]];
        if (cub >= base && cub < base + 4) packed |= (MOVE_CO[m][i] & 3) << (2 * (cub - base));
      }
      delta[c * 18 + m] = packed;
    }
  }
  const dist = new Uint8Array(40320 * 81).fill(255);
  const queue = new Int32Array(40320 * 81);
  let head = 0, tail = 0;
  dist[0] = 0; queue[tail++] = 0;
  while (head < tail) {
    const cur = queue[head++];
    const c = (cur / 81) | 0, o = cur - c * 81;
    const d = dist[cur] + 1;
    const cBase = c * 18;
    const d0 = o % 3, d1 = ((o / 3) | 0) % 3, d2 = ((o / 9) | 0) % 3, d3 = (o / 27) | 0;
    for (let m = 0; m < 18; m++) {
      const pk = delta[cBase + m];
      const o2 = ((d0 + (pk & 3)) % 3) + 3 * ((d1 + ((pk >> 2) & 3)) % 3) + 9 * ((d2 + ((pk >> 4) & 3)) % 3) + 27 * ((d3 + ((pk >> 6) & 3)) % 3);
      const nxt = CORNER_MOVE[cBase + m] * 81 + o2;
      if (dist[nxt] === 255) { dist[nxt] = d; queue[tail++] = nxt; }
    }
  }
  for (let i = 0; i < dist.length; i++) if (dist[i] === 255) dist[i] = 0;
  return { dist, delta };
}
const O4A = buildCpO4(0);
const O4B = buildCpO4(4);
const PRUNE_CP_O4A = O4A.dist, PRUNE_CP_O4B = O4B.dist;
function o4Next(o, pk) {
  return ((o % 3) + (pk & 3)) % 3 + 3 * ((((o / 3) | 0) % 3) + ((pk >> 2) & 3)) % 3 + 9 * ((((o / 9) | 0) % 3) + ((pk >> 4) & 3)) % 3 + 27 * (((o / 27) | 0) + ((pk >> 6) & 3)) % 3;
}
function o4Of(cpArr, coArr, base) {
  let o = 0;
  for (let i = 0; i < 8; i++) {
    const cub = cpArr[i];
    if (cub >= base && cub < base + 4) o += coArr[i] * POW3[cub - base];
  }
  return o;
}


// Exact phase-2 distance ball around the solved state, in a hash table.
// BFS levels are added while the state count stays under the cap; states
// outside the ball fall back to the projection tables. Keys are stored
// split (corner/edge part in 32 bits, slice perm in a byte) to keep the
// table small.
const BALL_BITS = 23;
const BALL_SIZE = 1 << BALL_BITS;
const BALL_MASK = BALL_SIZE - 1;
const BALL_KEYS = new Uint32Array(BALL_SIZE); // (cp*40320+ep)+1, 0 = empty
const BALL_SP = new Uint8Array(BALL_SIZE);
const BALL_DIST = new Uint8Array(BALL_SIZE);
const BALL_CAP = 6500000;
let BALL_DEPTH = 0;
function ballSlot(cp, ep, sp) {
  const key3 = cp * 40320 + ep;
  let h = (Math.imul(key3, 2654435761) ^ Math.imul(sp + 1, 40503)) & BALL_MASK;
  const stored = key3 + 1;
  while (BALL_KEYS[h] !== 0 && !(BALL_KEYS[h] === stored && BALL_SP[h] === sp)) h = (h + 1) & BALL_MASK;
  return h;
}
(function buildBall() {
  let frontier = [0]; // packed key (cp*40320+ep)*24+sp; solved = 0
  BALL_KEYS[ballSlot(0, 0, 0)] = 1;
  BALL_DIST[ballSlot(0, 0, 0)] = 0;
  let total = 1;
  for (let depth = 1; depth <= 12; depth++) {
    // Stop before a level that would push the table past its cap: a level
    // adds at most ~4 new states per frontier state at these depths.
    if (total + Math.floor(frontier.length * 3.4) > BALL_CAP) break;
    const next = [];
    for (const key of frontier) {
      const sp = key % 24;
      const tmp = (key - sp) / 24;
      const ep = tmp % 40320;
      const cp = (tmp - ep) / 40320;
      for (const m of P2_MOVES) {
        const ncp = CORNER_MOVE[cp * 18 + m];
        const nep = UDEDGE_MOVE[ep * 18 + m];
        const nsp = SLICEPERM_MOVE[sp * 18 + m];
        const slot = ballSlot(ncp, nep, nsp);
        if (BALL_KEYS[slot] === 0) {
          BALL_KEYS[slot] = ncp * 40320 + nep + 1;
          BALL_SP[slot] = nsp;
          BALL_DIST[slot] = depth;
          next.push((ncp * 40320 + nep) * 24 + nsp);
        }
      }
    }
    total += next.length;
    BALL_DEPTH = depth;
    frontier = next;
    if (next.length === 0) break;
  }
})();

const h1 = (tw, fl, sl) => Math.max(
  PRUNE_TWIST_SLICE[tw * 495 + sl],
  PRUNE_FLIP_SLICE[fl * 495 + sl],
  PRUNE_TWIST_FLIP[tw * 2048 + fl],
);

// Exact phase-1 distance ball around the G1 coordinate (complete BFS levels
// up to a predictive cap). Probed once per search node at entry, where the
// exact distance prunes whole subtrees; children use the cheap projections.
const B1_BITS = 22;
const B1_SIZE = 1 << B1_BITS;
const B1_MASK = B1_SIZE - 1;
const B1_KEYS = new Uint32Array(B1_SIZE); // key+1 (key < 2^31), 0 = empty
const B1_DIST = new Uint8Array(B1_SIZE);
let B1_DEPTH = 0;
function ball1Slot(tw, fl, sl, key) {
  let h = (Math.imul(tw * 2048 + fl, 2654435761) ^ Math.imul(sl + 1, 40503)) & B1_MASK;
  const stored = key + 1;
  while (B1_KEYS[h] !== 0 && B1_KEYS[h] !== stored) h = (h + 1) & B1_MASK;
  return h;
}
(function buildBall1() {
  let frontier = [0];
  B1_KEYS[ball1Slot(0, 0, 0, 0)] = 1;
  B1_DIST[ball1Slot(0, 0, 0, 0)] = 0;
  let total = 1;
  for (let depth = 1; depth <= 8; depth++) {
    if (total + frontier.length * 6 > 3000000) break;
    const next = [];
    for (const key of frontier) {
      const sl = key % 495;
      const tmp = (key - sl) / 495;
      const fl = tmp % 2048;
      const tw = (tmp - fl) / 2048;
      for (let m = 0; m < 18; m++) {
        const ntw = TWIST_MOVE[tw * 18 + m];
        const nfl = FLIP_MOVE[fl * 18 + m];
        const nsl = SLICE_MOVE[sl * 18 + m];
        const nkey = (ntw * 2048 + nfl) * 495 + nsl;
        const slot = ball1Slot(ntw, nfl, nsl, nkey);
        if (B1_KEYS[slot] === 0) {
          B1_KEYS[slot] = nkey + 1;
          B1_DIST[slot] = depth;
          next.push(nkey);
        }
      }
    }
    total += next.length;
    B1_DEPTH = depth;
    frontier = next;
    if (next.length === 0) break;
  }
})();
function h1Exact(tw, fl, sl, proj) {
  if (proj > B1_DEPTH) return proj;
  const key = (tw * 2048 + fl) * 495 + sl;
  const slot = ball1Slot(tw, fl, sl, key);
  return B1_KEYS[slot] === key + 1 ? B1_DIST[slot] : B1_DEPTH + 1;
}
function h2proj(cp, ep, sp) {
  const a = PRUNE_CORNER_SP[cp * 24 + sp];
  const b = PRUNE_UDEDGE_SP[ep * 24 + sp];
  return a > b ? a : b;
}

// Exact distance ball in the (corner, UD-edge) projection of phase 2: BFS
// levels in projected space. The projected distance captures the corner /
// edge interaction the slice-perm projections miss, so it sits much closer
// to the true phase-2 distance. Probed once per node at entry.
const B3_BITS = 22;
const B3_SIZE = 1 << B3_BITS;
const B3_MASK = B3_SIZE - 1;
const B3_KEYS = new Uint32Array(B3_SIZE); // key+1, 0 = empty
const B3_DIST = new Uint8Array(B3_SIZE);
let B3_DEPTH = 0;
function ball3Slot(key) {
  let h = Math.imul(key, 2654435761) & B3_MASK;
  const stored = key + 1;
  while (B3_KEYS[h] !== 0 && B3_KEYS[h] !== stored) h = (h + 1) & B3_MASK;
  return h;
}
(function buildBall3() {
  let frontier = [0]; // packed key cp*40320+ep
  B3_KEYS[ball3Slot(0)] = 1;
  B3_DIST[ball3Slot(0)] = 0;
  let total = 1;
  for (let depth = 1; depth <= 10; depth++) {
    if (total + frontier.length * 5 > 3200000) break;
    const next = [];
    for (const key of frontier) {
      const ep = key % 40320;
      const cp = (key - ep) / 40320;
      for (const m of P2_MOVES) {
        const nkey = CORNER_MOVE[cp * 18 + m] * 40320 + UDEDGE_MOVE[ep * 18 + m];
        const slot = ball3Slot(nkey);
        if (B3_KEYS[slot] === 0) {
          B3_KEYS[slot] = nkey + 1;
          B3_DIST[slot] = depth;
          next.push(nkey);
        }
      }
    }
    total += next.length;
    B3_DEPTH = depth;
    frontier = next;
    if (next.length === 0) break;
  }
})();
// Entry heuristic for phase 2: projections, lifted by the exact balls.
function h2(cp, ep, sp, proj) {
  let h = proj;
  if (h <= B3_DEPTH) {
    const key3 = cp * 40320 + ep;
    const slot3 = ball3Slot(key3);
    if (B3_KEYS[slot3] === key3 + 1) { if (B3_DIST[slot3] > h) h = B3_DIST[slot3]; }
    else if (B3_DEPTH + 1 > h) h = B3_DEPTH + 1;
  }
  if (h <= BALL_DEPTH) {
    const slot = ballSlot(cp, ep, sp);
    if (BALL_KEYS[slot] === cp * 40320 + ep + 1 && BALL_SP[slot] === sp) return BALL_DIST[slot];
    if (BALL_DEPTH + 1 > h) h = BALL_DEPTH + 1;
  }
  return h;
}

// ------------------------------------------------------------------ search
const BUDGET_ERR = { budget: true };
const POOL_ERR = { pool: true };
const PATH1 = new Int8Array(64);
const PATH2 = new Int8Array(64);
const SP4 = new Int8Array(4);
let boundLenGlobal = 100; // incumbent length bounding enumeration pruning
let bestLen = 0;
let bestMoves = null;
let budgetLeft = 0;
let budgetStopAt = 0;
let seenG1 = new Set();
let collectBound = 26; // candidates with d1+lb2-MERGE_ALLOW >= collectBound are skipped
let MERGE_ALLOW = 2;

// Merge adjacent same-face moves (power 0/1/2 = 1/2/3 clockwise quarters).
function simplifyMoves(moves) {
  const out = [];
  for (const m of moves) {
    out.push(m);
    while (out.length >= 2) {
      const b = out[out.length - 1], a = out[out.length - 2];
      if (((a / 3) | 0) !== ((b / 3) | 0)) break;
      const sum = ((a % 3) + 1 + (b % 3) + 1) % 4;
      out.pop(); out.pop();
      if (sum !== 0) out.push(((a / 3) | 0) * 3 + (sum - 1));
    }
  }
  return out;
}

// Phase-2 results cache: many G1 candidates share (cp, ep, sp) and differ
// only in their phase-1 path; the phase-2 solutions are identical, only the
// boundary merge differs. Cache a few solutions per state (distinct first
// moves merge differently) and re-evaluate merges cheaply.
const P2CACHE = new Map();
let collectSols = null;
let collectFirsts = null;

function evaluateMerge(cand, sol) {
  const full = [];
  for (let i = 0; i < cand.d1; i++) full.push(POOL_PATHS[cand.off + i]);
  for (let i = 0; i < sol.length; i++) full.push(sol[i]);
  const simp = simplifyMoves(full);
  if (simp.length < candBestTotal) candBestTotal = simp.length;
  if (simp.length < bestLen) {
    bestLen = simp.length;
    bestMoves = simp;
    return true;
  }
  return false;
}

// Phase-2 DFS at a fixed bound; children ordered by heuristic ascending.
// Child buffers are per-depth so recursion cannot clobber a parent's list.
const CH2 = Array.from({ length: 64 }, () => ({
  m: new Int8Array(10), cp: new Int32Array(10), ep: new Int32Array(10),
  sp: new Int8Array(10), h: new Int8Array(10),
  b: [new Int8Array(10), new Int8Array(10), new Int8Array(10)],
}));
let hunting = false;
let huntLeft = 0;
let nextBound = Infinity; // smallest f that exceeded the current IDA bound
let candLastFace = -1;
let candNodeCap = 60000;
let candNodesUsed = 0;
let candBestTotal = 100;
let curCand = null;
let mergeableFound = false;
const CAND_ERR = { cand: true };
function ballDescent(cp, ep, sp, dd, out) {
  let c = cp, e = ep, s = sp;
  for (let k = dd; k > 0; k--) {
    let advanced = false;
    for (const m of P2_MOVES) {
      const nc = CORNER_MOVE[c * 18 + m];
      const ne = UDEDGE_MOVE[e * 18 + m];
      const ns = SLICEPERM_MOVE[s * 18 + m];
      const slot = ballSlot(nc, ne, ns);
      if (BALL_KEYS[slot] === nc * 40320 + ne + 1 && BALL_SP[slot] === ns && BALL_DIST[slot] === k - 1) {
        out.push(m);
        c = nc; e = ne; s = ns;
        advanced = true;
        break;
      }
    }
    if (!advanced) return false;
  }
  return true;
}
function dfs2(depth, bound, cp, ep, sp, projH, prevFace, prevAxis, d1) {
  if (--budgetLeft <= budgetStopAt) throw BUDGET_ERR;
  if (++candNodesUsed > candNodeCap) throw CAND_ERR;
  if (hunting && --huntLeft < 0) return true;
  const h = h2(cp, ep, sp, projH);
  if (depth + h > bound) {
    if (depth + h < nextBound) nextBound = depth + h;
    return false;
  }
  const slot = ballSlot(cp, ep, sp);
  if (BALL_KEYS[slot] === cp * 40320 + ep + 1 && BALL_SP[slot] === sp) {
    const dd = BALL_DIST[slot];
    if (depth + dd <= bound) {
      const sol = [];
      for (let i = 0; i < depth; i++) sol.push(PATH2[i]);
      if (ballDescent(cp, ep, sp, dd, sol)) {
        const first = sol.length > 0 ? sol[0] : -1;
        const second = sol.length > 1 ? sol[1] : -1;
        const pairKey = (first + 1) * 19 + (second + 1);
        if (!collectFirsts.has(pairKey)) {
          collectFirsts.add(pairKey);
          collectSols.push(sol);
          evaluateMerge(curCand, sol);
          if (first >= 0 && FACE_OF[first] === candLastFace) mergeableFound = true;
        }
        if (collectFirsts.size >= 6) return true;
        if (mergeableFound && collectFirsts.size >= 2) return true;
        if (!hunting) { hunting = true; huntLeft = 3000; }
        return false;
      }
    }
  }
  if (depth === bound) return false;
  const ch = CH2[depth];
  let n = 0;
  const bn = [0, 0, 0];
  for (const m of P2_MOVES) {
    const face = FACE_OF[m], axis = AXIS_OF[m];
    if (face === prevFace) continue;
    if (axis === prevAxis && face < prevFace) continue;
    const ncp = CORNER_MOVE[cp * 18 + m];
    const nep = UDEDGE_MOVE[ep * 18 + m];
    const nsp = SLICEPERM_MOVE[sp * 18 + m];
    const nh = h2proj(ncp, nep, nsp);
    if (depth + 1 + nh > bound) {
      if (depth + 1 + nh < nextBound) nextBound = depth + 1 + nh;
      continue;
    }
    ch.m[n] = m; ch.cp[n] = ncp; ch.ep[n] = nep; ch.sp[n] = nsp; ch.h[n] = nh;
    const g = nh < h ? 0 : nh === h ? 1 : 2;
    ch.b[g][bn[g]++] = n;
    n++;
  }
  for (let g = 0; g < 3; g++) {
    for (let k = 0; k < bn[g]; k++) {
      const i = ch.b[g][k];
      PATH2[depth] = ch.m[i];
      if (dfs2(depth + 1, bound, ch.cp[i], ch.ep[i], ch.sp[i], ch.h[i], FACE_OF[ch.m[i]], AXIS_OF[ch.m[i]], d1)) return true;
    }
  }
  return false;
}

// G1 candidates are collected during the single phase-1 enumeration and
// phase 2 runs on them afterwards in lower-bound order, so the budget goes
// to the most promising states first.
const POOL_MAX = 32768;
const POOL_PATHS = new Int8Array(POOL_MAX * 16);
let pool = [];
let poolPathUsed = 0;
const EP0 = new Int8Array(12);
function collectCandidate(d1, cp) {
  budgetLeft -= 24;
  if (budgetLeft <= budgetStopAt) throw BUDGET_ERR;
  EP.set(EP0);
  for (let i = 0; i < d1; i++) applyEdges(PATH1[i]);
  const ep = permRank(EP, 8, 0);
  for (let i = 0; i < 4; i++) SP4[i] = EP[8 + i] - 8;
  const sp = permRank(SP4, 4, 0);
  const lb2 = h2(cp, ep, sp, h2proj(cp, ep, sp));
  if (d1 + lb2 - MERGE_ALLOW >= collectBound) return;
  const lastMove = d1 > 0 ? PATH1[d1 - 1] + 1 : 0;
  const prevMove = d1 > 1 ? PATH1[d1 - 2] + 1 : 0;
  const key = (((cp * 40320 + ep) * 24 + sp) * 19 + lastMove) * 19 + prevMove;
  if (seenG1.has(key)) return;
  seenG1.add(key);
  const off = poolPathUsed;
  for (let i = 0; i < d1; i++) POOL_PATHS[off + i] = PATH1[i];
  poolPathUsed += 16;
  pool.push({ cp, ep, sp, lb2, d1, off });
  if (pool.length >= POOL_MAX) throw POOL_ERR;
}

// Phase-1 DFS over coordinates; children ordered by heuristic ascending.
// G1 states (h1 == 0) are leaves: phase 2 runs there and the path stops.
const CH1 = Array.from({ length: 64 }, () => ({
  m: new Int8Array(18), tw: new Int16Array(18), fl: new Int16Array(18),
  sl: new Int16Array(18), cp: new Int32Array(18), h: new Int8Array(18),
  o4a: new Int8Array(18), o4b: new Int8Array(18),
  b: [new Int8Array(18), new Int8Array(18), new Int8Array(18)],
}));
// All-move distances for corner perm / UD-edge perm alone: any solution's
// remaining length is at least these, giving a valid total-length bound
// during phase-1 enumeration (merged length >= depth + bound - 2).
function bfsCoordAll(moveTable) {
  const dist = new Int8Array(40320).fill(-1);
  dist[0] = 0;
  let frontier = [0];
  for (let d = 1; frontier.length; d++) {
    const next = [];
    for (const s of frontier) {
      for (let m = 0; m < 18; m++) {
        const ns = moveTable[s * 18 + m];
        if (dist[ns] < 0) { dist[ns] = d; next.push(ns); }
      }
    }
    frontier = next;
  }
  return dist;
}
const CORNER_ALL = bfsCoordAll(CORNER_MOVE);
const UDEDGE_ALL = bfsCoordAll(UDEDGE_MOVE);

function dfs1(depth, limit, tw, fl, sl, cp, ep8, projH, prevFace, prevAxis, o4a, o4b) {
  if (--budgetLeft <= budgetStopAt) throw BUDGET_ERR;
  const h = h1Exact(tw, fl, sl, projH);
  if (depth + h > limit) return;
  if (depth + Math.max(h, PRUNE_CP_O4A[cp * 81 + o4a], PRUNE_CP_O4B[cp * 81 + o4b]) - 2 >= boundLenGlobal) return;
  if (h === 0) { collectCandidate(depth, cp); return; }
  if (depth === limit) return;
  const ch = CH1[depth];
  let n = 0;
  const bn = [0, 0, 0];
  for (let m = 0; m < 18; m++) {
    const face = FACE_OF[m], axis = AXIS_OF[m];
    if (face === prevFace) continue;
    if (axis === prevAxis && face < prevFace) continue;
    const ntw = TWIST_MOVE[tw * 18 + m];
    const nfl = FLIP_MOVE[fl * 18 + m];
    const nsl = SLICE_MOVE[sl * 18 + m];
    const nh = h1(ntw, nfl, nsl);
    if (depth + 1 + nh > limit) continue;
    ch.m[n] = m; ch.tw[n] = ntw; ch.fl[n] = nfl; ch.sl[n] = nsl;
    ch.cp[n] = CORNER_MOVE[cp * 18 + m]; ch.h[n] = nh;
    ch.o4a[n] = o4Next(o4a, O4A.delta[cp * 18 + m]);
    ch.o4b[n] = o4Next(o4b, O4B.delta[cp * 18 + m]);
    const g = nh < h ? 0 : nh === h ? 1 : 2;
    ch.b[g][bn[g]++] = n;
    n++;
  }
  // Visit descending children first (nh < h), then level, then ascending.
  for (let g = 0; g < 3; g++) {
    for (let k = 0; k < bn[g]; k++) {
      const i = ch.b[g][k];
      PATH1[depth] = ch.m[i];
      dfs1(depth + 1, limit, ch.tw[i], ch.fl[i], ch.sl[i], ch.cp[i], UDEDGE_MOVE[ep8 * 18 + ch.m[i]], ch.h[i], FACE_OF[ch.m[i]], AXIS_OF[ch.m[i]], ch.o4a[i], ch.o4b[i]);
    }
  }
}

function runPhase2Pool() {
  pool.sort((a, b) => (a.d1 + a.lb2) - (b.d1 + b.lb2) || a.d1 - b.d1);
  try {
    for (const cand of pool) {
      if (bestLen <= 14) break;
      if (cand.d1 + cand.lb2 - MERGE_ALLOW >= bestLen) continue;
      // Phase-2 length that could still improve: bestLen-d1, plus one extra
      // because a boundary merge can save a move.
      const need = Math.min(bestLen - cand.d1 + MERGE_ALLOW - 1, 26);
      const key = (cand.cp * 40320 + cand.ep) * 24 + cand.sp;
      const cached = P2CACHE.get(key);
      if (cached && cached.bound >= need) {
        for (const sol of cached.sols) evaluateMerge(cand, sol);
        continue;
      }
      collectSols = cached ? cached.sols.slice() : [];
      collectFirsts = new Set(collectSols.map((s) => ((s.length ? s[0] : -1) + 1) * 19 + ((s.length > 1 ? s[1] : -1) + 1)));
      candLastFace = cand.d1 > 0 ? FACE_OF[POOL_PATHS[cand.off + cand.d1 - 1]] : -1;
      candNodesUsed = 0;
      curCand = cand;
      candBestTotal = bestLen;
      for (const sol of collectSols) evaluateMerge(cand, sol);
      let provenBound = cand.lb2 - 1;
      try {
        for (let d2 = cand.lb2; d2 <= need;) {
          hunting = false;
          mergeableFound = collectSols.some((s) => s.length > 0 && FACE_OF[s[0]] === candLastFace);
          nextBound = Infinity;
          dfs2(0, d2, cand.cp, cand.ep, cand.sp, cand.lb2, -1, -1, cand.d1);
          provenBound = d2;
          if (bestLen <= cand.d1 + cand.lb2 - MERGE_ALLOW) break;
          if (d2 + 1 - MERGE_ALLOW >= candBestTotal) break;
          d2 = nextBound === Infinity ? d2 + 1 : Math.max(d2 + 1, nextBound);
        }
      } catch (e) {
        if (e !== CAND_ERR) throw e;
      }
      P2CACHE.set(key, { bound: provenBound, sols: collectSols });
    }
  } catch (e) {
    if (e !== BUDGET_ERR) throw e;
  }
}

// Search one axis: enumerate every G1 state once (phase-1 depth at most
// `limit`), then run phase 2 on the candidates in lower-bound order with a
// bound that tightens as the best length drops.
function searchAxis(state, nodeBudget, boundLen, limit) {
  bestLen = boundLen;
  boundLenGlobal = boundLen;
  bestMoves = null;
  P2CACHE.clear();
  budgetLeft = nodeBudget;
  budgetStopAt = 0;
  seenG1 = new Set();
  pool = [];
  poolPathUsed = 0;
  collectBound = boundLen >= 100 ? 26 : boundLen;
  EP0.set(state.ep);
  const tw0 = twistOf(state.co), fl0 = flipOf(state.eo), sl0 = sliceOf(state.ep);
  const cp0 = permRank(state.cp, 8, 0);
  try {
    // Enumeration is capped so phase 2 always keeps the rest of the budget;
    // the phase-1 tree at limit 12 stays well under the cap.
    const enumCap = Math.min(1400000, Math.floor(nodeBudget * 0.55));
    budgetStopAt = nodeBudget - enumCap;
    dfs1(0, limit, tw0, fl0, sl0, cp0, permRank(state.ep, 8, 0), h1(tw0, fl0, sl0), -1, -1, o4Of(state.cp, state.co, 0), o4Of(state.cp, state.co, 4));
  } catch (e) {
    if (e !== BUDGET_ERR && e !== POOL_ERR) throw e;
  }
  budgetStopAt = 0;
  try { runPhase2Pool(); } catch (e) { if (e !== BUDGET_ERR) throw e; }
  return { moves: bestMoves, len: bestLen, used: nodeBudget - Math.max(0, budgetLeft) };
}


// ---- deep search: exact-depth phase-1 enumeration to depth 13-14 ----
const CH1M = new Int8Array(64 * 18);
const CH1TW = new Int16Array(64 * 18);
const CH1FL = new Int16Array(64 * 18);
const CH1SL = new Int16Array(64 * 18);
const CH1CP = new Int32Array(64 * 18);
const CH1LB = new Int8Array(64 * 18);
const CH1NH = new Int8Array(64 * 18);
const CH1O4A = new Int8Array(64 * 18);
const CH1O4B = new Int8Array(64 * 18);
const BKT = new Int8Array(64 * 16 * 18);
let Tglobal = 100;
function dfsDeep(depth, d1Target, tw, fl, sl, cp, projH, prevFace, prevAxis, o4a, o4b) {
  if (--budgetLeft <= budgetStopAt) throw BUDGET_ERR;
  const h = h1Exact(tw, fl, sl, projH);
  if (depth + h > d1Target) return;
  if (depth === d1Target) { if (h === 0) collectCandidate(depth, cp); return; }
  const base = depth * 18;
  const twB = tw * 18, flB = fl * 18, slB = sl * 18, cpB = cp * 18;
  const rem = d1Target - depth - 1;
  const tLim = Tglobal - depth - 1;
  let n = 0;
  for (let m = 0; m < 18; m++) {
    const face = FACE_OF[m], axis = AXIS_OF[m];
    if (face === prevFace) continue;
    if (axis === prevAxis && face < prevFace) continue;
    const ntw = TWIST_MOVE[twB + m];
    const nsl = SLICE_MOVE[slB + m];
    let nh = PRUNE_TWIST_SLICE[ntw * 495 + nsl];
    if (nh > rem) continue;
    const nfl = FLIP_MOVE[flB + m];
    const fs = PRUNE_FLIP_SLICE[nfl * 495 + nsl];
    if (fs > nh) nh = fs;
    if (nh > rem) continue;
    const tf = PRUNE_TWIST_FLIP[ntw * 2048 + nfl];
    if (tf > nh) nh = tf;
    if (nh > rem) continue;
    if (nh <= B1_DEPTH) {
      const bkey = (ntw * 2048 + nfl) * 495 + nsl;
      const bslot = ball1Slot(ntw, nfl, nsl, bkey);
      const ex = B1_KEYS[bslot] === bkey + 1 ? B1_DIST[bslot] : B1_DEPTH + 1;
      if (ex > rem) continue;
      if (ex > nh) nh = ex;
    }
    const ncp = CORNER_MOVE[cpB + m];
    const no4a = o4Next(o4a, O4A.delta[cpB + m]);
    const no4b = o4Next(o4b, O4B.delta[cpB + m]);
    let nlb = PRUNE_CP_O4A[ncp * 81 + no4a];
    const lbB = PRUNE_CP_O4B[ncp * 81 + no4b];
    if (lbB > nlb) nlb = lbB;
    if (nh > nlb) nlb = nh;
    if (nlb > tLim) continue;
    CH1M[base + n] = m; CH1TW[base + n] = ntw; CH1FL[base + n] = nfl;
    CH1SL[base + n] = nsl; CH1CP[base + n] = ncp; CH1LB[base + n] = nlb; CH1NH[base + n] = nh;
    CH1O4A[base + n] = no4a; CH1O4B[base + n] = no4b;
    n++;
  }
  const bn = new Int8Array(16);
  const bktBase = depth * 288;
  for (let i = 0; i < n; i++) {
    const lb = CH1LB[base + i] > 15 ? 15 : CH1LB[base + i];
    BKT[bktBase + lb * 18 + bn[lb]++] = i;
  }
  for (let lb = 0; lb < 16; lb++) {
    for (let k = 0; k < bn[lb]; k++) {
      const i = BKT[bktBase + lb * 18 + k];
      PATH1[depth] = CH1M[base + i];
      dfsDeep(depth + 1, d1Target, CH1TW[base + i], CH1FL[base + i], CH1SL[base + i], CH1CP[base + i], CH1NH[base + i], FACE_OF[CH1M[base + i]], AXIS_OF[CH1M[base + i]], CH1O4A[base + i], CH1O4B[base + i]);
    }
  }
}
function searchDeep(state, nodeBudget, boundLen) {
  MERGE_ALLOW = 4;
  candNodeCap = 40000;
  bestLen = boundLen;
  boundLenGlobal = boundLen;
  bestMoves = null;
  P2CACHE.clear();
  budgetLeft = nodeBudget;
  budgetStopAt = 0;
  seenG1 = new Set();
  pool = [];
  poolPathUsed = 0;
  EP0.set(state.ep);
  const tw0 = twistOf(state.co), fl0 = flipOf(state.eo), sl0 = sliceOf(state.ep);
  const cp0 = permRank(state.cp, 8, 0);
  const hRoot = h1(tw0, fl0, sl0);
  const o4a0 = o4Of(state.cp, state.co, 0), o4b0 = o4Of(state.cp, state.co, 4);
  for (const d1 of [13, 14]) {
    if (d1 - MERGE_ALLOW >= bestLen) break;
    if (budgetLeft <= 0) break;
    Tglobal = bestLen - 1;
    collectBound = bestLen;
    const enumBudget = d1 === 13 ? Math.floor(nodeBudget * 0.62) : Math.floor(budgetLeft * 0.55);
    let enumUsed = 0;
    for (let m0 = 0; m0 < 18; m0++) {
      if (enumUsed >= enumBudget || budgetLeft <= 0) break;
      const fair = Math.floor((enumBudget - enumUsed) / (18 - m0));
      budgetStopAt = budgetLeft - fair;
      const beforeSlice = nodeBudget - budgetLeft;
      const ntw = TWIST_MOVE[tw0 * 18 + m0];
      const nfl = FLIP_MOVE[fl0 * 18 + m0];
      const nsl = SLICE_MOVE[sl0 * 18 + m0];
      const ncp = CORNER_MOVE[cp0 * 18 + m0];
      const nh = h1(ntw, nfl, nsl);
      if (1 + nh <= d1) {
        PATH1[0] = m0;
        try {
          dfsDeep(1, d1, ntw, nfl, nsl, ncp, nh, FACE_OF[m0], AXIS_OF[m0], o4Next(o4a0, O4A.delta[cp0 * 18 + m0]), o4Next(o4b0, O4B.delta[cp0 * 18 + m0]));
        } catch (e) {
          if (e !== BUDGET_ERR && e !== POOL_ERR) throw e;
        }
      }
      enumUsed += (nodeBudget - budgetLeft) - beforeSlice;
    }
    budgetStopAt = d1 === 13 ? Math.floor(budgetLeft * 0.2) : 0;
    try { runPhase2Pool(); } catch (e) { if (e !== BUDGET_ERR) throw e; }
    budgetStopAt = 0;
    pool = [];
    poolPathUsed = 0;
  }
  return { moves: bestMoves, len: bestLen, used: nodeBudget - Math.max(0, budgetLeft) };
}

// Whole-cube rotations bringing the RL and FB axes onto UD.
// Axis 1: rotate about z by +90 (R axis becomes UD). Axis 2: about x by -90.
const AXIS_ROT = [null, { axis: 2, turns: 1 }, { axis: 0, turns: 3 }];
function rotateFacelets(fl, rot) {
  const out = new Int8Array(54);
  for (let s = 0; s < 54; s++) {
    const p2 = rotTurns(SLOT_POS[s], rot.axis, rot.turns);
    const n2 = rotTurns(SLOT_NORM[s], rot.axis, rot.turns);
    out[slotAt(p2, n2)] = fl[s];
  }
  return out;
}
// Rotate the cube and relabel colours so the centres are standard again:
// the rotated state is the same physical cube seen from another axis, and
// a solution for it maps back move by move (axisFaceMap).
function rotateState(state, rot) {
  const fl = rotateFacelets(cubieToFacelets(state), rot);
  const relabel = NORM.map((n) => faceOfNormal(rotTurns(n, rot.axis, rot.turns)));
  for (let i = 0; i < 54; i++) fl[i] = relabel[fl[i]];
  return faceletsToCubie(fl);
}
// A move on the rotated cube turns the original face whose normal is the
// inverse-rotated face normal; the power is unchanged.
function axisFaceMap(rot) {
  const map = [];
  for (let f = 0; f < 6; f++) map.push(faceOfNormal(rotTurns(NORM[f], rot.axis, -rot.turns)));
  return map;
}

// Search one axis of one cube against the incumbent; returns the improved
// original-frame solution or null. `onImprove` fires with each better find.
function searchCubeAxis(state, axis, budget, incumbent, onImprove) {
  const globalLen = incumbent ? incumbent.length : 100;
  if (globalLen <= 16) return null;
  const rot = AXIS_ROT[axis];
  const axisState = rot ? rotateState(state, rot) : state;
  const res = searchAxis(axisState, budget, globalLen, 12);
  if (!res.moves) return null;
  let mapped = res.moves;
  if (rot) {
    const map = axisFaceMap(rot);
    mapped = simplifyMoves(res.moves.map((m) => map[(m / 3) | 0] * 3 + (m % 3)));
  }
  if (mapped.length < globalLen) {
    if (onImprove) onImprove(mapped);
    return mapped;
  }
  return null;
}

// Guaranteed-feasible fallback with a generous node cap.
function firstSolution(state) {
  return searchAxis(state, 8000000, 100, 12).moves;
}

// -------------------------------------------------------------------- main
const AXIS_BUDGETS = [1900000, 1500000, 1500000]; // per cube, axes 0/1/2

const moveToken = (m) => FACES[(m / 3) | 0] + (m % 3 === 0 ? '' : m % 3 === 1 ? '2' : "'");

function writeSolution(outDir, id, moves) {
  const dir = join(outDir, id);
  mkdirSync(dir, { recursive: true });
  try { chmodSync(dir, 0o755); } catch { /* keep going */ }
  const file = join(dir, 'solution.txt');
  writeFileSync(file, moves ? moves.map(moveToken).join(' ') + '\n' : '\n');
  try { chmodSync(file, 0o644); } catch { /* keep going */ }
}

function main() {
  const inDir = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const outDir = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  const ids = readdirSync(inDir).sort();
  const cubes = [];
  for (const id of ids) {
    let state = null;
    try {
      state = parseFacelets(readFileSync(join(inDir, id, 'cube.txt'), 'utf8'));
    } catch { state = null; }
    cubes.push({ id, state, best: null });
    if (!state) writeSolution(outDir, id, null);
  }
  const solved = (st) => st.cp.every((v, i) => v === i) && st.co.every((v) => v === 0)
    && st.ep.every((v, i) => v === i) && st.eo.every((v) => v === 0);

  // Round A: axes 0 and 1 for every cube; write each answer as it lands so
  // a timeout can never leave a cube unanswered.
  for (const c of cubes) {
    if (!c.state) continue;
    if (solved(c.state)) { c.best = []; writeSolution(outDir, c.id, []); continue; }
    const put = (moves) => { c.best = moves; writeSolution(outDir, c.id, moves); };
    searchCubeAxis(c.state, 0, AXIS_BUDGETS[0], null, put);
    if (!c.best) c.best = firstSolution(c.state);
    if (c.best) writeSolution(outDir, c.id, c.best);
    searchCubeAxis(c.state, 1, AXIS_BUDGETS[1], c.best, put);
  }

  // Round B: axis 2 for cubes still at 19+ moves, worst first.
  const order = cubes
    .filter((c) => c.state && c.best && c.best.length >= 19)
    .sort((a, b) => b.best.length - a.best.length);
  for (const c of order) {
    const put = (moves) => { c.best = moves; writeSolution(outDir, c.id, moves); };
    searchCubeAxis(c.state, 2, AXIS_BUDGETS[2], c.best, put);
  }

  // Round D: deep phase-1 (depth 13-14) for cubes still at 19+ moves.
  // v3: larger deep budgets, and a third-axis deep pass for cubes the
  // first two axes could not pull below 19.
  for (const c of order) {
    if (!c.best || c.best.length < 19) continue;
    const put = (moves) => { c.best = moves; writeSolution(outDir, c.id, moves); };
    for (let axis = 0; axis < 3; axis++) {
      if (c.best.length < 19) break;
      const budget = c.best.length >= 20
        ? (axis === 0 ? 2000000 : axis === 1 ? 1700000 : 1400000)
        : (axis === 2 ? 900000 : 1250000);
      const rot = AXIS_ROT[axis];
      const axisState = rot ? rotateState(c.state, rot) : c.state;
      const res = searchDeep(axisState, budget, c.best.length);
      if (res.moves) {
        let mapped = res.moves;
        if (rot) {
          const map = axisFaceMap(rot);
          mapped = simplifyMoves(res.moves.map((m) => map[(m / 3) | 0] * 3 + (m % 3)));
        }
        if (mapped.length < c.best.length) put(mapped);
      }
    }
  }
}

main();
