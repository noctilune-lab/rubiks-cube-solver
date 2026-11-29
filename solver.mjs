// Two-phase solver (original implementation). Phase 1: orientation of corners/edges + UD-slice edges into
// slice (group <U,D,R2,L2,F2,B2>); phase 2: solve inside that group. Tables are built at start-up by BFS.
// The search is bounded by node counts only (deterministic) and keeps the shortest solution found, over six
// variants of the cube (3 axis orientations x {cube, inverse cube}).
import { MOVES, solvedState, applyMove, inverseState, toColours, fromColours, rotateColours, FACE_RHO, invMove, moveFace } from './model.mjs';

// ---------- coordinates ----------
const fact = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
function rankPerm(a, n) {
  let r = 0;
  for (let i = 0; i < n - 1; i++) { let c = 0; for (let j = i + 1; j < n; j++) if (a[j] < a[i]) c++; r += c * fact[n - 1 - i]; }
  return r;
}
function unrankPerm(r, n, out) {
  const used = [];
  for (let i = 0; i < n; i++) {
    const f = fact[n - 1 - i]; let c = (r / f) | 0; r -= c * f;
    for (let v = 0; v < n; v++) { if (used[v]) continue; if (c === 0) { out[i] = v; used[v] = true; break; } c--; }
  }
  return out;
}
const CNK = []; for (let n = 0; n <= 12; n++) { CNK[n] = []; for (let k = 0; k <= 4; k++) CNK[n][k] = k === 0 ? 1 : n === 0 ? 0 : CNK[n - 1][k - 1] + CNK[n - 1][k]; }
function rankSlice(ep) { // ep: array of 12 cubies; set of locations holding slice cubies (>=8)
  let r = 0, k = 1;
  for (let l = 0; l < 12; l++) if (ep[l] >= 8) { r += CNK[l][k]; k++; }
  return r;
}
const SLICE_SETS = [];
for (let r = 0; r < 495; r++) { // decode
  const locs = []; let k = 4, rr = r;
  for (let n = 11; n >= 0 && k > 0; n--) if (CNK[n][k] <= rr) { rr -= CNK[n][k]; locs.push(n); k--; }
  SLICE_SETS[r] = locs;
}
const twistOf = (co) => { let t = 0; for (let i = 0; i < 7; i++) t = t * 3 + co[i]; return t; };
const flipOf = (eo) => { let t = 0; for (let i = 0; i < 11; i++) t = t * 2 + eo[i]; return t; };

const NM = 18;
const P2MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];
const P2FACE = P2MOVES.map((m) => (m / 3) | 0);
const G1 = new Uint8Array(18); for (const m of P2MOVES) G1[m] = 1;

// allowed[last*18+m]: face rule (no same face, opposite faces ordered). last = 6 means none.
const allowed = new Uint8Array(7 * 18);
for (let last = 0; last < 7; last++) for (let m = 0; m < 18; m++) {
  const f = (m / 3) | 0; let ok = 1;
  if (last < 6) { if (f === last) ok = 0; if (f % 3 === last % 3 && f < last) ok = 0; }
  allowed[last * 18 + m] = ok;
}
const allowed2 = new Uint8Array(7 * 10);
for (let last = 0; last < 7; last++) for (let j = 0; j < 10; j++) {
  const f = P2FACE[j]; let ok = 1;
  if (last < 6) { if (f === last) ok = 0; if (f % 3 === last % 3 && f < last) ok = 0; }
  allowed2[last * 10 + j] = ok;
}

function bfs(size, moves, nmoves, start, next) { // next: Int32/Uint16 table [state*nmoves+j] -> state
  const d = new Uint8Array(size).fill(255);
  d[start] = 0; let depth = 0, n = 1;
  while (n > 0) {
    n = 0;
    for (let s = 0; s < size; s++) if (d[s] === depth) {
      for (let j = 0; j < nmoves; j++) { const t = next(s, j); if (d[t] === 255) { d[t] = depth + 1; n++; } }
    }
    depth++;
  }
  return d;
}

let T = null;
function tables() {
  if (T) return T;
  const twM = new Uint16Array(2187 * 18), flM = new Uint16Array(2048 * 18), slM = new Uint16Array(495 * 18);
  const co = new Array(8), eo = new Array(12), ep = new Array(12);
  for (let m = 0; m < 18; m++) {
    const mv = MOVES[m];
    for (let t = 0; t < 2187; t++) {
      let x = t, sum = 0;
      for (let i = 6; i >= 0; i--) { co[i] = x % 3; x = (x / 3) | 0; sum += co[i]; }
      co[7] = (3 - sum % 3) % 3;
      const nc = []; for (let l = 0; l < 8; l++) nc[l] = (co[mv.cp[l]] + mv.co[l]) % 3;
      twM[t * 18 + m] = twistOf(nc);
    }
    for (let f = 0; f < 2048; f++) {
      let x = f, sum = 0;
      for (let i = 10; i >= 0; i--) { eo[i] = x & 1; x >>= 1; sum += eo[i]; }
      eo[11] = sum & 1;
      const ne = []; for (let l = 0; l < 12; l++) ne[l] = eo[mv.ep[l]] ^ mv.eo[l];
      flM[f * 18 + m] = flipOf(ne);
    }
    for (let s = 0; s < 495; s++) {
      ep.fill(0); for (const l of SLICE_SETS[s]) ep[l] = 8;
      const ne = []; for (let l = 0; l < 12; l++) ne[l] = ep[mv.ep[l]];
      slM[s * 18 + m] = rankSlice(ne);
    }
  }
  const solvedSlice = rankSlice(solvedState().ep);
  const p1a = bfs(2187 * 495, null, 18, 0 * 495 + solvedSlice, (s, j) => twM[((s / 495) | 0) * 18 + j] * 495 + slM[(s % 495) * 18 + j]);
  const p1b = bfs(2048 * 495, null, 18, 0 * 495 + solvedSlice, (s, j) => flM[((s / 495) | 0) * 18 + j] * 495 + slM[(s % 495) * 18 + j]);
  // phase 2
  const cpM = new Uint16Array(40320 * 10), epM = new Uint16Array(40320 * 10), spM = new Uint8Array(24 * 10);
  const a = new Array(8), b = new Array(8);
  for (let j = 0; j < 10; j++) {
    const mv = MOVES[P2MOVES[j]];
    for (let r = 0; r < 40320; r++) {
      unrankPerm(r, 8, a);
      for (let l = 0; l < 8; l++) b[l] = a[mv.cp[l]];
      cpM[r * 10 + j] = rankPerm(b, 8);
      for (let l = 0; l < 8; l++) b[l] = a[mv.ep[l]];
      epM[r * 10 + j] = rankPerm(b, 8);
    }
    for (let r = 0; r < 24; r++) {
      unrankPerm(r, 4, a);
      for (let l = 0; l < 4; l++) b[l] = a[mv.ep[8 + l] - 8];
      spM[r * 10 + j] = rankPerm(b, 4);
    }
  }
  const p2a = bfs(40320 * 24, null, 10, 0, (s, j) => cpM[((s / 24) | 0) * 10 + j] * 24 + spM[(s % 24) * 10 + j]);
  const p2b = bfs(40320 * 24, null, 10, 0, (s, j) => epM[((s / 24) | 0) * 10 + j] * 24 + spM[(s % 24) * 10 + j]);
  T = { twM, flM, slM, p1a, p1b, cpM, epM, spM, p2a, p2b };
  return T;
}
export const buildTables = tables;

// ---------- search ----------
/** Search one cubie state. Returns {moves, nodes} with moves a list of move ids (or null if none < bound found). */
function searchState(st, nodeBudget, bound, mustFind) {
  const { twM, flM, slM, p1a, p1b, cpM, epM, spM, p2a, p2b } = tables();
  let best = null, L = bound; // look for solutions of length < L
  let nodes = 0, abort = false;
  const path = new Int8Array(40);
  let d1 = 0;
  const t0 = twistOf(st.co), f0 = flipOf(st.eo);
  const s0 = rankSlice(st.ep);
  const path2 = new Int8Array(40);

  function phase2() {
    // replay phase-1 path on the cubie state
    let s = st;
    for (let i = 0; i < d1; i++) s = applyMove(s, path[i]);
    const c0 = rankPerm(s.cp, 8), e0 = rankPerm(s.ep.slice(0, 8), 8);
    const sp = rankPerm([s.ep[8] - 8, s.ep[9] - 8, s.ep[10] - 8, s.ep[11] - 8], 4);
    const limit = L - 1 - d1;
    const h0 = Math.max(p2a[c0 * 24 + sp], p2b[e0 * 24 + sp]);
    if (h0 > limit) return;
    const last = moveFace(path[d1 - 1]);
    for (let lim = h0; lim <= limit; lim++) {
      if (p2(c0, e0, sp, lim, last, 0)) {
        const sol = [];
        for (let i = 0; i < d1; i++) sol.push(path[i]);
        for (let i = 0; i < lim; i++) sol.push(P2MOVES[path2[i]]);
        best = sol; L = sol.length;
        return;
      }
    }
  }
  function p2(c, e, sp, rem, last, depth) {
    nodes++;
    if (rem === 0) return c === 0 && e === 0 && sp === 0;
    const base = last * 10;
    for (let j = 0; j < 10; j++) {
      if (!allowed2[base + j]) continue;
      const nsp = spM[sp * 10 + j], nc = cpM[c * 10 + j], ne = epM[e * 10 + j];
      if (p2a[nc * 24 + nsp] >= rem || p2b[ne * 24 + nsp] >= rem) continue;
      path2[depth] = j;
      if (p2(nc, ne, nsp, rem - 1, P2FACE[j], depth + 1)) return true;
    }
    return false;
  }
  function p1(t, f, s, rem, last) {
    nodes++;
    if (rem === 0) {
      if (t === 0 && f === 0 && s === SOLVED_SLICE && (d1 === 0 || !G1[path[d1 - 1]])) {
        if (d1 === 0) { best = []; L = 0; return true; }
        phase2();
      }
      return false;
    }
    if (nodes > nodeBudget && (best !== null || !mustFind)) { abort = true; return true; }
    const base = last * 18, depth = d1 - rem;
    for (let m = 0; m < 18; m++) {
      if (!allowed[base + m]) continue;
      const ns = slM[s * 18 + m], nt = twM[t * 18 + m], nf = flM[f * 18 + m];
      const r1 = rem - 1;
      if (p1a[nt * 495 + ns] > r1 || p1b[nf * 495 + ns] > r1) continue;
      path[depth] = m;
      if (p1(nt, nf, ns, r1, (m / 3) | 0)) return true;
    }
    return false;
  }
  const SOLVED_SLICE = rankSlice(solvedState().ep);
  const h = Math.max(p1a[t0 * 495 + s0], p1b[f0 * 495 + s0]);
  for (d1 = h; d1 < L && !abort; d1++) {
    if (p1(t0, f0, s0, d1, 6) && best !== null && L === 0) break;
  }
  return { moves: best, nodes };
}

// ---------- variants ----------
// Variant v: axis rotation a (0..2) and inversion flag. Moves found for the variant cube map back to the original.
const RHO_INV = []; FACE_RHO.forEach((to, f) => { RHO_INV[to] = f; });

function variantState(st, a, inv) {
  let s = inv ? inverseState(st) : st;
  let col = toColours(s);
  for (let i = 0; i < a; i++) col = rotateColours(col);
  return fromColours(col);
}
function mapBack(moves, a, inv) {
  let out = moves.map((m) => {
    let f = (m / 3) | 0;
    for (let i = 0; i < a; i++) f = RHO_INV[f];
    return f * 3 + (m % 3);
  });
  if (inv) out = out.reverse().map(invMove);
  return out;
}

/**
 * Solve a cubie state. perVariantNodes: node budget per variant. Returns a move-id list (shortest found).
 */
export function solveCube(st, perVariantNodes, variants = [[0, 0], [0, 1], [1, 0], [1, 1], [2, 0], [2, 1]]) {
  let best = null, bound = 30, total = 0;
  for (const [a, inv] of variants) {
    const vs = variantState(st, a, inv);
    const r = searchState(vs, perVariantNodes, bound, best === null);
    total += r.nodes;
    if (r.moves !== null) { best = mapBack(r.moves, a, inv); bound = best.length; }
  }
  return { moves: best, nodes: total };
}
