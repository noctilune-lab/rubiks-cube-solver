// Cube model, derived from 3D geometry. Faces U R F D L B (indices 0..5); facelet strings in Kociemba order.
// A cubie state is {cp, co, ep, eo}: cp[loc] = corner cubie at location loc, co[loc] its twist (0..2),
// ep[loc] = edge cubie at loc, eo[loc] its flip. Edge locations 0..7 are the U/D-layer edges, 8..11 the slice.

export const FACE_N = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
const faceOf = (n) => FACE_N.findIndex((f) => f[0] === n[0] && f[1] === n[1] && f[2] === n[2]);
const facePos = (f, r, c) => [
  [c - 1, 1, r - 1], [1, 1 - r, 1 - c], [c - 1, 1 - r, 1],
  [c - 1, -1, 1 - r], [-1, 1 - r, c - 1], [1 - c, 1 - r, -1],
][f];
const key = (p, n) => p.join(',') + '|' + n.join(',');
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const det = (a, b, c) => dot(cross(a, b), c);

export const FPOS = [];
export const FNORM = [];
const FIDX = new Map();
for (let f = 0; f < 6; f++) for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
  const i = f * 9 + r * 3 + c;
  FPOS[i] = facePos(f, r, c);
  FNORM[i] = FACE_N[f];
  FIDX.set(key(FPOS[i], FACE_N[f]), i);
}

// Rotation of a vector by -90 degrees about unit axis n (a clockwise quarter turn seen from outside).
const rotCW = (n, v) => {
  const c = cross(n, v), d = dot(n, v);
  return [n[0] * d - c[0], n[1] * d - c[1], n[2] * d - c[2]];
};
// src[i]: new[i] = old[src[i]]
function quarterSrc(g) {
  const n = FACE_N[g];
  const src = [];
  for (let i = 0; i < 54; i++) src[i] = i;
  for (let i = 0; i < 54; i++) {
    if (dot(FPOS[i], n) !== 1) continue;
    const j = FIDX.get(key(rotCW(n, FPOS[i]), rotCW(n, FNORM[i])));
    src[j] = i;
  }
  return src;
}
export const MOVE_SRC = []; // 18 moves: id = 3*face + (power-1): X, X2, X'
for (let g = 0; g < 6; g++) {
  const q = quarterSrc(g);
  const q2 = q.map((s) => q[s]);
  const q3 = q.map((s) => q2[s]);
  MOVE_SRC.push(q, q2, q3);
}
export const moveName = (m) => 'URFDLB'[(m / 3) | 0] + ['', '2', "'"][m % 3];
export const moveFace = (m) => (m / 3) | 0;
export const invMove = (m) => 3 * ((m / 3) | 0) + [2, 1, 0][m % 3];

// Cubie locations
const CORNER_POS = [[1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1], [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1]];
const EDGE_POS = [[1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1], [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1],
  [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1]];
const CSLOT = CORNER_POS.map((p) => {
  const ny = [0, p[1], 0], nx = [p[0], 0, 0], nz = [0, 0, p[2]];
  const ns = det(ny, nx, nz) > 0 ? [ny, nx, nz] : [ny, nz, nx];
  return ns.map((n) => FIDX.get(key(p, n)));
});
const ESLOT = EDGE_POS.map((p) => {
  const ns = [];
  for (let a = 0; a < 3; a++) if (p[a] !== 0) { const n = [0, 0, 0]; n[a] = p[a]; ns.push(n); }
  // slot 0: the y-normal facelet for U/D-layer edges, the z-normal one for slice edges
  if (p[1] !== 0) ns.sort((u, v) => Math.abs(v[1]) - Math.abs(u[1]));
  else ns.reverse();
  return ns.map((n) => FIDX.get(key(p, n)));
});
const home = (i) => (i / 9) | 0; // colour of facelet i in the solved cube
const cornerOfSet = new Map(CSLOT.map((s, c) => [s.map(home).sort().join(), c]));
const edgeOfSet = new Map(ESLOT.map((s, c) => [s.map(home).sort().join(), c]));

export function solvedState() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: new Array(8).fill(0), ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: new Array(12).fill(0) };
}

/** colours: array of 54 face indices. Returns a cubie state, or null if the facelets name no cubie set. */
export function fromColours(col) {
  const s = { cp: [], co: [], ep: [], eo: [] };
  for (let l = 0; l < 8; l++) {
    const c = CSLOT[l].map((i) => col[i]);
    const id = cornerOfSet.get([...c].sort().join());
    const o = c.findIndex((x) => x === 0 || x === 3);
    if (id === undefined || o < 0) return null;
    s.cp[l] = id; s.co[l] = o;
  }
  for (let l = 0; l < 12; l++) {
    const c = ESLOT[l].map((i) => col[i]);
    const id = edgeOfSet.get([...c].sort().join());
    if (id === undefined) return null;
    s.ep[l] = id;
    s.eo[l] = c[0] === home(ESLOT[id][0]) ? 0 : 1;
  }
  return s;
}
export function fromFacelets(str) {
  if (str.length !== 54) return null;
  const col = [...str].map((ch) => 'URFDLB'.indexOf(ch));
  if (col.includes(-1)) return null;
  return fromColours(col);
}
export function toColours(s) {
  const col = new Array(54);
  for (let g = 0; g < 6; g++) col[g * 9 + 4] = g;
  for (let l = 0; l < 8; l++) for (let k = 0; k < 3; k++) col[CSLOT[l][k]] = home(CSLOT[s.cp[l]][(k - s.co[l] + 3) % 3]);
  for (let l = 0; l < 12; l++) for (let k = 0; k < 2; k++) col[ESLOT[l][k]] = home(ESLOT[s.ep[l]][k ^ s.eo[l]]);
  return col;
}
export const toFacelets = (s) => toColours(s).map((c) => 'URFDLB'[c]).join('');

// Cubie-level moves, extracted from the facelet-level moves on the solved cube.
export const MOVES = MOVE_SRC.map((src) => {
  const solved = toColours(solvedState());
  return fromColours(src.map((i) => solved[i]));
});

/** The state after move m: location l takes the cubie from location mv.cp[l], plus the move's twist. */
export function applyMove(s, m) {
  const mv = MOVES[m];
  const r = { cp: [], co: [], ep: [], eo: [] };
  for (let l = 0; l < 8; l++) { const f = mv.cp[l]; r.cp[l] = s.cp[f]; r.co[l] = (s.co[f] + mv.co[l]) % 3; }
  for (let l = 0; l < 12; l++) { const f = mv.ep[l]; r.ep[l] = s.ep[f]; r.eo[l] = s.eo[f] ^ mv.eo[l]; }
  return r;
}
export function inverseState(s) {
  const r = solvedState();
  for (let l = 0; l < 8; l++) { r.cp[s.cp[l]] = l; r.co[s.cp[l]] = (3 - s.co[l]) % 3; }
  for (let l = 0; l < 12; l++) { r.ep[s.ep[l]] = l; r.eo[s.ep[l]] = s.eo[l]; }
  return r;
}
export const isSolved = (s) =>
  s.cp.every((v, i) => v === i && s.co[i] === 0) && s.ep.every((v, i) => v === i && s.eo[i] === 0);

// Whole-cube rotation rho: (x,y,z) -> (y,z,x). Face permutation and the facelet relabelling it induces.
const RHO = (v) => [v[1], v[2], v[0]];
export const FACE_RHO = FACE_N.map((n) => faceOf(RHO(n)));
/** Facelet colours of the cube turned by rho (colours relabelled so centres stay put). */
export function rotateColours(col) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[FIDX.get(key(RHO(FPOS[i]), RHO(FNORM[i])))] = FACE_RHO[col[i]];
  return out;
}
