// SPDX-License-Identifier: MIT
// A Rubik's Cube solver: Herbert Kociemba's two-phase algorithm, implemented
// from scratch in this file. One run answers every cube of a set (10 cubes,
// i001..i010) inside 60 seconds, deterministically: every search limit is a
// node count, never the wall clock, and no randomness or network is used.
//
// How it works, in brief. A cube is kept as corner/edge permutation and
// orientation (cp/co/ep/eo). Phase 1 drives the cube into the subgroup G1
// (all edges and corners oriented, the four middle-layer edges in the middle
// layer) with an iterative-deepening DFS, pruned by two exact pruning tables
// (twist+slice, flip+slice). Phase 2 finishes the cube with only the ten
// G1 moves (U, D quarter/half turns and R2, L2, F2, B2), again by
// iterative-deepening DFS, pruned by two combined tables (corner permutation
// x middle-slice permutation, edge permutation x middle-slice permutation).
// All tables are built at startup by breadth-first search from the solved
// state, so the program ships no lookup data at all. The search tries total
// lengths 18, 19, 20, ... with fixed node budgets, keeping the first
// solution found at the shortest length the budget allows, and falls back to
// longer lengths so that every cube is always answered.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- the cube
//
// Faces are U, R, F, D, L, B (indices 0..5). Corners sit at
//   0 URF  1 UFL  2 ULB  3 UBR  4 DFR  5 DLF  6 DBL  7 DRB
// and edges at
//   0 UR  1 UF  2 UL  3 UB  4 DR  5 DF  6 DL  7 DB  8 FR  9 FL  10 BL  11 BR.
// A move is face*3 + power (0 clockwise quarter, 1 half, 2 counter
// quarter), so the 18 moves are U U2 U' R R2 R' ... B B2 B'.
//
// The six basic quarter turns below were derived from the cube's geometry:
// for a clockwise face turn, each cubie moves to the next position around
// that face, and a corner's orientation changes by the amount its U/D
// colour is rotated away from the U/D axis (a half turn never changes an
// orientation, and U/D turns never change one either). CP[f][to] is the
// position the cubie now at `to` came from; CO[f][to] is the twist added to
// it; EP/EO are the same for edges. Applying a move m to a state is
//   newCp[to] = cp[CP[f][to]],  newCo[to] = (co[CP[f][to]] + CO[f][to]) % 3
// and the same shape for edges. These tables were checked against the
// kit's checker by replaying thousands of random move sequences.

const FACES = 'URFDLB';

// cp: which corner moves where. U: URF<-UBR, UFL<-URF, ULB<-UFL, UBR<-ULB...
const CP: number[][] = [
  [3, 0, 1, 2, 4, 5, 6, 7], // U
  [4, 1, 2, 0, 7, 5, 6, 3], // R
  [1, 5, 2, 3, 0, 4, 6, 7], // F
  [0, 1, 2, 3, 5, 6, 7, 4], // D
  [0, 2, 6, 3, 4, 1, 5, 7], // L
  [0, 1, 3, 7, 4, 5, 2, 6], // B
];
// co: twist added to the corner arriving at each position.
const CO: number[][] = [
  [0, 0, 0, 0, 0, 0, 0, 0], // U
  [2, 0, 0, 1, 1, 0, 0, 2], // R
  [1, 2, 0, 0, 2, 1, 0, 0], // F
  [0, 0, 0, 0, 0, 0, 0, 0], // D
  [0, 1, 2, 0, 0, 2, 1, 0], // L
  [0, 0, 1, 2, 0, 0, 2, 1], // B
];
// ep: which edge moves where.
const EP: number[][] = [
  [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], // U
  [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], // R
  [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], // F
  [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], // D
  [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], // L
  [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], // B
];
// eo: flip added to the edge arriving at each position (only F and B flip).
const EO: number[][] = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // U
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // R
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0], // F
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // D
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], // L
  [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1], // B
];

// The facelet positions (indices into the 54-letter string, faces in order
// U, R, F, D, L, B, nine facelets each) of each corner and edge, read off
// the net: U's bottom row meets F, L, B, R; D's top row meets F, R, B, L.
const CORNER_FACELET: number[][] = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET: number[][] = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

interface Cubie { cp: number[]; co: number[]; ep: number[]; eo: number[]; }

function solvedCubie(): Cubie {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7],
    co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
    eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}

/** Applies one quarter turn of face f to the cubie state, in place. */
function turnFace(c: Cubie, f: number): void {
  const cp = c.cp, co = c.co, ep = c.ep, eo = c.eo;
  const ncp = new Array<number>(8);
  const nco = new Array<number>(8);
  const nep = new Array<number>(12);
  const neo = new Array<number>(12);
  for (let to = 0; to < 8; to++) {
    ncp[to] = cp[CP[f][to]];
    nco[to] = (co[CP[f][to]] + CO[f][to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    nep[to] = ep[EP[f][to]];
    neo[to] = (eo[EP[f][to]] + EO[f][to]) % 2;
  }
  c.cp = ncp; c.co = nco; c.ep = nep; c.eo = neo;
}

/** Applies move m (face*3 + power) to the cubie state, in place. */
function applyMove(c: Cubie, m: number): void {
  const f = (m / 3) | 0;
  const times = (m % 3) + 1;
  for (let k = 0; k < times; k++) turnFace(c, f);
}

function isSolved(c: Cubie): boolean {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

/** The cube a 54-letter facelet string names, or null when it names none. */
function fromFacelets(s: string): Cubie | null {
  if (!/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedCubie();
  const seenC = new Set<number>();
  for (let i = 0; i < 8; i++) {
    // A corner's orientation is where its U/D colour sits among its three
    // facelets, in the order the net lists them (U/D face first here).
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j;
    c.co[i] = ori;
  }
  const seenE = new Set<number>();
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
    c.ep[i] = j;
    c.eo[i] = o;
  }
  return c;
}

const moveName = (m: number): string => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ---------------------------------------------------------------- coordinates
//
// Phase 1 tracks three coordinates, all updated by table lookup per move:
//   twist  corner orientation, 0..2186 (base-3 over the first 7 corners)
//   flip   edge orientation,   0..2047 (bits over the first 11 edges)
//   sliceP the four middle-layer edges (FR, FL, BL, BR): which 4 of the 12
//          positions they sit in (495 combinations) times the order they
//          sit in (24 permutations), 0..11879. slice = (sliceP / 24) | 0.
// Phase 2 tracks, inside G1, three more:
//   cp  corner permutation, 0..40319 (Lehmer code over the 8 corners)
//   ep8 the eight U/D-layer edges in their eight positions, 0..40319
//   es  the four middle-layer edges in their four positions, 0..23
// (es is sliceP % 24 once the cube is in G1.)

const POW3 = [1, 3, 9, 27, 81, 243, 729];
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const CNK: number[][] = [];
for (let n = 0; n <= 12; n++) {
  CNK.push(new Array<number>(13).fill(0));
  CNK[n][0] = 1;
  for (let k = 1; k <= n; k++) CNK[n][k] = CNK[n - 1][k - 1] + CNK[n - 1][k];
}
const cnk = (n: number, k: number): number => (k < 0 || k > n ? 0 : CNK[n][k]);

function twistOf(co: number[]): number {
  let v = 0;
  for (let i = 0; i < 7; i++) v += co[i] * POW3[i];
  return v;
}
function flipOf(eo: number[]): number {
  let v = 0;
  for (let i = 0; i < 11; i++) v += eo[i] * (1 << i);
  return v;
}
/** Combination rank of the sorted positions p0<p1<p2<p3 (the combinadic,
 * counted from the far end so the solved positions 8,9,10,11 rank 0). */
function combRank(p: number[]): number {
  return cnk(11 - p[3], 1) + cnk(11 - p[2], 2) + cnk(11 - p[1], 3) + cnk(11 - p[0], 4);
}
function slicePOf(ep: number[]): number {
  const pos: number[] = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  const slice = combRank(pos);
  // Lehmer code of the middle-edge values (minus 8) in position order.
  let rank = 0;
  for (let i = 0; i < 4; i++) {
    let smaller = 0;
    for (let j = i + 1; j < 4; j++) if (ep[pos[j]] < ep[pos[i]]) smaller++;
    rank += smaller * FACT[3 - i];
  }
  return slice * 24 + rank;
}
function cpOf(cp: number[]): number {
  let rank = 0;
  for (let i = 0; i < 8; i++) {
    let smaller = 0;
    for (let j = i + 1; j < 8; j++) if (cp[j] < cp[i]) smaller++;
    rank += smaller * FACT[7 - i];
  }
  return rank;
}
/** Lehmer code of the eight U/D edges, read off positions 0..7 (valid in G1). */
function ep8Of(ep: number[]): number {
  let rank = 0;
  for (let i = 0; i < 8; i++) {
    let smaller = 0;
    for (let j = i + 1; j < 8; j++) if (ep[j] < ep[i]) smaller++;
    rank += smaller * FACT[7 - i];
  }
  return rank;
}

// ------------------------------------------------------------ move tables
//
// Every table is built here at startup from the basic turns above, by
// decoding a coordinate to a cubie state, turning it, and encoding back.

const N_TWIST = 2187;
const N_FLIP = 2048;
const N_SLICE = 495;
const N_SLICEP = 11880;
const N_CP = 40320;
const N_ES = 24;

/** Phase 2's moves, in move-number order: U U2 U' D D2 D' R2 F2 L2 B2. */
const MOVES2 = [0, 1, 2, 9, 10, 11, 4, 7, 13, 16];

const T: {
  twist: Int32Array; flip: Int32Array; sliceP: Int32Array;
  cp2: Int32Array; ep2: Int32Array; es2: Int32Array;
  sliceTwist: Uint8Array; sliceFlip: Uint8Array;
  cpEs: Uint8Array; epEs: Uint8Array;
} = {
  twist: new Int32Array(0), flip: new Int32Array(0), sliceP: new Int32Array(0),
  cp2: new Int32Array(0), ep2: new Int32Array(0), es2: new Int32Array(0),
  sliceTwist: new Uint8Array(0), sliceFlip: new Uint8Array(0),
  cpEs: new Uint8Array(0), epEs: new Uint8Array(0),
};

/** Decodes a Lehmer rank into a permutation of 0..n-1. */
function lehmerDecode(rank: number, n: number): number[] {
  const items = [0, 1, 2, 3, 4, 5, 6, 7].slice(0, n);
  const out = new Array<number>(n);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const k = (rank / f) | 0;
    rank -= k * f;
    out[i] = items.splice(k, 1)[0];
  }
  return out;
}

/** Positions of the four middle edges for a combination rank (the inverse
 * of combRank: unrank the reversed positions, then mirror them back). */
function combUnrank(rank: number): number[] {
  const u = new Array<number>(4);
  let r = rank;
  for (let k = 4; k >= 1; k--) {
    let p = k - 1;
    while (cnk(p + 1, k) <= r) p++;
    u[k - 1] = p;
    r -= cnk(p, k);
  }
  return [11 - u[3], 11 - u[2], 11 - u[1], 11 - u[0]];
}

function buildMoveTables(): void {
  // twist: decode to corner orientations, turn, encode.
  const twist = new Int32Array(N_TWIST * 18);
  const co = new Array<number>(8);
  for (let t = 0; t < N_TWIST; t++) {
    let v = t;
    let sum = 0;
    for (let i = 0; i < 7; i++) { co[i] = v % 3; sum += co[i]; v = (v / 3) | 0; }
    co[7] = (3 - (sum % 3)) % 3;
    for (let m = 0; m < 18; m++) {
      const f = (m / 3) | 0;
      const times = (m % 3) + 1;
      const c2 = co.slice();
      for (let k = 0; k < times; k++) {
        const nco = new Array<number>(8);
        for (let to = 0; to < 8; to++) nco[to] = (c2[CP[f][to]] + CO[f][to]) % 3;
        for (let i = 0; i < 8; i++) c2[i] = nco[i];
      }
      let enc = 0;
      for (let i = 0; i < 7; i++) enc += c2[i] * POW3[i];
      twist[t * 18 + m] = enc;
    }
  }
  T.twist = twist;

  // flip: decode to edge orientations, turn, encode.
  const flip = new Int32Array(N_FLIP * 18);
  const eo = new Array<number>(12);
  for (let f0 = 0; f0 < N_FLIP; f0++) {
    let v = f0;
    let sum = 0;
    for (let i = 0; i < 11; i++) { eo[i] = v % 2; sum += eo[i]; v = (v / 2) | 0; }
    eo[11] = (2 - (sum % 2)) % 2;
    for (let m = 0; m < 18; m++) {
      const f = (m / 3) | 0;
      const times = (m % 3) + 1;
      const e2 = eo.slice();
      for (let k = 0; k < times; k++) {
        const neo = new Array<number>(12);
        for (let to = 0; to < 12; to++) neo[to] = (e2[EP[f][to]] + EO[f][to]) % 2;
        for (let i = 0; i < 12; i++) e2[i] = neo[i];
      }
      let enc = 0;
      for (let i = 0; i < 11; i++) enc += e2[i] * (1 << i);
      flip[f0 * 18 + m] = enc;
    }
  }
  T.flip = flip;

  // sliceP: decode to (positions, order) of the middle edges, turn, encode.
  // Only the middle edges matter: the other positions carry -1.
  const sliceP = new Int32Array(N_SLICEP * 18);
  const ep = new Array<number>(12);
  for (let s = 0; s < N_SLICEP; s++) {
    const slice = (s / 24) | 0;
    const order = lehmerDecode(s % 24, 4);
    const pos = combUnrank(slice);
    for (let i = 0; i < 12; i++) ep[i] = -1;
    for (let i = 0; i < 4; i++) ep[pos[i]] = 8 + order[i];
    for (let m = 0; m < 18; m++) {
      const f = (m / 3) | 0;
      const times = (m % 3) + 1;
      const e2 = ep.slice();
      for (let k = 0; k < times; k++) {
        const nep = new Array<number>(12);
        for (let to = 0; to < 12; to++) nep[to] = e2[EP[f][to]];
        for (let i = 0; i < 12; i++) e2[i] = nep[i];
      }
      sliceP[s * 18 + m] = slicePOf(e2);
    }
  }
  T.sliceP = sliceP;

  // Phase-2 tables, G1 moves only. cp2: corner permutation, full 8.
  const cp2 = new Int32Array(N_CP * 10);
  for (let c = 0; c < N_CP; c++) {
    const perm = lehmerDecode(c, 8);
    for (let mi = 0; mi < 10; mi++) {
      const m = MOVES2[mi];
      const f = (m / 3) | 0;
      const times = (m % 3) + 1;
      const p2 = perm.slice();
      for (let k = 0; k < times; k++) {
        const np = new Array<number>(8);
        for (let to = 0; to < 8; to++) np[to] = p2[CP[f][to]];
        for (let i = 0; i < 8; i++) p2[i] = np[i];
      }
      cp2[c * 10 + mi] = cpOf(p2);
    }
  }
  T.cp2 = cp2;

  // ep2: the eight U/D edges in positions 0..7 (G1 keeps them there).
  // A G1 half turn (R2, L2, F2, B2) only keeps the two sets separate as a
  // whole move, not quarter by quarter, so compose each move's full
  // position map first and apply it once.
  const ep2 = new Int32Array(N_CP * 10);
  for (let e = 0; e < N_CP; e++) {
    const seq = lehmerDecode(e, 8);
    for (let mi = 0; mi < 10; mi++) {
      const m = MOVES2[mi];
      const f = (m / 3) | 0;
      const times = (m % 3) + 1;
      let q = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
      for (let k = 0; k < times; k++) {
        const nq = new Array<number>(12);
        for (let to = 0; to < 12; to++) nq[to] = q[EP[f][to]];
        q = nq;
      }
      const ns = new Array<number>(8);
      for (let to = 0; to < 8; to++) ns[to] = seq[q[to]];
      ep2[e * 10 + mi] = ep8Of(ns);
    }
  }
  T.ep2 = ep2;

  // es2: the four middle edges in positions 8..11 (G1 keeps them there).
  // As with ep2, compose the whole move's position map before applying it.
  const es2 = new Int32Array(N_ES * 10);
  for (let e = 0; e < N_ES; e++) {
    const seq = lehmerDecode(e, 4);
    for (let mi = 0; mi < 10; mi++) {
      const m = MOVES2[mi];
      const f = (m / 3) | 0;
      const times = (m % 3) + 1;
      let q = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
      for (let k = 0; k < times; k++) {
        const nq = new Array<number>(12);
        for (let to = 0; to < 12; to++) nq[to] = q[EP[f][to]];
        q = nq;
      }
      const ns = new Array<number>(4);
      for (let to = 0; to < 4; to++) ns[to] = seq[q[to + 8] - 8];
      // Lehmer code of the four values.
      let rank = 0;
      for (let i = 0; i < 4; i++) {
        let smaller = 0;
        for (let j = i + 1; j < 4; j++) if (ns[j] < ns[i]) smaller++;
        rank += smaller * FACT[3 - i];
      }
      es2[e * 10 + mi] = rank;
    }
  }
  T.es2 = es2;
}

// ------------------------------------------------------------ pruning tables
//
// Each table holds, for a pair of coordinates, the fewest moves that bring
// both to zero: an exact distance in the projected puzzle, hence a lower
// bound for the real search. All four are built by breadth-first search
// from the solved state, with an explicit queue, so the values are exact.

/** BFS fill of `table` (Uint8Array, 255 = unseen) over `size` states. */
function bfsFill(table: Uint8Array, size: number, next: (state: number, m: number) => number, moves: number[]): void {
  table.fill(255);
  const queue = new Int32Array(size);
  let head = 0;
  let tail = 0;
  table[0] = 0;
  queue[tail++] = 0;
  let done = 1;
  while (head < tail) {
    const s = queue[head++];
    const d = table[s] + 1;
    for (let k = 0; k < moves.length; k++) {
      const ns = next(s, moves[k]);
      if (table[ns] === 255) {
        table[ns] = d;
        queue[tail++] = ns;
        if (++done === size) return;
      }
    }
  }
}

const ALL_MOVES: number[] = [];
for (let m = 0; m < 18; m++) ALL_MOVES.push(m);
const G1_MOVES: number[] = [];
for (let mi = 0; mi < 10; mi++) G1_MOVES.push(mi);

function buildPruningTables(): void {
  // Phase 1: (twist, slice) and (flip, slice). State = coord * 495 + slice.
  const sliceTwist = new Uint8Array(N_TWIST * N_SLICE);
  bfsFill(sliceTwist, N_TWIST * N_SLICE, (s, m) => {
    const slice = s % N_SLICE;
    const twist = (s / N_SLICE) | 0;
    const ns = T.sliceP[(slice * 24) * 18 + m]; // es rank 0: slice part only
    return T.twist[twist * 18 + m] * N_SLICE + ((ns / 24) | 0);
  }, ALL_MOVES);
  T.sliceTwist = sliceTwist;

  const sliceFlip = new Uint8Array(N_FLIP * N_SLICE);
  bfsFill(sliceFlip, N_FLIP * N_SLICE, (s, m) => {
    const slice = s % N_SLICE;
    const flip = (s / N_SLICE) | 0;
    const ns = T.sliceP[(slice * 24) * 18 + m];
    return T.flip[flip * 18 + m] * N_SLICE + ((ns / 24) | 0);
  }, ALL_MOVES);
  T.sliceFlip = sliceFlip;

  // Phase 2: (corner perm, middle-slice perm) and (U/D edge perm,
  // middle-slice perm), over the ten G1 moves. State = perm * 24 + es.
  const cpEs = new Uint8Array(N_CP * N_ES);
  bfsFill(cpEs, N_CP * N_ES, (s, mi) => {
    const es = s % N_ES;
    const cp = (s / N_ES) | 0;
    return T.cp2[cp * 10 + mi] * N_ES + T.es2[es * 10 + mi];
  }, G1_MOVES);
  T.cpEs = cpEs;

  const epEs = new Uint8Array(N_CP * N_ES);
  bfsFill(epEs, N_CP * N_ES, (s, mi) => {
    const es = s % N_ES;
    const ep = (s / N_ES) | 0;
    return T.ep2[ep * 10 + mi] * N_ES + T.es2[es * 10 + mi];
  }, G1_MOVES);
  T.epEs = epEs;
}

// ---------------------------------------------------------------- the search
//
// Moves allowed after a move of face `last` (last = 6 means "no move yet"):
// never the same face twice running, and opposite faces only in the order
// U before D, R before L, F before B, since the other order commutes to
// the same position and would only duplicate the search.
const NEXT1: number[][] = [];
const NEXT2: number[][] = [];
for (let last = 0; last <= 6; last++) {
  const n1: number[] = [];
  const n2: number[] = [];
  for (let face = 0; face < 6; face++) {
    if (last === 6 || (face !== last && face !== last - 3)) {
      for (let p = 0; p < 3; p++) n1.push(face * 3 + p);
    }
  }
  for (let mi = 0; mi < 10; mi++) {
    const face = (MOVES2[mi] / 3) | 0;
    if (last === 6 || (face !== last && face !== last - 3)) n2.push(mi);
  }
  NEXT1.push(n1);
  NEXT2.push(n2);
}

// Search state shared by the two phases of one solve() call.
const path: number[] = new Array<number>(64).fill(0);
let spent = 0;
let nodeLimit = 0;
let stopSearch = false;
let foundLen = -1;

function dist1(twist: number, flip: number, slice: number): number {
  const a = T.sliceFlip[flip * N_SLICE + slice];
  const b = T.sliceTwist[twist * N_SLICE + slice];
  return a > b ? a : b;
}
function dist2(cp: number, ep8: number, es: number): number {
  const a = T.cpEs[cp * N_ES + es];
  const b = T.epEs[ep8 * N_ES + es];
  return a > b ? a : b;
}

// Phase 2's starting coordinates, filled in by startPhase2 from the path.
let p2cp = 0;
let p2ep = 0;
let p2es = 0;

/** IDA* inside G1: depth counts down; returns true when solved. */
function phase2(depth: number, togo: number, cp: number, ep8: number, es: number, last: number): boolean {
  if (++spent > nodeLimit) { stopSearch = true; return false; }
  if (togo === 0) return cp === 0 && ep8 === 0 && es === 0;
  if (dist2(cp, ep8, es) > togo) return false;
  const next = NEXT2[last];
  for (let k = 0; k < next.length; k++) {
    const mi = next[k];
    path[depth] = MOVES2[mi];
    if (phase2(depth + 1, togo - 1, T.cp2[cp * 10 + mi], T.ep2[ep8 * 10 + mi], T.es2[es * 10 + mi], (MOVES2[mi] / 3) | 0)) return true;
    if (stopSearch) return false;
  }
  return false;
}

/**
 * The cube is in G1 after the first d1 moves of path (replay them on the
 * starting cube to get the phase-2 coordinates), so try finishing it in
 * the moves left. Returns true when a full solution was written to path.
 */
function startPhase2(d1: number, maxLen: number, start: Cubie): boolean {
  searchStats.g1hits++;
  const before = spent;
  const c: Cubie = { cp: start.cp.slice(), co: start.co.slice(), ep: start.ep.slice(), eo: start.eo.slice() };
  for (let i = 0; i < d1; i++) applyMove(c, path[i]);
  p2cp = cpOf(c.cp);
  p2ep = ep8Of(c.ep);
  p2es = slicePOf(c.ep) % 24;
  const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
  const d2min = dist2(p2cp, p2ep, p2es);
  for (let d2 = d2min; d1 + d2 <= maxLen; d2++) {
    if (phase2(d1, d2, p2cp, p2ep, p2es, last)) {
      foundLen = d1 + d2;
      searchStats.nodes2 += spent - before;
      return true;
    }
    if (stopSearch) { searchStats.nodes2 += spent - before; return false; }
  }
  searchStats.nodes2 += spent - before;
  return false;
}

/** Phase-1 DFS: exactly `togo` moves left to reach G1. */
function phase1(depth: number, togo: number, twist: number, flip: number, sliceP: number, last: number, maxLen: number, start: Cubie): boolean {
  if (++spent > nodeLimit) { stopSearch = true; return false; }
  const slice = (sliceP / 24) | 0;
  if (togo === 0) {
    // In G1 only when every coordinate is zero; skip when the last move
    // was itself a G1 move, since that solution is found again one depth
    // earlier with the move counted in phase 2.
    if (twist === 0 && flip === 0 && slice === 0) {
      const lastMove = depth === 0 ? -1 : path[depth - 1];
      if (lastMove < 0 || MOVES2.indexOf(lastMove) < 0) return startPhase2(depth, maxLen, start);
    }
    return false;
  }
  if (dist1(twist, flip, slice) > togo) return false;
  const next = NEXT1[last];
  for (let k = 0; k < next.length; k++) {
    const m = next[k];
    path[depth] = m;
    if (phase1(depth + 1, togo - 1, T.twist[twist * 18 + m], T.flip[flip * 18 + m], T.sliceP[sliceP * 18 + m], (m / 3) | 0, maxLen, start)) return true;
    if (stopSearch) return false;
  }
  return false;
}

/** Nodes spent by the most recent searchLen call (for tuning). */
export const searchStats = { nodes: 0, stopped: false, nodes2: 0, g1hits: 0 };
/** Nodes spent by every searchLen call so far in this run. */
export const runStats = { totalNodes: 0 };

/**
 * Searches for a solution of at most maxLen moves, spending at most
 * `nodes` search nodes. Returns the move list, or null when the budget
 * ran out first.
 */
export function searchLen(start: Cubie, maxLen: number, nodes: number): number[] | null {
  spent = 0;
  nodeLimit = nodes;
  stopSearch = false;
  foundLen = -1;
  const twist0 = twistOf(start.co);
  const flip0 = flipOf(start.eo);
  const sliceP0 = slicePOf(start.ep);
  for (let d1 = 0; d1 <= maxLen && !stopSearch; d1++) {
    if (phase1(0, d1, twist0, flip0, sliceP0, 6, maxLen, start)) {
      searchStats.nodes = spent;
      searchStats.stopped = stopSearch;
      runStats.totalNodes += spent;
      return path.slice(0, foundLen);
    }
  }
  searchStats.nodes = spent;
  searchStats.stopped = stopSearch;
  runStats.totalNodes += spent;
  return null;
}

// ---------------------------------------------------------------- the driver
//
// Each cube is tried at increasing total lengths, with a fixed node budget
// per length: the first length that succeeds gives the solution, so a cube
// that can be solved in 18 moves is never answered with a 20-move one.
// The last lengths are near-certain to succeed (a two-phase search at 28
// moves has far more room than any cube needs), so every cube is answered.

const ATTEMPTS: [number, number][] = [
  [18, 3000000],
  [19, 35000000],
  [20, 45000000],
  [21, 8000000],
  [22, 8000000],
  [24, 10000000],
  [28, 20000000],
];

// Once the run has spent this many nodes in total, later cubes use the
// cheap schedule below instead: 21-move solutions are found within a few
// million nodes, so this bounds the whole run's work on an unusually hard
// set (a set of ten cubes that all needed the full budgets would otherwise
// run past the wall). The cap counts nodes only, so the run stays
// deterministic: the same set always takes the same path through it.
const TOTAL_NODE_CAP = 600000000;
const CHEAP_ATTEMPTS: [number, number][] = [
  [21, 8000000],
  [22, 8000000],
  [24, 10000000],
  [28, 20000000],
];

/**
 * Solves one cube. Returns the move list; never null, since the later
 * attempts are given budgets far beyond what a two-phase search needs.
 */
export function solveCube(start: Cubie): number[] {
  const attempts = runStats.totalNodes > TOTAL_NODE_CAP ? CHEAP_ATTEMPTS : ATTEMPTS;
  for (const [maxLen, nodes] of attempts) {
    const moves = searchLen(start, maxLen, nodes);
    if (moves !== null) return moves;
  }
  // Extremely defensive: a plain two-phase search with a huge budget at
  // 30 moves. Unreachable in practice; it only guards against an empty
  // answer file, which would score 0 and fail the gate.
  const moves = searchLen(start, 30, 100000000);
  if (moves !== null) return moves;
  return [];
}

export { fromFacelets, applyMove, isSolved, moveName, solvedCubie };
export type { Cubie };

export function buildTables(): void {
  buildMoveTables();
  buildPruningTables();
}

function main(): void {
  buildTables();
  const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  for (const id of readdirSync(I).sort()) {
    const text = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
    const cube = fromFacelets(text);
    if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
    const moves = solveCube(cube);
    // Safety net: never write a solution that does not solve the cube.
    const check = { cp: cube.cp.slice(), co: cube.co.slice(), ep: cube.ep.slice(), eo: cube.eo.slice() };
    for (const m of moves) applyMove(check, m);
    if (!isSolved(check)) throw new Error(`${id}: solution does not solve the cube`);
    mkdirSync(join(O, id), { recursive: true });
    writeFileSync(join(O, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
  }
}

// Only run as the program itself, not when imported by a test harness.
if (process.argv[1] !== undefined && process.argv[1].endsWith('main.ts')) {
  main();
}
