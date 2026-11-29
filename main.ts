// Two-phase Rubik's Cube solver (own implementation). Reads /input/<id>/cube.txt, writes /output/<id>/solution.txt.
// The search is budgeted by node counts only (never by the clock), so two runs give identical bytes.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { fromFacelets, moveName, solvedState, applyMove, isSolved } from './model.mjs';
import { solveCube, buildTables } from './solver.mjs';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const NODES_PER_VARIANT = 1_200_000; // x 6 variants per cube

buildTables();
for (const id of readdirSync(I).sort()) {
  let out = '';
  try {
    const st = fromFacelets(readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
    if (st) {
      const r = solveCube(st, NODES_PER_VARIANT);
      if (r.moves) {
        let s = st;
        for (const m of r.moves) s = applyMove(s, m);
        if (isSolved(s)) out = r.moves.map(moveName).join(' ');
      }
    }
  } catch {}
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), out + '\n');
}
