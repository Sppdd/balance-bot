// Checks web/sim.js against the C code it was ported from: tests/port_ref.c runs src/physics.h
// and src/policy.h through the same 25 s script; both print the state every 10 ms.
// Run with `make port-test` (any C compiler and Node 18+).
import { readFileSync } from 'node:fs';
import { execFileSync } from 'node:child_process';
import { createRequire } from 'node:module';

const { Robot, parseWeights } = createRequire(import.meta.url)('../web/sim.js');
const ref = execFileSync('build/port_ref', { encoding: 'utf8' }).trim().split('\n').map(l => l.split(' ').map(Number));
const bot = Robot(parseWeights(readFileSync('src/policy_weights.h', 'utf8')));
const script = { 1000: ['shove_right'], 3000: ['shove_fwd'], 4000: ['goto&x=1&y=1'], 8000: ['law_bad'], 13000: ['law_nn'],
                 16000: ['law_sf'], 18000: ['shove_left'], 18001: ['shove_left'], 18002: ['shove_left'],
                 21000: ['law_nn'], 23000: ['reset'] };
let worst = 0, row = 0, events = new Set();
for (let ms = 0; ms < 25000; ms++) {
  (script[ms] || []).forEach(q => bot.command(q));
  bot.tick();
  const P = bot.P;
  if (P.seq % 10) continue;
  const c = ref[row++], j = [P.seq, P.body[0].x, P.body[1].x, P.body[0].th, P.body[1].th, P.force[0], P.force[1],
                             P.fallen, P.safe, P.nnOff, P.law, P.falls, P.trips];
  for (let i = 1; i < 7; i++) worst = Math.max(worst, Math.abs(c[i] - j[i]));
  for (let i = 7; i < 13; i++) if (c[i] !== j[i]) { console.error(`FAIL at ${ms + 1} ms, field ${i}: C ${c[i]}, JS ${j[i]}`); process.exit(1); }
  if (j[8]) events.add('safety monitor took over'); if (j[9]) events.add('network switched off'); if (j[7]) events.add('fell');
}
if (row !== ref.length || worst > 1e-5) { console.error(`FAIL: ${row}/${ref.length} rows, worst difference ${worst}`); process.exit(1); }
console.log(`ok: ${row} samples over 25 s agree (worst difference ${worst.toExponential(1)}); covered: ${[...events].join(', ')}`);
