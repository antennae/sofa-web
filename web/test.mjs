// Headless check of dist/sofa.js.  Usage: node test.mjs <scene> [pullStiffness]
// Loads scenes/<scene>.scn (and the files it names), steps, moves sliders, pulls a node, releases.
import createSofa from './dist/sofa.js';
import { readFileSync, existsSync } from 'node:fs';
const name = process.argv[2] ?? 'beam';
const cfg = existsSync(`scenes/${name}.json`) ? JSON.parse(readFileSync(`scenes/${name}.json`, 'utf8')) : {};
const k = Number(process.argv[3] ?? cfg.pullStiffness ?? 500);
let quiet = true;
const M = await createSofa({ print: () => {}, printErr: (s) => { if (!quiet && /ERROR/.test(s) && !s.includes("computeExecutablePath")) console.log(s); } });
M._sim_init(); quiet = false;
const xml = readFileSync(`scenes/${name}.scn`, 'utf8');
for (const [, f] of xml.matchAll(/filename="([^"]+)"/g)) M.FS.writeFile(f, readFileSync(`scenes/${f}`));
const rc = M.ccall('sim_load', 'number', ['string', 'number'], [xml, k]);
if (rc) { console.log('FAIL sim_load', rc); process.exit(1); }
const n = M._sim_body_num_points(0);
console.log('bodies', M._sim_num_bodies(), 'body 0 points', n, 'drawables',
  Array.from({ length: M._sim_num_drawables() }, (_, d) => `${M._sim_drawable_num_points(d)}pts/${M._sim_drawable_num_tris(d)}tris`).join(' '), 'pullStiffness', k);
const all = () => { const p = M._sim_body_positions(0) >> 2; return M.HEAPF32.subarray(p, p + 3 * n); };
const pos = (i) => Array.from(all().subarray(3 * i, 3 * i + 3)).map((v) => +v.toFixed(3));
const steps = (c) => { const t0 = performance.now(); for (let i = 0; i < c; i++) M._sim_step(); return ((performance.now() - t0) / c).toFixed(2) + ' ms/step'; };
// the node farthest from the origin stands in for "the tip"
let tip = 0, far = -1; { const a = all(); for (let i = 0; i < n; i++) { const d = Math.hypot(a[3*i], a[3*i+1], a[3*i+2]); if (d > far) { far = d; tip = i; } } }
console.log('tip node', tip, 'start', pos(tip));
const t = steps(100); console.log('after 100 free steps', pos(tip), t);
for (const s of cfg.sliders ?? []) {
  M.ccall('sim_set_data', 'number', ['string', 'string', 'string'], [s.path, s.data, String(s.max * (s.scale ?? 1))]); steps(100);
  console.log(`slider "${s.label}" = ${s.max} ->`, pos(tip));
  M.ccall('sim_set_data', 'number', ['string', 'string', 'string'], [s.path, s.data, String(s.value * (s.scale ?? 1))]); steps(100);
}
const before = pos(tip), target = before.map((v, i) => v + (i === 2 ? far * 0.3 : 0));   // pull sideways in z
for (let i = 0; i < 100; i++) { M._sim_pull(0, tip, ...target); M._sim_step(); }
console.log('pulled from', before, 'to', pos(tip), 'target', target.map((v) => +v.toFixed(3)));
M._sim_release(); steps(150);
console.log('after release', pos(tip));
M._sim_reset(); console.log('after reset', pos(tip), 't =', M._sim_time());
