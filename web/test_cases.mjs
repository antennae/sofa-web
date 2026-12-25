// Headless check of a scene with recorded cases (scenes/<name>.json "cases"), e.g. the sliding force scene.
// For every case: fill the @@tokens@@, add the step rules, step, and compare the first marker's data
// (the estimated contact) with the reference recorded by native SOFA.   Usage: node test_cases.mjs <scene>
import createSofa from './dist/sofa.js';
import { readFileSync } from 'node:fs';
const name = process.argv[2] ?? 'sliding';
const cfg = JSON.parse(readFileSync(`scenes/${name}.json`, 'utf8'));
const template = readFileSync(`scenes/${name}.scn`, 'utf8');
const estimate = cfg.markers[0];
let worst = 0;
for (const [index, c] of cfg.cases.entries()) {
  // a fresh SOFA per case, as the page does (it reloads to switch case)
  const M = await createSofa({ print: (s) => { if (/^sim_/.test(s)) console.log(s); }, printErr: (s) => { if (/ERROR/.test(s) && !/PluginManager|computeExecutablePath/.test(s)) console.log(s); } });
  M._sim_init();
  const xml = template.replace(/@@(\w+)@@/g, (_, key) => c.values[key]);
  for (const [, , f] of xml.matchAll(/(filename|sparFile)="([^"]+)"/g)) M.FS.writeFile(f, readFileSync(`scenes/${f}`));
  if (M.ccall('sim_load', 'number', ['string', 'number'], [xml, cfg.pullStiffness ?? 0])) { console.log('FAIL sim_load'); process.exit(1); }
  for (const r of cfg.stepRules ?? [])
    if (M.ccall('sim_add_step_rule', 'number', ['string', 'string', 'string', 'string', 'number', 'number'], [...r.to, ...r.from, r.scale, r.add])) { console.log('FAIL step rule'); process.exit(1); }
  const read = (data) => M.ccall('sim_get_data', 'string', ['string', 'string'], [estimate.path, data]).trim().split(/\s+/).map(Number);
  const steps = Object.keys(c.reference).map(Number).sort((a, b) => a - b);
  let diff = 0, done = 0, last;
  const t0 = performance.now();
  for (const step of steps) {
    while (done < step) { M._sim_step(); done++; }
    last = read(estimate.data);
    diff = Math.max(diff, ...last.map((v, i) => Math.abs(v - c.reference[step].location[i])));
  }
  const ms = (performance.now() - t0) / done;
  const error = Math.hypot(...last.map((v, i) => v - c.truth[i]));
  worst = Math.max(worst, diff);
  console.log(`${c.label}: ${done} steps, ${ms.toFixed(0)} ms/step, estimate ${last.map((v) => v.toFixed(2))}, ` +
    `${error.toFixed(2)} mm from the true contact, largest difference to native SOFA ${diff.toExponential(1)} mm`);
}
console.log(worst < 1e-3 ? 'OK: every case matches native SOFA' : `MISMATCH: up to ${worst} mm from native SOFA`);
