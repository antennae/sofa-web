// Playwright snippet: open every scene of a folder in the page, one after another, and report
// what happened (started, what is drawn, SOFA's errors, page errors). Run it against a local
// server on port 8765. Edit DIR and OUT below; screenshots go to OUT as <scene>.png.
async (page) => {
  const DIR = '/home/sizhe/workspace/sofa/src/examples/Demos/';
  const OUT = '/tmp/claude-1000/s/398119755367/scratchpad/batch/';
  const names = ['2d_explicit', '2d', 'caduceus_penalty', 'caduceus', 'chainAll', 'chainHybridNoGroup', 'chainHybrid', 'Coil',
    'collisionMultipleMask', 'collisionMultiple', 'fallingBeamAugmentedLagrangianCollision', 'fallingBeamLagrangianCollision',
    'fallingSOFA', 'include_test', 'liverConfiguration', 'liver', 'mixedPendulum', 'oneTetrahedron', 'rigidifiedSectionsInBeam',
    'simpleBoundaryConditions', 'simpleSphere', 'skybox', 'sofa_1000PR', 'SofaScene', 'SofaWasher', 'TriangleSurfaceCutting'];
  await page.setViewportSize({ width: 1000, height: 700 });
  const out = {};
  let pageErrors = [];
  page.on('pageerror', (e) => pageErrors.push(String(e).slice(0, 160)));
  for (const name of names) {
    pageErrors = [];
    try {
      await page.goto('http://127.0.0.1:8765/index.html?scene=beam');
      await page.waitForFunction(() => window.sofaDemo, null, { timeout: 40000 });
      await Promise.all([page.waitForURL(/scene=@local/, { timeout: 20000 }), page.locator('#picker').setInputFiles([DIR + name + '.scn'])]);
      try {
        await page.waitForFunction(() => window.sofaDemo || document.querySelector('#status').innerText.includes('could not be loaded'), null, { timeout: 45000 });
      } catch (e) { /* reported below as not started */ }
      await page.waitForTimeout(3500);
      const started = await page.evaluate(() => !!window.sofaDemo);
      const lines = await page.locator('#logList .line').evaluateAll((els) => els.map((e) => [e.className.includes('error') ? 'E' : 'W', e.textContent.replace(/\s+/g, ' ')]));
      const errors = [...new Set(lines.filter(([level]) => level === 'E').map(([, text]) => text.replace(/\d+/g, '#').slice(0, 230)))];
      const r = { started, errors: errors.slice(0, 4), warnings: lines.filter(([level]) => level === 'W').length };
      if (started) {
        Object.assign(r, await page.evaluate(() => {
          const d = window.sofaDemo, s = d.sofa;
          return { drawn: `${d.drawables.length} surfaces, ${d.bodies.length} bodies, debug ${s._sim_draw_num_points()}p ${s._sim_draw_num_lines()}l ${s._sim_draw_num_triangles()}t ${s._sim_draw_num_spheres()}s`,
                   time: +s._sim_time().toFixed(3) };
        }));
        r.status = (await page.locator('#stats').textContent()).replace(/^.*triangles, /, '');
      } else r.status = (await page.locator('#status').innerText()).slice(0, 80);
      if (pageErrors.length) r.pageErrors = [...new Set(pageErrors)].slice(0, 2);
      await page.screenshot({ path: OUT + name + '.png' });
      out[name] = r;
    } catch (e) { out[name] = { crashed: String(e).slice(0, 200) }; }
  }
  return out;
}
