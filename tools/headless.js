// tools/headless.js
// Run the simulator in Node (no browser) for quick checks:
//   node tools/headless.js [seed] [--trials N] [--log]
// It loads the same js/ files the web page uses.
const fs = require('fs'), path = require('path'), vm = require('vm');
const root = path.join(__dirname, '..');
const ctx = { console, Math, JSON, Object, Array, String, Number, isNaN, isFinite, parseInt, parseFloat, WeakMap, Error };
vm.createContext(ctx);
['rng', 'config', 'cparse', 'interp', 'shim', 'arena', 'otv', 'sim', 'mission'].forEach(f => {
  const p = path.join(root, 'js', f + '.js');
  if (fs.existsSync(p)) vm.runInContext(fs.readFileSync(p, 'utf8') + '\n;this.SIM = SIM;', ctx, { filename: p });
});
const SIM = ctx.SIM;
module.exports = SIM;
if (require.main !== module) return;

const args = process.argv.slice(2);
const src = fs.readFileSync(path.join(root, 'sketch', 'navigation.ino'), 'utf8');
const cfg = SIM.clone(SIM.DEFAULT_CONFIG);
const seed = parseInt(args[0] || '1', 10);
const ti = args.indexOf('--trials');
if (ti >= 0) {
  const n = parseInt(args[ti + 1], 10), counts = {};
  for (let i = 0; i < n; i++) {
    const s = SIM.runHeadless(cfg, seed + i, src);
    counts[s.outcome] = (counts[s.outcome] || 0) + 1;
    console.log(seed + i, s.arena.startAtA ? 'A' : 'B', s.outcome, '|', s.detail, '| t=' + (s.t_us / 1e6).toFixed(1));
  }
  console.log(counts);
} else {
  const sim = new SIM.Sim(cfg, seed, src, { record: true });
  while (!sim.done) sim.advance(1e6);
  console.log(SIM.describeArena(sim.arena));
  if (args.includes('--log')) sim.log.forEach(l => console.log(l.t.toFixed(2).padStart(8), 'L' + String(l.line).padEnd(4), l.kind === 'print' ? '> ' + l.text : '# ' + l.text,
    '  (' + l.x.toFixed(3) + ',' + l.y.toFixed(3) + ',' + l.theta.toFixed(2) + ')'));
  console.log('OUTCOME', sim.outcome, sim.detail, 't=', (sim.t_us / 1e6).toFixed(1));
  if (sim.missionPose) {
    const o = SIM.siteOffset(sim.missionPose, sim.arena.site);
    console.log('at mission print: pose', JSON.stringify(sim.missionPose), 'offset left(cm)', (o.left * 100).toFixed(1), 'ahead(cm)', (o.ahead * 100).toFixed(1));
  }
}
