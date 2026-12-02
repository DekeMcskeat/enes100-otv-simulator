// tools/stages.js  -  node tools/stages.js [firstSeed] [count] [stage]
// Runs staged.ino up to the given stage on several seeds and prints where the OTV ended.
const SIM = require('./headless.js'), fs = require('fs'), path = require('path');
const raw = fs.readFileSync(path.join(__dirname, '..', 'sketch', 'staged.ino'), 'utf8');
const first = +process.argv[2] || 1, count = +process.argv[3] || 5, stage = +process.argv[4] || 1;
const src = raw.replace(/const int LAST_STAGE = \d+;/, 'const int LAST_STAGE = ' + stage + ';');
const tally = {};
for (let sd = first; sd < first + count; sd++) {
  const cfg = SIM.clone(SIM.DEFAULT_CONFIG);
  const s = new SIM.Sim(cfg, sd, src, { record: true });
  while (!s.done) s.advance(1e6);
  tally[s.outcome] = (tally[s.outcome] || 0) + 1;
  const p = s.pose, o = SIM.siteOffset(s.missionPose || p, s.arena.site);
  const gaps = s.log.filter(l => /gap center/.test(l.text)).map(l => l.text.replace(/Column (\d) gap center y=/, 'c$1 gap y=')).join(' ');
  console.log('seed', sd, '|', s.outcome, '|', s.detail.slice(0, 70), '| t=' + (s.t_us / 1e6).toFixed(0) + 's',
    '| end', p.x.toFixed(3), p.y.toFixed(3), p.theta.toFixed(2),
    '| obstacles', s.arena.obstacles.map(o => (o.kind[0] === 'r' ? 'R' : 'S') + o.col + '@' + o.y).join(','), gaps,
    s.missionPose ? '| site off L' + (o.left * 100).toFixed(1) + ' A' + (o.ahead * 100).toFixed(1) : '');
}
console.log(tally);
