// tools/selftest.js  -  node tools/selftest.js
// Small sketches that check the simulator itself (not your code).
const SIM = require('./headless.js');
let fails = 0;
function check(name, ok, info) { console.log((ok ? 'PASS ' : 'FAIL ') + name + (info ? '  -> ' + info : '')); if (!ok) fails++; }
function run(src, mod, opts) {
  const cfg = SIM.clone(SIM.DEFAULT_CONFIG); if (mod) mod(cfg);
  const s = new SIM.Sim(cfg, 3, src, Object.assign({ record: true }, opts || {}));
  while (!s.done) s.advance(1e6);
  return s;
}
const prints = s => s.log.filter(l => l.kind === 'print').map(l => l.text);

// 1. Arduino types: int truncation, 16-bit wrap, float printing, integer division
let s = run(`const int D = .4; const int H = HALF_PI; int big = 32767; float f = 7/2; float g = 7/2.0;
void setup(){ big = big + 1; Enes100.println(D); Enes100.println(H); Enes100.println(big); Enes100.println(f); Enes100.println(g);
  double dd = 0.1; Enes100.println(dd == 0.1f); long L = 70000; Enes100.println(L); }
void loop(){ delay(100000); }`, c => { c.run.timeout_s = 1; });
check('int truncation / wrap / float', JSON.stringify(prints(s)) === JSON.stringify(['0', '1', '-32768', '3.00', '3.50', '1', '70000']), JSON.stringify(prints(s)));

// 2. abs() is a macro: its argument is evaluated twice
s = run(`int n = 0; int f(){ n++; return -5; } void setup(){ int a = abs(f()); Enes100.println(a); Enes100.println(n); } void loop(){ delay(100000); }`,
  c => { c.run.timeout_s = 1; });
check('abs() evaluates its argument twice', prints(s).join(',') === '5,2', prints(s).join(','));

// 3. delay() advances virtual time; millis() follows
s = run(`void setup(){ delay(1234); Enes100.println(millis()); } void loop(){ delay(100000); }`, c => { c.run.timeout_s = 3; });
check('delay/millis', +prints(s)[0] >= 1234 && +prints(s)[0] < 1240, prints(s)[0]);

// 4. Not moving -> stuck -> never left landing zone
s = run(`void setup(){} void loop(){ delay(1000); }`);
check('stuck -> never left landing zone', s.outcome === 'never left landing zone', s.outcome + ': ' + s.detail);

// 5. Marker invisible -> getX returns -1 and lost vision
s = run(`void setup(){} void loop(){ Enes100.println(Enes100.getX()); delay(500); }`,
  c => { c.vision.dropouts_on = true; c.vision.dropout_rate_per_s = 1000; c.vision.dropout_mean_s = 100; });
check('dropout -> -1 and lost vision', s.outcome === 'lost vision' && prints(s).includes('-1.00'), s.outcome + ', prints ' + prints(s).slice(0, 3));

const drive = `void setup(){ pinMode(5,OUTPUT);pinMode(6,OUTPUT);pinMode(3,OUTPUT);pinMode(4,OUTPUT);
 for (int p=22;p<=29;p++) pinMode(p,OUTPUT);
 analogWrite(5,255);analogWrite(6,255);analogWrite(3,255);analogWrite(4,255);
 digitalWrite(22,HIGH);digitalWrite(24,LOW);digitalWrite(26,HIGH);digitalWrite(28,LOW);
 digitalWrite(29,HIGH);digitalWrite(27,LOW);digitalWrite(25,LOW);digitalWrite(23,HIGH); }
void loop(){ delay(1000); }`;
// 6. Drive straight under the limbo (passage between the side walls) to the goal
s = run(drive, c => { c.otv.defect_on = false; c.otv.slip_noise = 0; }, { startPose: { x: 2.9, y: 1.5, theta: 0 } });
check('drive under limbo -> reached goal', s.outcome === 'reached goal', s.outcome + ': ' + s.detail);
// 7. Too tall -> hits the limbo rod
s = run(drive, c => { c.otv.defect_on = false; c.otv.slip_noise = 0; c.otv.height = 0.19; }, { startPose: { x: 2.9, y: 1.5, theta: 0 } });
check('too tall -> limbo rod collision', s.outcome === 'collision' && /limbo rod/.test(s.detail), s.detail);
// 8. Log: slower while climbing, but passes
s = run(drive, c => { c.otv.defect_on = false; c.otv.slip_noise = 0; }, { startPose: { x: 3.0, y: 0.5, theta: 0 } });
check('climb log -> reached goal (slower)', s.outcome === 'reached goal', s.outcome + ' at t=' + (s.t_us / 1e6).toFixed(1) + ' s');
// 9. Speed check: 3 cm/s straight with no defect
s = run(drive, c => { c.otv.defect_on = false; c.otv.slip_noise = 0; c.run.timeout_s = 11; }, { startPose: { x: 1.0, y: 1.0, theta: 0 } });
check('straight speed = config speed_at_255', Math.abs((s.pose.x - 1.0) / ((s.t_us / 1e6) - 0) - SIM.DEFAULT_CONFIG.otv.speed_at_255) < 0.002, ((s.pose.x - 1) * 100 / (s.t_us / 1e6)).toFixed(2) + ' cm/s');
// 10. Same seed, different chunking -> identical
const src = require('fs').readFileSync(require('path').join(__dirname, '..', 'sketch', 'navigation.ino'), 'utf8');
const a = SIM.runHeadless(SIM.clone(SIM.DEFAULT_CONFIG), 9, src), b = new SIM.Sim(SIM.clone(SIM.DEFAULT_CONFIG), 9, src, {});
while (!b.done) b.advance(33333);
check('deterministic replay', a.t_us === b.t_us && a.pose.x === b.pose.x, a.t_us + ' vs ' + b.t_us);

console.log(fails ? fails + ' FAILED' : 'all passed');
process.exit(fails ? 1 : 0);
