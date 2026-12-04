// ui.js
// Connects the page (buttons, sliders, tabs) to the simulator.
(function () {
  var $ = function (id) { return document.getElementById(id); };
  var state = {
    cfg: loadSavedConfig(),
    sketches: SIM.EMBEDDED_SKETCHES || {}, sketchName: 'navigation.ino', base: (SIM.EMBEDDED_SKETCHES || {})['navigation.ino'] || '',
    src: (SIM.EMBEDDED_SKETCHES || {})['navigation.ino'] || '',
    srcName: 'sketch/navigation.ino (embedded copy)',
    sim: null, playing: false, speed: 10,
    lastFrame: 0, lastLogSeq: 0, lastLine: -1,
    mission: null,        // mission lineup result to draw
    trials: [], trialsRunning: false
  };
  var view = new SIM.View($('arena'), state.cfg);

  function loadSavedConfig() {
    var cfg = SIM.clone(SIM.DEFAULT_CONFIG);
    try {
      var saved = localStorage.getItem('otvsim.config');
      if (saved) cfg = mergeDeep(cfg, JSON.parse(saved));
    } catch (e) { /* ignore */ }
    return cfg;
  }
  function mergeDeep(a, b) {
    for (var k in b) {
      if (b[k] && typeof b[k] === 'object' && !Array.isArray(b[k]) && a[k] && typeof a[k] === 'object') mergeDeep(a[k], b[k]);
      else a[k] = b[k];
    }
    return a;
  }
  function saveConfig() { try { localStorage.setItem('otvsim.config', JSON.stringify(state.cfg)); } catch (e) { } }
  function seed() { return parseInt($('seed').value, 10) || 1; }
  function fmt(v, d) { return (v === null || v === undefined || isNaN(v)) ? '-' : v.toFixed(d === undefined ? 3 : d); }
  function cm(v) { return (v * 100).toFixed(1) + ' cm'; }

  // ---------------- run control ----------------
  function computeSrc() {
    state.src = state.base;
    state.srcName = state.sketchName === 'custom' ? '(text from Sketch file tab)' : 'sketch/' + state.sketchName;
  }
  $('sketchSel').onchange = function () {
    state.sketchName = this.value;
    if (this.value !== 'custom') state.base = state.sketches[this.value] || '';
    $('sketchText').value = state.base; state.mission = null; reset();
  };
  function reset() {
    computeSrc();
    state.sim = new SIM.Sim(state.cfg, seed(), state.src, { record: true });
    state.lastLogSeq = 0; state.lastLine = -1; state.lastRendered = null;
    $('log').innerHTML = '';
    view.cfg = state.cfg; view.resize();
    setPlaying(false);
    showBanner();
    renderSketchView();
    pumpLog(); draw(); updateStatus();
  }
  function setPlaying(p) {
    state.playing = p && !state.sim.done;
    $('btnPlay').textContent = state.playing ? 'Pause' : (state.sim && state.sim.t_us > 0 ? 'Continue' : 'Run');
  }
  $('btnPlay').onclick = function () { if (state.sim.done) reset(); setPlaying(!state.playing); };
  $('btnReset').onclick = function () { state.mission = null; reset(); };
  $('btnRandom').onclick = function () { $('seed').value = Math.floor(Math.random() * 100000); state.mission = null; reset(); };
  $('seed').onchange = function () { state.mission = null; reset(); };
  $('btnStep').onclick = function () { setPlaying(false); state.sim.advance(100000); afterAdvance(); };
  $('btnStepLine').onclick = function () { setPlaying(false); state.sim.stepLine(); afterAdvance(); };
  $('speed').oninput = function () { state.speed = +this.value; $('speedVal').textContent = this.value + 'x'; };

  function frame(ts) {
    var dt = state.lastFrame ? Math.min(0.1, (ts - state.lastFrame) / 1000) : 0;
    state.lastFrame = ts;
    if (state.playing && state.sim && !state.sim.done) {
      state.sim.advance(dt * state.speed * 1e6);
      afterAdvance();
    }
    requestAnimationFrame(frame);
  }
  function afterAdvance() {
    pumpLog(); draw(); updateStatus(); highlightLine();
    if (state.sim.done) { setPlaying(false); showBanner(); }
  }

  // ---------------- drawing ----------------
  function draw() {
    var sim = state.sim;
    view.drawArena(sim.arena);
    view.drawTrace(sim.trace.concat([{ x: sim.pose.x, y: sim.pose.y }]));
    view.drawPing(sim.lastPing, sim.t_us);
    view.drawOTV(sim.pose, sim.wheels, sim.done && sim.outcome === 'collision' ? { edge: '#c0392b', fill: 'rgba(192,57,43,0.25)' } : null);
    if (state.mission) view.drawMission(state.mission.result);
    view.drawVision(sim.visionRead());
    var re = state.cfg.calibration.real_end;
    if (re && isFinite(re.x) && isFinite(re.y)) {
      if (isFinite(re.theta)) view.drawOTV({ x: re.x, y: re.y, theta: re.theta }, null, { fill: 'rgba(142,68,173,0.12)', edge: '#8e44ad' });
      view.drawCross(re.x, re.y, '#8e44ad', 'real OTV' + (re.note ? ': ' + re.note : ''));
    }
    if (sim.done && sim.endPose) view.drawCross(sim.endPose.x, sim.endPose.y, '#c0392b', 'sim end');
  }

  function updateStatus() {
    var s = state.sim, p = s.pose, v = s.visionRead();
    var w = s.wheels, ws = SIM.WHEELS.map(function (k) {
      var m = w[k]; return k + ':' + (m.mode === 'drive' ? (m.s > 0 ? 'FWD ' : 'REV ') + m.duty : m.mode.toUpperCase());
    }).join('  ');
    var lines = [
      't = ' + (s.t_us / 1e6).toFixed(2) + ' s   loop() pass ' + (s.interp ? s.interp.loopCount : 0) + '   line ' + (s.interp ? s.interp.line : '-') +
        '   in ' + (s.interp ? s.interp.callStack() : '-'),
      'true pose   x=' + fmt(p.x) + '  y=' + fmt(p.y) + '  theta=' + fmt(p.theta) + ' rad   (body vel vx=' + fmt(s.vel.vx * 100, 2) +
        ' cm/s, vy=' + fmt(s.vel.vy * 100, 2) + ' cm/s, wz=' + fmt(s.vel.wz, 3) + ' rad/s)',
      'vision now  ' + (v ? 'x=' + fmt(v.x) + '  y=' + fmt(v.y) + '  theta=' + fmt(v.theta) : 'NOT VISIBLE -> getX/getY/getTheta return -1'),
      'wheels      ' + ws + (s.onRumbleNow ? '   ON RUMBLE' : '') + (s.onLogNow ? '   CLIMBING LOG' : ''),
      'ultrasonic  ' + (s.lastPing ? 'last ping at t=' + (s.lastPing.t / 1e6).toFixed(2) + ' s: ' + s.lastPing.what + ', echo ' + s.lastPing.widthUs + ' us' : 'not fired yet'),
      'arena       ' + SIM.describeArena(s.arena)
    ];
    if (s.missionPose) {
      var o = SIM.siteOffset(s.missionPose, s.arena.site);
      lines.push('at "Doing the mission!": OTV center is ' + cm(Math.abs(o.left)) + (o.left >= 0 ? ' LEFT' : ' RIGHT') + ' of the site and ' +
        cm(Math.abs(o.ahead)) + (o.ahead >= 0 ? ' past' : ' short of') + ' it (OTV frame), heading ' + fmt(s.missionPose.theta, 2) + ' rad');
    }
    $('status').textContent = lines.join('\n');
  }

  function showBanner() {
    var b = $('banner'), s = state.sim;
    if (!s || !s.done) { b.className = 'banner hidden'; return; }
    var good = s.outcome === 'reached goal';
    b.className = 'banner ' + (good ? 'good' : s.outcome === 'stage complete' ? 'info' : 'bad');
    b.textContent = s.outcome.toUpperCase() + ': ' + s.detail + '  (t = ' + (s.t_us / 1e6).toFixed(1) + ' s, sketch line ' + s.endLine +
      ', ' + s.endStack + ')';
  }

  // ---------------- log ----------------
  function pumpLog() {
    var s = state.sim, box = $('log');
    var showEv = $('logEvents').checked, collapse = $('logCollapse').checked;
    var atBottom = box.scrollTop + box.clientHeight >= box.scrollHeight - 20;
    var fresh = s.log.filter(function (e) { return e.seq > state.lastLogSeq; });
    fresh.forEach(function (e) {
      state.lastLogSeq = e.seq;
      if (e.kind === 'event' && !showEv && !/^RUN ENDED/.test(e.text)) return;
      var last = state.lastRendered;
      if (collapse && last && last.text === e.text && last.kind === e.kind) {
        last.count++; last.el.querySelector('.cnt').textContent = ' x' + last.count +
          ' (last at t=' + e.t.toFixed(2) + ', x=' + e.x.toFixed(3) + ' y=' + e.y.toFixed(3) + ')';
        return;
      }
      var d = document.createElement('div');
      d.className = e.kind === 'event' ? (/^RUN ENDED/.test(e.text) ? 'end' : 'ev') : '';
      d.innerHTML = '<span class="t">' + e.t.toFixed(2).padStart(7) + 's</span> <span class="l">L' + String(e.line).padEnd(4) + '</span> ' +
        (e.kind === 'print' ? '&gt; ' : '# ') + escapeHtml(e.text) +
        ' <span class="t">(' + e.x.toFixed(3) + ', ' + e.y.toFixed(3) + ', ' + e.theta.toFixed(2) + ')</span><span class="cnt t"></span>';
      box.appendChild(d);
      state.lastRendered = { text: e.text, kind: e.kind, count: 1, el: d };
    });
    while (box.childNodes.length > 3000) box.removeChild(box.firstChild);
    if (atBottom) box.scrollTop = box.scrollHeight;
  }
  function relog() { state.lastLogSeq = 0; state.lastRendered = null; $('log').innerHTML = ''; pumpLog(); }
  $('logEvents').onchange = relog; $('logCollapse').onchange = relog;
  function escapeHtml(t) { return String(t).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;'); }

  // ---------------- sketch view ----------------
  function renderSketchView() {
    var pre = $('sketchView');
    pre.innerHTML = state.src.split('\n').map(function (l, i) {
      return '<span class="ln" id="ln' + (i + 1) + '"><span class="no">' + (i + 1) + '</span>' + escapeHtml(l) + '</span>';
    }).join('');
    $('sketchSource').textContent = state.srcName;
    state.lastLine = -1; highlightLine();
  }
  function highlightLine() {
    var s = state.sim, ln = s && s.interp ? s.interp.line : 0;
    if (ln === state.lastLine) return;
    var old = $('ln' + state.lastLine); if (old) old.classList.remove('cur');
    var el = $('ln' + ln);
    if (el) {
      el.classList.add('cur');
      var pre = $('sketchView');
      if (el.offsetTop < pre.scrollTop + 20 || el.offsetTop > pre.scrollTop + pre.clientHeight - 30) pre.scrollTop = el.offsetTop - pre.clientHeight / 2;
    }
    state.lastLine = ln;
  }

  // ---------------- tabs ----------------
  Array.prototype.forEach.call(document.querySelectorAll('.tabs button'), function (b) {
    b.onclick = function () {
      document.querySelectorAll('.tabs button').forEach(function (x) { x.classList.toggle('active', x === b); });
      document.querySelectorAll('.tab').forEach(function (t) { t.classList.toggle('active', t.id === 'tab-' + b.dataset.tab); });
    };
  });

  // ---------------- config tab ----------------
  function showConfig() { $('cfgText').value = JSON.stringify(state.cfg, null, 2); syncSliders(); }
  $('btnCfgApply').onclick = function () {
    try {
      state.cfg = JSON.parse($('cfgText').value); $('cfgErr').textContent = '';
      saveConfig(); syncSliders(); reset();
    } catch (e) { $('cfgErr').textContent = 'Not valid JSON: ' + e.message; }
  };
  $('btnCfgDefaults').onclick = function () {
    state.cfg = SIM.clone(SIM.DEFAULT_CONFIG); saveConfig(); showConfig(); reset();
  };

  // ---------------- sketch tab ----------------
  $('sketchText').value = state.src;
  function useCustom(text, name) { state.base = text; state.sketchName = 'custom'; $('sketchSel').value = 'custom'; $('sketchText').value = text; reset(); }
  $('btnSketchApply').onclick = function () {
    try { SIM.parseSketch($('sketchText').value); $('sketchErr').textContent = ''; }
    catch (e) { $('sketchErr').textContent = 'Parse error: ' + e.message; return; }
    useCustom($('sketchText').value);
  };
  $('fileIno').onchange = function () {
    var f = this.files[0]; if (!f) return;
    var r = new FileReader(); r.onload = function () { useCustom(r.result); }; r.readAsText(f);
  };
  function loadIno() {
    // Works when the folder is served over http(s); file:// falls back to the embedded copies.
    var names = ['navigation.ino', 'navigation_v2.ino', 'navigation_v3.ino', 'staged.ino', 'staged_detailed.ino'];
    Promise.all(names.map(function (n) {
      return fetch('sketch/' + n, { cache: 'no-store' }).then(function (r) { if (!r.ok) throw 0; return r.text(); })
        .catch(function () { return (SIM.EMBEDDED_SKETCHES || {})[n] || ''; });
    })).then(function (t) {
      names.forEach(function (n, i) { state.sketches[n] = t[i]; });
      if (state.sketchName !== 'custom') { state.base = state.sketches[state.sketchName]; $('sketchText').value = state.base; }
      reset();
    });
  }
  $('btnSketchReload').onclick = loadIno;

  // ---------------- calibration tab ----------------
  var sliders = [
    { id: 'cSpeed', get: function (c) { return c.otv.speed_at_255 * 100; }, set: function (c, v) { c.otv.speed_at_255 = v / 100; }, d: 1 },
    { id: 'cTurn', get: function (c) { return c.otv.turn_rate_at_ref; }, set: function (c, v) { c.otv.turn_rate_at_ref = v; }, d: 3 },
    { id: 'cEff', get: function (c) { return c.otv.front_right_efficiency; }, set: function (c, v) { c.otv.front_right_efficiency = v; }, d: 3 },
    { id: 'cNoise', get: function (c) { return c.vision.pos_noise_m * 100; }, set: function (c, v) { c.vision.pos_noise_m = v / 100; }, d: 1 }
  ];
  function syncSliders() {
    var c = state.cfg;
    sliders.forEach(function (s) { var el = $(s.id); el.value = s.get(c); el.nextElementSibling.textContent = (+s.get(c)).toFixed(s.d); });
    $('cDefect').checked = c.otv.defect_on; $('cYaw').value = c.otv.defect_yaw_model; $('cStart').value = c.arena.start_square || 'random';
    $('cTarget').value = c.calibration.target_offset_cm; $('turnPwm').textContent = c.otv.turn_ref_pwm;
    var re = c.calibration.real_end || {};
    $('rX').value = re.x !== undefined ? re.x : ''; $('rY').value = re.y !== undefined ? re.y : '';
    $('rT').value = re.theta !== undefined && re.theta !== null ? re.theta : ''; $('rNote').value = re.note || '';
  }
  function calibChanged() { saveConfig(); $('cfgText').value = JSON.stringify(state.cfg, null, 2); reset(); }
  sliders.forEach(function (s) {
    $(s.id).oninput = function () { s.set(state.cfg, +this.value); this.nextElementSibling.textContent = (+this.value).toFixed(s.d); };
    $(s.id).onchange = calibChanged;
  });
  $('cDefect').onchange = function () { state.cfg.otv.defect_on = this.checked; calibChanged(); };
  $('cStart').onchange = function () { state.cfg.arena.start_square = this.value; calibChanged(); };
  $('cYaw').onchange = function () { state.cfg.otv.defect_yaw_model = this.value; calibChanged(); };
  $('cTarget').onchange = function () { state.cfg.calibration.target_offset_cm = +this.value; saveConfig(); };

  // Run the sketch up to "Doing the mission!" and measure the approach.
  function measureOnce(cfg, sd) {
    var sim = new SIM.Sim(cfg, sd, state.src, { record: false, stopOnText: 'Doing the mission!' });
    while (!sim.done) sim.advance(1e6);
    if (!sim.missionPose) return { ok: false, outcome: sim.outcome, detail: sim.detail };
    var mp = sim.missionPose, st = sim.arena.start;
    var goingDown = sim.arena.startAtA;                     // A -> B drives toward -y
    var cmdHeading = goingDown ? -Math.PI / 2 : Math.PI / 2;
    var leftVec = [-Math.sin(cmdHeading), Math.cos(cmdHeading)];
    var drift = (mp.x - st.x) * leftVec[0] + (mp.y - st.y) * leftVec[1];   // + = drifted LEFT of the drive direction
    var o = SIM.siteOffset(mp, sim.arena.site);
    return { ok: true, drift: drift, siteLeft: o.left, ahead: o.ahead, travel: Math.hypot(mp.x - st.x, mp.y - st.y),
      headErr: SIM.wrapAngle(mp.theta - cmdHeading) };
  }
  function measureMany(cfg, n, first) {
    var rs = [];
    for (var i = 0; i < n; i++) rs.push(measureOnce(cfg, first + i));
    var ok = rs.filter(function (r) { return r.ok; });
    function mean(k) { return ok.reduce(function (a, r) { return a + r[k]; }, 0) / Math.max(1, ok.length); }
    function sd(k) { var m = mean(k); return Math.sqrt(ok.reduce(function (a, r) { return a + Math.pow(r[k] - m, 2); }, 0) / Math.max(1, ok.length)); }
    return { n: n, ok: ok.length, drift: mean('drift'), driftSd: sd('drift'), siteLeft: mean('siteLeft'), siteSd: sd('siteLeft'),
      ahead: mean('ahead'), travel: mean('travel'), headErr: mean('headErr'), fails: rs.filter(function (r) { return !r.ok; }) };
  }
  function lr(v) { return cm(Math.abs(v)) + (v >= 0 ? ' LEFT' : ' RIGHT'); }
  $('btnMeasure').onclick = function () {
    var n = Math.max(1, +$('cSeeds').value || 10), target = state.cfg.calibration.target_offset_cm / 100;
    $('calibOut').textContent = 'running...';
    setTimeout(function () {
      var m = measureMany(state.cfg, n, seed());
      var html = '<table>' +
        '<tr><th>measured over</th><td>' + m.ok + ' of ' + n + ' seeds reached the "Doing the mission!" print (seeds ' + seed() + '-' + (seed() + n - 1) + ')</td></tr>' +
        '<tr><th>sideways drift during the approach</th><td><b>' + lr(m.drift) + '</b> (spread ' + cm(m.driftSd) + ') over ' + cm(m.travel) + ' of travel</td></tr>' +
        '<tr><th>your real number</th><td>' + lr(target) + '</td></tr>' +
        '<tr><th>difference</th><td>' + cm(m.drift - target) + '</td></tr>' +
        '<tr><th>offset from the actual site</th><td>' + lr(m.siteLeft) + ' (spread ' + cm(m.siteSd) + ', includes the random ±5 cm site placement)</td></tr>' +
        '<tr><th>heading error at the site</th><td>' + fmt(m.headErr, 3) + ' rad (' + (m.headErr * 180 / Math.PI).toFixed(1) + ' deg, + = turned left)</td></tr>' +
        '</table>';
      if (m.fails.length) html += '<div class="hint">Did not reach the site: ' + m.fails.map(function (f) { return f.outcome + ' (' + f.detail + ')'; }).join('; ') + '</div>';
      $('calibOut').innerHTML = html;
    }, 10);
  };
  $('btnFit').onclick = function () {
    var n = Math.min(5, Math.max(1, +$('cSeeds').value || 5)), target = state.cfg.calibration.target_offset_cm / 100;
    var cfg = SIM.clone(state.cfg); cfg.otv.defect_on = true;
    var pts = [], effs = [];
    for (var e = 0.30; e <= 1.0001; e += 0.02) effs.push(+e.toFixed(2));
    var i = 0;
    $('calibOut').textContent = 'scanning front_right_efficiency 0.30 ... 1.00 (' + n + ' seeds each)...';
    (function stepFit() {
      var t0 = performance.now();
      while (i < effs.length && performance.now() - t0 < 120) {
        cfg.otv.front_right_efficiency = effs[i];
        var m = measureMany(cfg, n, seed());
        pts.push({ eff: effs[i], drift: m.drift }); i++;
      }
      $('calibOut').textContent = 'scanning... ' + i + '/' + effs.length;
      if (i < effs.length) { setTimeout(stepFit, 0); return; }
      var best = pts.reduce(function (a, p) { return Math.abs(p.drift - target) < Math.abs(a.drift - target) ? p : a; });
      var msg = '<p>Closest: front_right_efficiency = <b>' + best.eff.toFixed(2) + '</b> gives ' + lr(best.drift) + ' (target ' + lr(target) + ').</p>';
      if (Math.abs(best.drift - target) > 0.01) msg += '<p class="fail">No efficiency between 0.30 and 1.00 gets within 1 cm of your number. ' +
        'In this model a weaker front-RIGHT wheel makes the OTV drift RIGHT; the small LEFT drift at 1.00 comes from rotate() overshooting ' +
        '(vision lag) and never correcting. See README, "Which way does a weak wheel push?".</p>';
      msg += '<button id="btnUseFit">Use ' + best.eff.toFixed(2) + '</button>';
      $('calibOut').innerHTML = msg;
      $('btnUseFit').onclick = function () { state.cfg.otv.front_right_efficiency = best.eff; syncSliders(); calibChanged(); };
      drawFitChart(pts, target);
    })();
  };
  function drawFitChart(pts, target) {
    var c = $('fitChart'); c.classList.remove('hidden');
    var g = c.getContext('2d'), W = c.width, H = c.height, m = 36;
    g.clearRect(0, 0, W, H);
    var ys = pts.map(function (p) { return p.drift * 100; }).concat([target * 100, 0]);
    var y0 = Math.min.apply(null, ys) - 1, y1 = Math.max.apply(null, ys) + 1;
    var X = function (e) { return m + (e - 0.3) / 0.7 * (W - 2 * m); }, Y = function (v) { return H - m + (y0 - v) / (y1 - y0) * (H - 2 * m) + 0; };
    Y = function (v) { return H - m - (v - y0) / (y1 - y0) * (H - 2 * m); };
    axes(g, W, H, m, 'front_right_efficiency', 'drift cm (+ = left)', [0.3, 1.0], [y0, y1]);
    g.strokeStyle = '#27ae60'; g.setLineDash([5, 4]); g.beginPath(); g.moveTo(m, Y(target * 100)); g.lineTo(W - m, Y(target * 100)); g.stroke(); g.setLineDash([]);
    g.fillStyle = '#27ae60'; g.fillText('your ' + (target * 100).toFixed(1) + ' cm', W - m - 70, Y(target * 100) - 4);
    g.strokeStyle = '#2e6bd6'; g.lineWidth = 2; g.beginPath();
    pts.forEach(function (p, i) { if (i) g.lineTo(X(p.eff), Y(p.drift * 100)); else g.moveTo(X(p.eff), Y(p.drift * 100)); });
    g.stroke(); g.lineWidth = 1;
  }
  function axes(g, W, H, m, xl, yl, xr, yr) {
    g.strokeStyle = '#999'; g.beginPath(); g.moveTo(m, m / 2); g.lineTo(m, H - m); g.lineTo(W - m / 2, H - m); g.stroke();
    g.fillStyle = '#555'; g.font = '11px system-ui'; g.textAlign = 'center';
    g.fillText(xl, W / 2, H - 6);
    g.fillText(xr[0].toFixed(2), m, H - m + 13); g.fillText(xr[1].toFixed(2), W - m, H - m + 13);
    g.textAlign = 'right'; g.fillText(yr[0].toFixed(1), m - 3, H - m); g.fillText(yr[1].toFixed(1), m - 3, m / 2 + 8);
    g.save(); g.translate(11, H / 2); g.rotate(-Math.PI / 2); g.textAlign = 'center'; g.fillText(yl, 0, 0); g.restore();
  }

  // Real OTV end position
  $('btnReal').onclick = function () {
    var x = parseFloat($('rX').value), y = parseFloat($('rY').value), t = parseFloat($('rT').value);
    if (!isFinite(x) || !isFinite(y)) { $('realOut').textContent = 'Enter x and y (meters).'; return; }
    state.cfg.calibration.real_end = { x: x, y: y, theta: isFinite(t) ? t : null, note: $('rNote').value };
    saveConfig(); compareReal(); draw();
  };
  $('btnRealClear').onclick = function () { state.cfg.calibration.real_end = null; saveConfig(); syncSliders(); $('realOut').textContent = ''; draw(); };
  function compareReal() {
    var re = state.cfg.calibration.real_end, s = state.sim;
    if (!re) return;
    var p = s.done ? s.endPose : s.pose;
    var html = '<table><tr><th></th><th>x</th><th>y</th><th>theta</th></tr>' +
      '<tr><td>real OTV</td><td>' + fmt(re.x) + '</td><td>' + fmt(re.y) + '</td><td>' + (re.theta !== null ? fmt(re.theta, 2) : '-') + '</td></tr>' +
      '<tr><td>sim ' + (s.done ? 'end (' + s.outcome + ')' : 'now (run not finished)') + '</td><td>' + fmt(p.x) + '</td><td>' + fmt(p.y) + '</td><td>' + fmt(p.theta, 2) + '</td></tr>' +
      '<tr><td>sim - real</td><td>' + cm(p.x - re.x) + '</td><td>' + cm(p.y - re.y) + '</td><td>' + (re.theta !== null ? fmt(SIM.wrapAngle(p.theta - re.theta), 2) + ' rad' : '-') + '</td></tr>' +
      '<tr><td>distance</td><td colspan="3"><b>' + cm(Math.hypot(p.x - re.x, p.y - re.y)) + '</b></td></tr></table>';
    $('realOut').innerHTML = html;
  }
  $('arena').addEventListener('click', function (ev) {
    if (!ev.shiftKey) return;
    var r = this.getBoundingClientRect();
    var w = view.toWorld((ev.clientX - r.left) * this.width / r.width, (ev.clientY - r.top) * this.height / r.height);
    $('rX').value = w.x.toFixed(3); $('rY').value = w.y.toFixed(3);
  });

  // ---------------- trials tab ----------------
  var CATS = ['reached goal', 'stage complete', 'collision', 'timeout', 'stuck', 'lost vision', 'never left landing zone', 'sketch error'];
  $('btnTrials').onclick = function () {
    var n = Math.max(1, +$('tN').value || 200), first = +$('tSeed').value || 1;
    state.trials = []; state.trialsRunning = true;
    var cfg = SIM.clone(state.cfg), i = 0, t0 = performance.now();
    (function chunk() {
      var start = performance.now();
      while (state.trialsRunning && i < n && performance.now() - start < 150) {
        var s = SIM.runHeadless(cfg, first + i, state.src);
        state.trials.push({ seed: first + i, start: s.arena.startAtA ? 'A' : 'B', outcome: s.outcome, detail: s.detail,
          t: s.t_us / 1e6, end: s.endPose, line: s.endLine, maxX: s.maxX,
          rumble: s.arena.obstacles.filter(function (o) { return o.kind === 'rumble'; })[0] });
        i++;
      }
      $('trialProgress').textContent = (i >= n ? 'done ' : state.trialsRunning ? 'running ' : 'stopped ') + i + ' / ' + n + ' (' + ((performance.now() - t0) / 1000).toFixed(1) + ' s)';
      renderTrials();
      if (state.trialsRunning && i < n) setTimeout(chunk, 0); else state.trialsRunning = false;
    })();
  };
  $('btnTrialsStop').onclick = function () { state.trialsRunning = false; };
  function renderTrials() {
    var T = state.trials, n = T.length || 1, counts = {};
    T.forEach(function (t) { counts[t.outcome] = (counts[t.outcome] || 0) + 1; });
    var hits = {};
    T.filter(function (t) { return t.outcome === 'collision'; }).forEach(function (t) {
      var k = t.detail.replace(/^hit /, '').replace(/ \(column.*$/, ' (solid obstacle)').replace(/^solid obstacle \(solid obstacle\)/, 'solid obstacle');
      hits[k] = (hits[k] || 0) + 1;
    });
    var html = '<p>Pass rate (reached goal, no collision): <b>' + (100 * (counts['reached goal'] || 0) / n).toFixed(1) + '%</b> of ' + T.length + '</p><table>';
    CATS.forEach(function (c) {
      var k = counts[c] || 0;
      html += '<tr><td>' + c + '</td><td>' + k + '</td><td>' + (100 * k / n).toFixed(1) + '%</td><td><span class="bar" style="width:' + (200 * k / n) + 'px"></span></td></tr>';
    });
    html += '</table>';
    if (Object.keys(hits).length) {
      html += '<p>What was hit:</p><table>' + Object.keys(hits).sort(function (a, b) { return hits[b] - hits[a]; }).map(function (k) {
        return '<tr><td>' + escapeHtml(k) + '</td><td>' + hits[k] + '</td></tr>';
      }).join('') + '</table>';
    }
    $('trialSummary').innerHTML = html;
    var rows = '<tr><th>seed</th><th>start</th><th>outcome</th><th>detail</th><th>t (s)</th><th>end x,y</th><th>line</th></tr>';
    T.forEach(function (t, i) {
      rows += '<tr data-i="' + i + '"><td>' + t.seed + '</td><td>' + t.start + '</td><td class="' + (t.outcome === 'reached goal' ? 'pass' : 'fail') + '">' +
        t.outcome + '</td><td>' + escapeHtml(t.detail) + '</td><td>' + t.t.toFixed(0) + '</td><td>' +
        (t.end ? t.end.x.toFixed(2) + ', ' + t.end.y.toFixed(2) : '-') + '</td><td>' + t.line + '</td></tr>';
    });
    $('trialTable').innerHTML = rows;
  }
  $('trialTable').onclick = function (ev) {
    var tr = ev.target.closest('tr'); if (!tr || tr.dataset.i === undefined) return;
    var t = state.trials[+tr.dataset.i];
    $('seed').value = t.seed; state.mission = null; reset(); setPlaying(true);
  };

  // ---------------- mission tab ----------------
  $('btnMission').onclick = function () {
    state.mission = null; reset();
    var sim = state.sim;
    while (!sim.done && !sim.missionPose) sim.advance(200000);
    // sketches that read the LEDs at a separate pose print "Reading LEDs" there
    if (/Reading LEDs/.test(state.src)) while (!sim.done && !sim.ledPose) sim.advance(200000);
    afterAdvance();
    if (!sim.missionPose) {
      $('missionOut').innerHTML = '<p class="fail">The sketch never printed "Doing the mission!" on this seed (' + sim.outcome + ': ' + escapeHtml(sim.detail) + ').</p>';
      return;
    }
    var mp = sim.ledPose || sim.missionPose, site = sim.arena.site;
    var r = SIM.missionLineup(state.cfg, mp, site);
    state.mission = { pose: mp, result: r };
    draw();
    var M = state.cfg.mission;
    var html = '<p>OTV stopped at x=' + fmt(mp.x) + ', y=' + fmt(mp.y) + ', theta=' + fmt(mp.theta, 2) + ' rad (t = ' + mp.t.toFixed(1) +
      ' s). Center is ' + lr(r.offset.left) + ' of the site marker and ' + cm(Math.abs(r.offset.ahead)) + (r.offset.ahead >= 0 ? ' past' : ' short of') + ' it.</p>';
    html += '<p>Photoresistor row vs LED row: ' + cm(Math.abs(r.sideways)) + ' sideways, ' + cm(r.gap) + ' gap. Only one LED is lit; the brightest photoresistor names it.</p>';
    html += '<table><tr><th>LED lit</th><th>brightest photoresistor</th><th>right color?</th><th>margin</th></tr>';
    r.cases.forEach(function (c) {
      var pin = M.sensor_names.indexOf(c.brightest);
      html += '<tr><td>' + c.lit + '</td><td>' + c.brightest + ' (A' + pin + ')</td><td class="' + (c.correct ? 'pass' : 'fail') + '">' +
        (c.correct ? 'YES' : 'NO') + '</td><td>' + (c.margin * 100).toFixed(0) + '%</td></tr>';
    });
    html += '</table><p>All 5 colors read correctly: <b class="' + (r.allCorrect ? 'pass' : 'fail') + '">' + (r.allCorrect ? 'YES' : 'NO') +
      '</b>. Margin = how much brighter the right photoresistor is than the brightest wrong one.</p>';
    var A = r.arm, S = A.solve;
    html += '<h4>Servo arm and fuel cell pads</h4>';
    html += '<p>Servo pin ' + M.servo_pin + ', ' + M.servo_from_deg + '&rarr;' + M.servo_to_deg + ' deg, ' + M.arm_plane + ' arm ' + cm(M.arm_length) +
      ' long, servo shaft ' + cm(Math.abs(M.arm_pivot.forward)) + (M.arm_pivot.forward < 0 ? ' behind' : ' ahead of') + ' center, ' + cm(M.arm_pivot.height) +
      ' high, horn offset ' + M.arm_offset_deg + ' deg (arm ' + (M.servo_to_deg + M.arm_offset_deg) + ' deg below level at ' + M.servo_to_deg + ' deg).</p>';
    html += '<table><tr><th>probe</th><th>to pad center</th><th>height above pad</th><th>on the pad?</th><th></th></tr>';
    A.probes.forEach(function (p, i) {
      var cfgP = (M.arm_probes && M.arm_probes[i]) || {};
      html += '<tr><td>' + p.pad + ' pad probe' + (cfgP.at !== undefined ? ' (' + cm(cfgP.at) + ' along, ' + cm(cfgP.drop) + ' long)' : '') + '</td><td>' + cm(p.dist) +
        '</td><td>' + cm(p.above) + '</td><td>' + (p.overPad ? 'yes' : 'no') + (p.intoBox ? ', <b class="fail">pushes into the box</b>' : '') +
        '</td><td class="' + (p.pass ? 'pass' : 'fail') + '">' + (p.pass ? 'PASS' : 'FAIL') + '</td></tr>';
    });
    html += '</table><p>Both pads at ' + M.servo_to_deg + ' deg: <b class="' + (A.pass ? 'pass' : 'fail') + '">' + (A.pass ? 'PASS' : 'FAIL') +
      '</b> (each probe on its pad and within ' + cm(M.arm_tolerance) + ' of its center). Highest point of the arm at rest (' + M.servo_from_deg + ' deg): ' + cm(A.restTop) + '.</p>';
    if (M.arm_plane === 'vertical') {
      html += '<p><b>Calculator</b> (from this stopping spot, arm ' + (M.arm_touch_angle_deg || 0) + ' deg below level when touching): pads are ' + cm(S.drop) + ' below the servo shaft. ' +
        S.probes.map(function (p) { return p.pad + ' probe ' + cm(p.at) + ' along the arm, ' + cm(p.drop) + ' long'; }).join('; ') +
        '. Arm length ' + cm(S.length) + ', horn offset ' + S.offset.toFixed(1) + ' deg. ' +
        (S.ok ? '' : '<b class="fail">A probe would need a negative length: make the arm closer to level.</b> ') +
        'At rest the arm reaches ' + cm(S.restTop) + ' high.</p>' +
        '<button id="btnUseArm">Use these probes, length and offset</button>';
    }
    html += '<p class="hint">Placeholder (TBD) values in use: sensor_spacing ' + M.sensor_spacing + ' m, led_spacing ' + M.led_spacing +
      ' m, LED row center ' + JSON.stringify(M.led_row_center) + ', arm_length ' + M.arm_length + ' m, arm_pivot ' + JSON.stringify(M.arm_pivot) + ', arm_offset_deg ' + M.arm_offset_deg +
      '. Set the real ones in Config.</p>';
    $('missionOut').innerHTML = html;
    if ($('btnUseArm')) $('btnUseArm').onclick = function () {
      var m = state.cfg.mission;
      m.arm_length = +S.length.toFixed(3); m.arm_offset_deg = +S.offset.toFixed(1);
      m.arm_probes = S.probes.map(function (p) { return { at: +p.at.toFixed(3), drop: +p.drop.toFixed(3), pad: p.pad }; });
      saveConfig(); showConfig(); $('btnMission').click();
    };
    drawSweep(SIM.missionSweep(state.cfg, mp, site), M);
  };
  $('btnMissionClear').onclick = function () { state.mission = null; $('missionOut').innerHTML = ''; $('sweepChart').classList.add('hidden'); draw(); };
  // How many of the 5 colors read correctly as the OTV stops further left/right of where it did
  function drawSweep(sw, M) {
    var c = $('sweepChart'); c.classList.remove('hidden');
    var g = c.getContext('2d'), W = c.width, H = c.height, m = 36;
    g.clearRect(0, 0, W, H);
    var X = function (d) { return m + (d + 0.04) / 0.08 * (W - 2 * m); }, Y = function (v) { return H - m - v / 5 * (H - 2 * m); };
    axes(g, W, H, m, 'sideways stopping offset (cm, + = OTV left of site)', 'colors read right', [-4, 4], [0, 5]);
    g.strokeStyle = '#2e6bd6'; g.lineWidth = 2; g.beginPath();
    sw.points.forEach(function (p, i) { var x = X(p.offset), y = Y(p.correct); if (i) g.lineTo(x, y); else g.moveTo(x, y); });
    g.stroke(); g.lineWidth = 1;
    g.setLineDash([5, 4]);
    if (Math.abs(sw.actual) <= 0.04) { g.strokeStyle = '#000'; g.beginPath(); g.moveTo(X(sw.actual), m / 2); g.lineTo(X(sw.actual), H - m); g.stroke(); }
    g.setLineDash([]);
    g.font = '11px system-ui'; g.textAlign = 'left';
    g.fillStyle = '#2e6bd6'; g.fillText('colors read right (of 5)', m + 8, 14);
    g.fillStyle = '#000'; g.fillText(Math.abs(sw.actual) <= 0.04 ? 'dashed = where the OTV stopped' : '(stop ' + (sw.actual * 100).toFixed(1) + ' cm, off the chart)', m + 180, 14);
  }

  // ---------------- start ----------------
  showConfig();
  reset();
  loadIno();
  requestAnimationFrame(frame);
  window.otvsim = state;   // for poking around in the browser console
})();
