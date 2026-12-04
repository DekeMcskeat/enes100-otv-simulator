// sim.js
// The "world": virtual clock, pins, OTV physics, vision system, ultrasonic, and run outcome.
//
// How time works: the sketch runs until it spends time (delay, WiFi wait, pulseIn...).
// Then the world moves forward by exactly that much time, in small physics steps,
// with the motors doing whatever the pins currently say. Then the sketch continues.
var SIM = (typeof SIM !== 'undefined') ? SIM : {};

(function () {
  function wrapAngle(a) { while (a > Math.PI) a -= 2 * Math.PI; while (a <= -Math.PI) a += 2 * Math.PI; return a; }
  SIM.wrapAngle = wrapAngle;

  // opts: { record: true to keep path/log for drawing, startPose: override, stopOnText: string }
  function Sim(cfg, seed, sketchSrc, opts) {
    this.cfg = cfg; this.seed = seed; this.opts = opts || {};
    this.arena = SIM.makeArena(cfg, seed);
    this.rng = SIM.makeRng(SIM.subSeed(seed, 'noise'));
    var s = this.opts.startPose || this.arena.start;
    this.pose = { x: s.x, y: s.y, theta: s.theta };
    this.vel = { vx: 0, vy: 0, wz: 0 };
    this.t_us = 0;
    this.pins = {};
    this.wheels = SIM.wheelsFromPins(cfg, this.pins);
    this.turnGain = SIM.turnGain(cfg.otv);
    this.log = [];            // {t, kind:'print'|'event', text, line}
    this.lineBuf = '';
    this.trace = [{ x: this.pose.x, y: this.pose.y }];
    this.lastTraceT = 0;
    this.done = false; this.outcome = null; this.detail = '';
    this.maxX = this.pose.x;
    this.onRumbleNow = false; this.onLogNow = false;
    this.missionPose = null;   // pose when the sketch prints "Doing the mission!"
    this.lastPing = null;      // last ultrasonic shot, for drawing
    // slip noise
    this.slip = { LF: 1, LB: 1, RF: 1, RB: 1 }; this.nextSlipT = 0;
    this.rumbleVy = 0; this.rumbleWz = 0; this.nextRumbleT = 0;
    // vision
    this.visionSamples = []; this.nextVisionT = 0; this.dropoutUntil = -1;
    this.invisibleSince = null;
    // stuck detection
    this.progressRef = { x: this.pose.x, y: this.pose.y, theta: this.pose.theta, t: 0 };
    // ultrasonic
    this.trigPin = SIM.pinNumber(cfg.ultrasonic.trig_pin);
    this.echoPin = SIM.pinNumber(cfg.ultrasonic.echo_pin);
    this.pendingEcho = null;
    this.trigHighSince = null;

    this.error = null;
    try {
      this.prog = SIM.parseSketch(sketchSrc);
      this.shim = SIM.makeShim(this);
      this.interp = new SIM.Interpreter(this.prog, this.shim, cfg.arduino);
      this.gen = this.interp.run();
    } catch (e) {
      this.finish('sketch error', e.message);
    }
    this.waitUntil = 0;
    this.sampleVision();   // first vision frame at t = 0
  }

  // ----- pins -----
  Sim.prototype.pin = function (n) {
    if (!this.pins[n]) this.pins[n] = { mode: 'INPUT', level: 0, pwm: 0 };
    return this.pins[n];
  };
  Sim.prototype.pinMode = function (n, mode) {
    var p = this.pin(n);
    p.mode = mode === 1 ? 'OUTPUT' : mode === 2 ? 'INPUT_PULLUP' : 'INPUT';
    this.pinsChanged();
  };
  Sim.prototype.digitalWrite = function (n, v) {
    var p = this.pin(n);
    var old = p.level;
    p.level = v; p.pwm = v ? 255 : 0;   // digitalWrite also turns PWM off on the real AVR
    if (p.mode !== 'OUTPUT') p.mode = v ? 'INPUT_PULLUP' : 'INPUT';  // writing to an input toggles the pull-up
    // Ultrasonic trigger: the HC-SR04 fires on the falling edge after >= 10 us HIGH
    if (n === this.trigPin) {
      if (v && !old && p.mode === 'OUTPUT') this.trigHighSince = this.t_us;
      if (!v && old && this.trigHighSince !== null) {
        if (this.t_us - this.trigHighSince >= 10) this.fireUltrasonic();
        this.trigHighSince = null;
      }
    }
    this.pinsChanged();
  };
  Sim.prototype.setPwm = function (n, x) {
    var p = this.pin(n); p.pwm = x; p.level = x > 0 ? 1 : 0; this.pinsChanged();
  };
  Sim.prototype.digitalRead = function (n) { var p = this.pin(n); return p.mode === 'INPUT_PULLUP' ? 1 : p.level; };
  Sim.prototype.analogRead = function (n) { return 0; };
  Sim.prototype.pinsChanged = function () { this.wheels = SIM.wheelsFromPins(this.cfg, this.pins); this.velDirty = true; };

  // ----- printing / events -----
  Sim.prototype.printOut = function (text, newline, src) {
    this.lineBuf += text;
    if (newline) {
      var line = (src ? '[' + src + '] ' : '') + this.lineBuf;
      this.lineBuf = '';
      this.addLog('print', line);
      if (!this.ledPose && /Reading LEDs/.test(line)) {
        this.ledPose = { x: this.pose.x, y: this.pose.y, theta: this.pose.theta, t: this.t_us / 1e6 };
      }
      if (!this.missionPose && /Doing the mission!/.test(line)) {
        this.missionPose = { x: this.pose.x, y: this.pose.y, theta: this.pose.theta, t: this.t_us / 1e6 };
      }
      if (this.opts.stopOnText && line.indexOf(this.opts.stopOnText) >= 0) this.finish('stopped', 'reached print "' + this.opts.stopOnText + '"');
      var sp = this.cfg.run.stop_on_print;
      if (sp && line.indexOf(sp) >= 0) this.finish('stage complete', line);
    }
  };
  Sim.prototype.event = function (text) { this.addLog('event', text); };
  Sim.prototype.addLog = function (kind, text) {
    this.logSeq = (this.logSeq || 0) + 1;
    var entry = { seq: this.logSeq, t: this.t_us / 1e6, kind: kind, text: text, line: this.interp ? this.interp.line : 0,
      x: this.pose.x, y: this.pose.y, theta: this.pose.theta };
    if (this.opts.record !== false || kind === 'event') this.log.push(entry);
    if (this.log.length > 20000) this.log.splice(0, 5000);
  };

  // ----- vision system -----
  Sim.prototype.sampleVision = function () {
    var V = this.cfg.vision, t = this.t_us;
    var visible = true;
    if (V.dropouts_on) {
      if (t < this.dropoutUntil) visible = false;
      else if (this.rng.next() < V.dropout_rate_per_s / V.update_hz) {
        this.dropoutUntil = t + (-Math.log(1 - this.rng.next()) * V.dropout_mean_s) * 1e6;
        visible = false;
      }
    }
    var P = this.pose;
    if (P.x < 0 || P.x > this.arena.W || P.y < 0 || P.y > this.arena.H) visible = false;
    var mf = this.cfg.otv.marker_forward || 0;   // the vision system sees the marker, not the center
    var s = { t: t, visible: visible,
      x: P.x + mf * Math.cos(P.theta) + V.pos_noise_m * this.rng.gauss(),
      y: P.y + mf * Math.sin(P.theta) + V.pos_noise_m * this.rng.gauss(),
      theta: wrapAngle(P.theta + V.theta_noise_rad * this.rng.gauss()) };
    this.visionSamples.push(s);
    if (this.visionSamples.length > 200) this.visionSamples.shift();
    this.nextVisionT = t + 1e6 / V.update_hz;
  };
  // What getX/getY/getTheta see right now: the newest frame that is at least latency old
  Sim.prototype.visionRead = function () {
    var cutoff = this.t_us - this.cfg.vision.latency_ms * 1000;
    for (var i = this.visionSamples.length - 1; i >= 0; i--) {
      var s = this.visionSamples[i];
      if (s.t <= cutoff) return s.visible ? s : null;
    }
    return null;   // nothing old enough yet (first fraction of a second)
  };

  // ----- ultrasonic -----
  Sim.prototype.ultrasonicPose = function () {
    var U = this.cfg.ultrasonic, P = this.pose, O = this.cfg.otv;
    var side = U.side === 'left' ? 1 : -1;
    var c = Math.cos(P.theta), s = Math.sin(P.theta);
    var fx = U.mount_forward, fy = side * O.width / 2;
    return { x: P.x + fx * c - fy * s, y: P.y + fx * s + fy * c, a: P.theta + side * Math.PI / 2 };
  };
  Sim.prototype.fireUltrasonic = function () {
    var U = this.cfg.ultrasonic, sp = this.ultrasonicPose();
    var half = U.beam_angle_deg * Math.PI / 360, best = { d: Infinity, what: 'nothing' };
    for (var k = -3; k <= 3; k++) {
      var r = SIM.castRay(this.arena, this.cfg, sp.x, sp.y, sp.a + half * k / 3);
      if (r.d < best.d) best = r;
    }
    var dcm = best.d * 100;
    var width;
    if (!isFinite(dcm) || dcm > U.max_range_cm) width = U.no_echo_us;
    else {
      dcm = Math.max(U.min_range_cm, dcm + U.noise_cm * this.rng.gauss());
      width = 2 * dcm / U.sound_cm_per_us;
    }
    this.pendingEcho = { start: this.t_us + 460, width: Math.round(width) };
    this.lastPing = { x: sp.x, y: sp.y, a: sp.a, d: Math.min(best.d, U.max_range_cm / 100), what: best.what, t: this.t_us,
      widthUs: Math.round(width) };
    this.event('ultrasonic ping: sees ' + best.what + ' at ' + (isFinite(best.d) ? (best.d * 100).toFixed(1) + ' cm' : 'no echo') +
      ' -> echo ' + Math.round(width) + ' us');
  };
  Sim.prototype.pulseIn = function (pin, state, timeoutUs) {
    var e = this.pendingEcho;
    if (pin === this.echoPin && e && state === 1) {
      this.pendingEcho = null;
      if (this.t_us <= e.start) {
        var waitUs = e.start - this.t_us + e.width;
        if (waitUs > timeoutUs) return { waitUs: timeoutUs, value: 0 };   // pulse not finished in time -> 0
        return { waitUs: waitUs, value: e.width };
      }
    }
    return { waitUs: timeoutUs, value: 0 };   // no pulse: wait for the timeout, return 0
  };

  // ----- main stepping -----
  Sim.prototype.advanceTo = function (targetUs) {
    var guard = 0;
    while (!this.done && this.t_us < targetUs) {
      if (this.waitUntil > this.t_us) {
        // Physics steps sit on a fixed time grid (and split only where the sketch acts), so the
        // result is identical no matter how the page chunks time (1x, 50x, step, batch trials).
        var grid = this.cfg.run.physics_dt_ms * 1000;
        var gridNext = (Math.floor(this.t_us / grid) + 1) * grid;
        this.physics(Math.min(this.waitUntil, gridNext) - this.t_us);
      } else {
        var r;
        try { r = this.gen.next(); }
        catch (e) { this.finish('sketch error', e.message); break; }
        if (r.done) { this.finish('sketch ended', 'program ended'); break; }
        this.waitUntil = this.t_us + r.value.us;
        if (++guard > 5e6) { this.finish('sketch error', 'sketch made no progress'); break; }
      }
    }
  };
  Sim.prototype.advance = function (dtUs) { this.advanceTo(this.t_us + dtUs); };

  // Run until the sketch moves to a different line (for the "step line" button)
  Sim.prototype.stepLine = function () {
    var start = this.interp ? this.interp.line : 0, limit = this.t_us + 60e6;
    while (!this.done && this.interp.line === start && this.t_us < limit) this.advance(1000);
  };

  Sim.prototype.physics = function (dtUs) {
    var cfg = this.cfg, dt = dtUs / 1e6, P = this.pose;
    // re-draw slip noise every 100 ms
    if (this.t_us >= this.nextSlipT) {
      var sd = cfg.otv.slip_noise, rng = this.rng, sl = this.slip;
      SIM.WHEELS.forEach(function (w) { sl[w] = Math.max(0, 1 + sd * rng.gauss()); });
      this.nextSlipT = this.t_us + 100000;
      this.velDirty = true;
    }
    var corners = SIM.rectCorners(P.x, P.y, P.theta, cfg.otv.length, cfg.otv.width);
    var rum = SIM.onRumble(this.arena, corners), lg = SIM.onLog(this.arena, corners);
    if (rum !== this.onRumbleNow || lg !== this.onLogNow) this.velDirty = true;
    this.onRumbleNow = rum; this.onLogNow = lg;
    if (this.onRumbleNow && this.t_us >= this.nextRumbleT) {
      this.rumbleVy = cfg.otv.rumble_lateral_drift_sd * this.rng.gauss();
      this.rumbleWz = cfg.otv.rumble_yaw_drift_sd * this.rng.gauss();
      this.nextRumbleT = this.t_us + 200000;
      this.velDirty = true;
    }
    // Only recompute wheel->body velocity when something changed (pins, slip, terrain)
    if (this.velDirty !== false) {
      this.vel = SIM.otvVelocity(cfg.otv, this.wheels, this.slip,
        { log: this.onLogNow, rumble: this.onRumbleNow, rumbleVy: this.rumbleVy, rumbleWz: this.rumbleWz }, this.turnGain);
      this.velDirty = false;
    }
    var v = this.vel;
    var thMid = P.theta + v.wz * dt / 2;
    P.x += (v.vx * Math.cos(thMid) - v.vy * Math.sin(thMid)) * dt;
    P.y += (v.vx * Math.sin(thMid) + v.vy * Math.cos(thMid)) * dt;
    P.theta = wrapAngle(P.theta + v.wz * dt);
    this.t_us += dtUs;

    while (this.t_us >= this.nextVisionT) this.sampleVision();

    if (this.t_us - this.lastTraceT >= 100000) {
      this.trace.push({ x: P.x, y: P.y }); this.lastTraceT = this.t_us;
      if (this.trace.length > 20000) this.trace.splice(0, 1);
    }
    if (P.x > this.maxX) this.maxX = P.x;
    this.checkEnd();
  };

  Sim.prototype.checkEnd = function () {
    var cfg = this.cfg, P = this.pose, R = cfg.run, t = this.t_us / 1e6;
    var corners = SIM.rectCorners(P.x, P.y, P.theta, cfg.otv.length, cfg.otv.width);
    var hit = SIM.checkCollision(this.arena, cfg, corners);
    if (hit) { this.finish('collision', 'hit ' + hit); return; }
    // Goal: the WHOLE OTV is through the limbo (every corner past the limbo's far side), no collisions.
    var Lb = cfg.arena.limbo, throughX = Lb.x + Lb.wall_thickness / 2;
    var minCornerX = Math.min(corners[0][0], corners[1][0], corners[2][0], corners[3][0]);
    if (minCornerX > throughX && !this.reachedGoal) {
      this.reachedGoal = true;
      this.event('whole OTV is through the limbo (back at x = ' + minCornerX.toFixed(3) + ') at t=' + t.toFixed(1) + ' s');
      if (R.stop_on_goal) { this.finish('reached goal', 'whole OTV through the limbo, back at x = ' + minCornerX.toFixed(3) + ', center (' + P.x.toFixed(3) + ', ' + P.y.toFixed(3) + ')'); return; }
    }
    // vision lost?
    var vis = this.visionRead() !== null;
    if (!vis && t > 1) {
      if (this.invisibleSince === null) this.invisibleSince = t;
      else if (t - this.invisibleSince >= R.lost_vision_s) { this.finish('lost vision', 'marker not visible for ' + R.lost_vision_s + ' s'); return; }
    } else this.invisibleSince = null;
    // stuck: no real movement for stuck_window_s
    // Progress = moved stuck_min_move_m OR turned stuck_min_turn_rad since the last progress.
    var dx = P.x - this.progressRef.x, dy = P.y - this.progressRef.y;
    var dth = Math.abs(wrapAngle(P.theta - (this.progressRef.theta === undefined ? P.theta : this.progressRef.theta)));
    if (Math.hypot(dx, dy) > R.stuck_min_move_m || dth > (R.stuck_min_turn_rad || 0.3)) this.progressRef = { x: P.x, y: P.y, theta: P.theta, t: t };
    else if (t - this.progressRef.t >= R.stuck_window_s) {
      var spinning = Math.abs(this.vel.wz) > 0.01;
      this.finish('stuck', 'moved less than ' + (R.stuck_min_move_m * 100) + ' cm and turned less than ' + (R.stuck_min_turn_rad || 0.3) + ' rad in ' + R.stuck_window_s + ' s' +
        (spinning ? ' (spinning in place)' : '') + ', sketch at line ' + (this.interp ? this.interp.line : '?'));
      return;
    }
    if (t >= R.timeout_s) this.finish('timeout', 'ran ' + R.timeout_s + ' s');
  };

  Sim.prototype.finish = function (outcome, detail) {
    if (this.done) return;
    // "never left landing zone" replaces timeout/stuck when the OTV never got past x = 0.8
    if ((outcome === 'timeout' || outcome === 'stuck') && this.maxX < this.cfg.arena.landing_end_x)
      detail = outcome + ': ' + detail, outcome = 'never left landing zone';
    this.done = true; this.outcome = outcome; this.detail = detail;
    this.endPose = { x: this.pose.x, y: this.pose.y, theta: this.pose.theta };
    this.endLine = this.interp ? this.interp.line : 0;
    this.endStack = this.interp ? this.interp.callStack() : '';
    this.addLog('event', 'RUN ENDED: ' + outcome.toUpperCase() + ' - ' + detail + ' (t=' + (this.t_us / 1e6).toFixed(1) + ' s, line ' + this.endLine + ')');
  };

  // Lateral offset of the OTV from the site, measured in the OTV's own frame:
  // +left / -right of its heading, and +ahead / -behind.
  SIM.siteOffset = function (pose, site) {
    var dx = pose.x - site.x, dy = pose.y - site.y;          // OTV center minus site center (world)
    var c = Math.cos(pose.theta), s = Math.sin(pose.theta);
    return { ahead: dx * c + dy * s,      // + = OTV center is past the site along its heading
             left: -dx * s + dy * c,      // + = OTV center is to the LEFT of the site (OTV's view)
             dist: Math.hypot(dx, dy) };
  };

  // Run a whole trial with no drawing. Returns a summary.
  SIM.runHeadless = function (cfg, seed, src, opts) {
    var sim = new Sim(cfg, seed, src, Object.assign({ record: false }, opts || {}));
    var chunk = 1e6;
    while (!sim.done) sim.advance(chunk);
    return sim;
  };

  SIM.Sim = Sim;
})();
