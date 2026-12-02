// otv.js
// How the four mecanum wheels move the OTV body.
//
// Plain-words version:
// 1. The pins tell each wheel: drive forward, drive backward, brake (both IN pins equal),
//    or coast (enable pin at 0), and how hard (PWM 0-255).
// 2. Each wheel "wants" a rolling speed. The weak front-right wheel only reaches
//    front_right_efficiency of what it is told (plus small random slip on every wheel).
// 3. Four wheels, but the body only has three ways to move (forward, sideways, turn).
//    When the wheels disagree, the body does the motion that fits all four wheels best
//    (least squares). That is the standard mecanum model, and it is why one weak wheel
//    causes BOTH sideways slide and yaw.
// 4. Speeds are scaled with your measured numbers: speed_at_255 for driving, and
//    turn_rate_at_ref for spinning.
var SIM = (typeof SIM !== 'undefined') ? SIM : {};

(function () {
  var WHEELS = ['LF', 'LB', 'RF', 'RB'];
  SIM.WHEELS = WHEELS;

  // Wheel positions and roller directions.
  // Body frame: +x forward, +y left. A wheel's rolling speed is
  //   s = vx - wz*py + t*(vy + wz*px),  t = +1 or -1 depending on its roller direction.
  // Standard "X" layout: FL t=-1, FR t=+1, RL t=+1, RR t=-1.
  function wheelRows(otv) {
    var lx = otv.wheel_lx, ly = otv.wheel_ly;
    var pos = { LF: [lx, ly], RF: [lx, -ly], LB: [-lx, ly], RB: [-lx, -ly] };
    var tX = { LF: -1, RF: 1, LB: 1, RB: -1 };
    var rows = {};
    WHEELS.forEach(function (w) {
      var t = otv.roller_layout === 'O' ? -tX[w] : tX[w];
      var px = pos[w][0], py = pos[w][1];
      rows[w] = [1, t, t * px - py];
    });
    return rows;
  }

  // Solve 3x3 linear system M v = b (Gaussian elimination)
  function solve3(M, b) {
    var A = [M[0].concat([b[0]]), M[1].concat([b[1]]), M[2].concat([b[2]])];
    for (var c = 0; c < 3; c++) {
      var piv = c;
      for (var r = c + 1; r < 3; r++) if (Math.abs(A[r][c]) > Math.abs(A[piv][c])) piv = r;
      var tmp = A[c]; A[c] = A[piv]; A[piv] = tmp;
      if (Math.abs(A[c][c]) < 1e-12) return [0, 0, 0];
      for (var r2 = 0; r2 < 3; r2++) {
        if (r2 === c) continue;
        var f = A[r2][c] / A[c][c];
        for (var k = c; k < 4; k++) A[r2][k] -= f * A[c][k];
      }
    }
    return [A[0][3] / A[0][0], A[1][3] / A[1][1], A[2][3] / A[2][2]];
  }

  // Weighted least squares: body twist (vx, vy, wz) in "wheel units" from wheel speeds s and weights w.
  // A small lambda acts like floor friction (no wheel driving => body stays still).
  function twistFromWheels(rows, s, w) {
    var lambda = 1e-3;
    var M = [[lambda, 0, 0], [0, lambda, 0], [0, 0, lambda * 0.01]], b = [0, 0, 0];
    WHEELS.forEach(function (name) {
      var J = rows[name], wi = w[name], si = s[name];
      for (var i = 0; i < 3; i++) {
        b[i] += wi * J[i] * si;
        for (var j = 0; j < 3; j++) M[i][j] += wi * J[i] * J[j];
      }
    });
    return solve3(M, b);
  }
  SIM.twistFromWheels = twistFromWheels;
  SIM.wheelRows = wheelRows;

  // Turn gain: your measured spin rate divided by what wheel geometry alone predicts.
  SIM.turnGain = function (otv) {
    var rows = wheelRows(otv), d = otv.turn_ref_pwm / 255;
    var s = { LF: -d, LB: -d, RF: d, RB: d }, w = { LF: 1, LB: 1, RF: 1, RB: 1 };
    var tw = twistFromWheels(rows, s, w);
    var geomRate = Math.abs(tw[2]) * otv.speed_at_255;
    return geomRate > 1e-9 ? otv.turn_rate_at_ref / geomRate : 1;
  };

  // wheels: {LF: {mode:'drive'|'brake'|'coast', s: -1..1}, ...}
  // noise: {LF: factor, ...} slip multipliers. env: {log: bool, rumble: bool, rumbleVy, rumbleWz}
  // Returns body-frame velocity {vx, vy, wz} (m/s, m/s, rad/s)
  SIM.otvVelocity = function (otv, wheels, noise, env, gain) {
    var rows = wheelRows(otv);
    var sIdeal = {}, sReal = {}, w = {};
    var anyDrive = false;
    WHEELS.forEach(function (name) {
      var cmd = wheels[name];
      w[name] = cmd.mode === 'coast' ? 0.02 : 1;
      sIdeal[name] = cmd.mode === 'drive' ? cmd.s : 0;
      if (cmd.mode === 'drive' && cmd.s !== 0) anyDrive = true;
      var eff = (name === 'RF' && otv.defect_on) ? otv.front_right_efficiency : 1;
      sReal[name] = sIdeal[name] * eff * (noise ? noise[name] : 1);
    });
    if (!anyDrive) return { vx: 0, vy: 0, wz: 0, anyDrive: false };
    var t0 = twistFromWheels(rows, sIdeal, w);   // what the wheels are told to do
    var t1 = twistFromWheels(rows, sReal, w);    // what they actually do
    var V = otv.speed_at_255;
    var defectYaw = t1[2] - t0[2];
    var yawModel = otv.defect_yaw_model;
    var wz = gain * t0[2] + (yawModel === 'none' ? 0 : yawModel === 'measured' ? gain * defectYaw : defectYaw);
    var out = { vx: t1[0] * V, vy: t1[1] * V, wz: wz * V, anyDrive: true };
    if (env && env.log) { var f = otv.log_climb_speed_factor; out.vx *= f; out.vy *= f; out.wz *= f; }
    if (env && env.rumble) {
      var g = otv.rumble_speed_factor; out.vx *= g; out.vy *= g; out.wz *= g;
      out.vy += env.rumbleVy; out.wz += env.rumbleWz;
    }
    return out;
  };

  // Read the 4 H-bridge channels from the pin states.
  // pins[n] = {mode:'INPUT'|'OUTPUT'|'INPUT_PULLUP', level:0|1, pwm:0..255}
  SIM.wheelsFromPins = function (cfg, pins) {
    var out = {};
    WHEELS.forEach(function (name) {
      var wr = cfg.wiring[name];
      var en = pins[wr.en], a = pins[wr.in1], b = pins[wr.in2];
      // A pin that is not an OUTPUT does not drive the H-bridge input: it reads as LOW.
      var duty = (en && en.mode === 'OUTPUT') ? en.pwm : 0;
      var ia = (a && a.mode === 'OUTPUT') ? a.level : 0;
      var ib = (b && b.mode === 'OUTPUT') ? b.level : 0;
      if (duty === 0) { out[name] = { mode: 'coast', s: 0, duty: 0, ia: ia, ib: ib }; return; }
      if (ia === ib) { out[name] = { mode: 'brake', s: 0, duty: duty, ia: ia, ib: ib }; return; }
      var dir = (ia === 1 ? 1 : -1) * (cfg.otv.motor_polarity[name] || 1);
      out[name] = { mode: 'drive', s: dir * duty / 255, duty: duty, ia: ia, ib: ib };
    });
    return out;
  };
})();
