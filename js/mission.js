// mission.js
// Mission lineup test.
//  LEDs: only ONE of the 5 LEDs is lit. The OTV reads all 5 photoresistors and reports the color
//        of the brightest one. So the test is: for each color that could be lit, is the
//        photoresistor of that color the brightest one?
//  Arm:  do the probes land on the two fuel cell contact pads?
var SIM = (typeof SIM !== 'undefined') ? SIM : {};

(function () {
  // pose: OTV {x, y, theta}; site: {x, y} (site marker)
  SIM.missionLineup = function (cfg, pose, site) {
    var M = cfg.mission, O = cfg.otv;
    var c = Math.cos(pose.theta), s = Math.sin(pose.theta);
    var fwd = [c, s], left = [-s, c];
    function onOtv(f, l) { return { x: pose.x + f * fwd[0] + l * left[0], y: pose.y + f * fwd[1] + l * left[1] }; }

    // Photoresistors: on the back edge, left to right = White ... Blue
    var backF = -(O.length / 2 - M.sensor_back_inset);
    var n = M.sensor_names.length, mid = (n - 1) / 2;
    var sensors = M.sensor_names.map(function (name, i) {
      var p = onOtv(backF, (mid - i) * M.sensor_spacing);   // i=0 (White) is the leftmost
      p.name = name; return p;
    });
    // LEDs on the site, same order
    var phi = M.led_row_direction_deg * Math.PI / 180, u = [Math.cos(phi), Math.sin(phi)];
    var cx = site.x + M.led_row_center.dx, cy = site.y + M.led_row_center.dy;
    var leds = M.sensor_names.map(function (name, i) {
      return { name: name, x: cx + (i - mid) * M.led_spacing * u[0], y: cy + (i - mid) * M.led_spacing * u[1] };
    });

    // Brightness of one photoresistor from the lit LED: 1 / (d^2 + h^2).
    // d = top-down distance, h = light_height (keeps it finite when right on top of the LED).
    var h2 = M.light_height * M.light_height;
    var cases = leds.map(function (L, k) {
      var r = sensors.map(function (sp) { return 1 / (Math.pow(sp.x - L.x, 2) + Math.pow(sp.y - L.y, 2) + h2); });
      var best = 0;
      r.forEach(function (v, i) { if (v > r[best]) best = i; });
      var other = Math.max.apply(null, r.filter(function (v, i) { return i !== k; }));
      // margin: how much brighter the right photoresistor is than the brightest wrong one (negative = wrong answer)
      return { lit: L.name, brightest: sensors[best].name, correct: best === k, margin: (r[k] - other) / r[k] };
    });
    // Where the photoresistor row sits relative to the LED row (middle sensor vs middle LED)
    var mi = Math.floor(mid), ddx = sensors[mi].x - leds[mi].x, ddy = sensors[mi].y - leds[mi].y;
    var sideways = ddx * u[0] + ddy * u[1];          // along the LED row
    var gap = Math.abs(-ddx * u[1] + ddy * u[0]);     // straight out from the LED face

    // ---- Servo arm with probes, and the two fuel cell contact pads (3D: x, y and height z) ----
    var pads = SIM.padPositions(cfg, site);
    var pivot = onOtv(M.arm_pivot.forward, M.arm_pivot.left);
    pivot.z = M.arm_pivot.height;
    var probes = (M.arm_probes && M.arm_probes.length) ? M.arm_probes : [{ at: M.arm_length, drop: 0, pad: M.arm_target_pad }];
    var half = (cfg.arena.site_size || 0.2) / 2;
    var probeRes = probes.map(function (p) {
      var e = SIM.armPoint(cfg, pose, pivot, M.servo_to_deg, p.at, p.drop);
      var P = pads[p.pad] || pads.front;
      var dx = e.x - P.x, dy = e.y - P.y, dz = e.z - P.z;
      var along = Math.abs(dx * P.n[0] + dy * P.n[1]), across = Math.abs(-dx * P.n[1] + dy * P.n[0]);
      var dist = Math.hypot(dx, dy, dz);
      var overPad = along <= M.pad_size_along / 2 && across <= M.pad_size_across / 2;
      var intoBox = e.z < M.pad_height - 0.005 && Math.abs(e.x - site.x) < half && Math.abs(e.y - site.y) < half;
      return { pad: p.pad, end: e, dist: dist, above: dz, overPad: overPad, intoBox: intoBox,
        pass: dist <= M.arm_tolerance && overPad && !intoBox };
    });
    var tip = SIM.armPoint(cfg, pose, pivot, M.servo_to_deg, M.arm_length, 0);
    var rest = SIM.armPoint(cfg, pose, pivot, M.servo_from_deg, M.arm_length, 0);
    // Highest point of arm + probes while resting at servo_from_deg (shown only; the limbo check uses otv.height)
    var restTop = Math.max(pivot.z, rest.z);
    probes.forEach(function (p) {
      restTop = Math.max(restTop, SIM.armPoint(cfg, pose, pivot, M.servo_from_deg, p.at, p.drop).z,
        SIM.armPoint(cfg, pose, pivot, M.servo_from_deg, p.at, 0).z);
    });

    return {
      sensors: sensors, leds: leds, cases: cases, sideways: sideways, gap: gap,
      allCorrect: cases.every(function (c) { return c.correct; }),
      minMargin: Math.min.apply(null, cases.map(function (c) { return c.margin; })),
      arm: { pivot: pivot, tip: tip, tipStart: rest, pads: pads, probes: probeRes,
        err: Math.max.apply(null, probeRes.map(function (r) { return r.dist; })),
        pass: probeRes.every(function (r) { return r.pass; }), restTop: restTop,
        solve: SIM.solveArm(cfg, pose, site) },
      offset: SIM.siteOffset(pose, site)
    };
  };

  // Pad centers on top of the fuel cell. "Front" = the half on the LED side.
  SIM.padPositions = function (cfg, site) {
    var M = cfg.mission;
    var nx = M.led_row_center.dx, ny = M.led_row_center.dy, nl = Math.hypot(nx, ny);
    if (nl < 1e-9) { nx = 0; ny = 1; nl = 1; }
    nx /= nl; ny /= nl;
    var off = M.pad_gap / 2 + M.pad_size_along / 2;
    function pad(sign) {
      var cx = site.x + sign * off * nx, cy = site.y + sign * off * ny;
      var a = M.pad_size_along / 2, c = M.pad_size_across / 2;
      var corners = [[a, c], [-a, c], [-a, -c], [a, -c]].map(function (p) {
        return [cx + p[0] * nx - p[1] * ny, cy + p[0] * ny + p[1] * nx];
      });
      return { x: cx, y: cy, z: M.pad_height, n: [nx, ny], corners: corners };
    }
    return { front: pad(1), back: pad(-1) };
  };

  // A point on the arm 'at' meters from the pivot, plus a rigid probe 'drop' meters long that
  // sticks out of the arm at a right angle (straight down when the arm is level).
  //  vertical:   arm angle below horizontal = servo + arm_offset_deg; it reaches toward arm_zero_dir_deg
  //  horizontal: the arm swings flat; 0 deg points toward arm_zero_dir_deg; probes hang straight down
  SIM.armPoint = function (cfg, pose, pivot, servoDeg, at, drop) {
    var M = cfg.mission, base = pose.theta + M.arm_zero_dir_deg * Math.PI / 180;
    if (M.arm_plane === 'vertical') {
      var a = (servoDeg + M.arm_offset_deg) * Math.PI / 180;
      var r = at * Math.cos(a) - drop * Math.sin(a);
      return { x: pivot.x + r * Math.cos(base), y: pivot.y + r * Math.sin(base), z: pivot.z - at * Math.sin(a) - drop * Math.cos(a) };
    }
    var h = base + servoDeg * Math.PI / 180;
    return { x: pivot.x + at * Math.cos(h), y: pivot.y + at * Math.sin(h), z: pivot.z - drop };
  };

  // Calculator (vertical arm, both pads): from where the OTV stopped, with the arm at
  // arm_touch_angle_deg below horizontal when the servo is at servo_to_deg, where must the two
  // probes sit on the arm and how long must they be so each one lands on the middle of its pad?
  SIM.solveArm = function (cfg, pose, site) {
    var M = cfg.mission, pads = SIM.padPositions(cfg, site);
    var c = Math.cos(pose.theta), s = Math.sin(pose.theta);
    var px = pose.x + M.arm_pivot.forward * c - M.arm_pivot.left * s;
    var py = pose.y + M.arm_pivot.forward * s + M.arm_pivot.left * c;
    var base = pose.theta + M.arm_zero_dir_deg * Math.PI / 180;
    var a = (M.arm_touch_angle_deg || 0) * Math.PI / 180;
    var D = M.arm_pivot.height - M.pad_height;                     // pads are this far below the pivot
    var probes = ['front', 'back'].map(function (k) {
      var P = pads[k], dx = P.x - px, dy = P.y - py;
      var R = dx * Math.cos(base) + dy * Math.sin(base);           // how far back along the arm line
      return { pad: k, reach: R, sideways: -dx * Math.sin(base) + dy * Math.cos(base),
        at: R * Math.cos(a) + D * Math.sin(a), drop: -R * Math.sin(a) + D * Math.cos(a) };
    });
    var length = Math.max(probes[0].at, probes[1].at) + 0.01;     // 1 cm past the last probe
    var offset = (M.arm_touch_angle_deg || 0) - M.servo_to_deg;
    var ra = (M.servo_from_deg + offset) * Math.PI / 180;
    var restTop = Math.max(M.arm_pivot.height, M.arm_pivot.height - length * Math.sin(ra));
    return { probes: probes, length: length, offset: offset, drop: D, ok: probes.every(function (p) { return p.drop >= 0; }),
      restTop: restTop };
  };

  // Slide the OTV sideways (keeping heading and distance) and see how many of the 5 colors
  // still read correctly, and the worst margin.
  SIM.missionSweep = function (cfg, pose, site) {
    var base = SIM.siteOffset(pose, site);
    var left = [-Math.sin(pose.theta), Math.cos(pose.theta)];
    var pts = [];
    for (var d = -0.04; d <= 0.04001; d += 0.001) {
      var shift = d - base.left;
      var p = { x: pose.x + shift * left[0], y: pose.y + shift * left[1], theta: pose.theta };
      var r = SIM.missionLineup(cfg, p, site);
      pts.push({ offset: d, correct: r.cases.filter(function (c) { return c.correct; }).length, minMargin: r.minMargin });
    }
    return { points: pts, actual: base.left };
  };
})();
