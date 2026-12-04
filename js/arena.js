// arena.js
// Builds a random arena from a seed (same seed = same arena), following the PDF rules,
// plus the geometry helpers: OTV footprint, collisions, and ultrasonic ray casting.
var SIM = (typeof SIM !== 'undefined') ? SIM : {};

(function () {
  // ---------- arena generation ----------
  SIM.makeArena = function (cfg, seed) {
    var A = cfg.arena;
    var rng = SIM.makeRng(SIM.subSeed(seed, 'arena'));
    var coin = rng.next();   // always drawn, so a seed's obstacles stay the same whatever start_square says
    var startAtA = A.start_square === 'A' ? true : A.start_square === 'B' ? false : coin < 0.5;
    var start = startAtA ? A.squareA : A.squareB;
    var siteSq = startAtA ? A.squareB : A.squareA;
    // mission site within 50 mm of the exact square (uniform inside a 50 mm circle)
    var r = A.site_jitter * Math.sqrt(rng.next()), ang = rng.uniform(-Math.PI, Math.PI);
    var site = { x: siteSq.x + r * Math.cos(ang), y: siteSq.y + r * Math.sin(ang) };
    // Start heading: (0, pi) at the top square, (-pi, 0) at the bottom square
    var heading = startAtA ? rng.uniform(0, Math.PI) : rng.uniform(-Math.PI, 0);
    if (heading === 0) heading = startAtA ? 1e-3 : -1e-3;

    // Obstacles: pick 3 different rows; 2 go in one column, 1 in the other.
    var rows = A.obstacle_rows_y.slice();
    for (var i = rows.length - 1; i > 0; i--) { var j = rng.int(i + 1); var tmp = rows[i]; rows[i] = rows[j]; rows[j] = tmp; }
    rows = rows.slice(0, 3);
    var doubleCol = rng.int(2);
    var obstacles = [];
    for (var k = 0; k < 3; k++) {
      var col = k < 2 ? doubleCol : 1 - doubleCol;
      obstacles.push({ x: A.obstacle_columns_x[col], y: rows[k], w: A.obstacle_size_x, h: A.obstacle_size_y,
        col: col + 1, row: A.obstacle_rows_y.indexOf(rows[k]) + 1, kind: 'solid' });
    }
    // The rumble is never in the OTV's start row
    var startRow = nearestRow(A.obstacle_rows_y, start.y);
    var candidates = obstacles.filter(function (o) { return o.y !== startRow; });
    candidates[rng.int(candidates.length)].kind = 'rumble';
    obstacles.sort(function (a, b) { return a.y - b.y; });

    var L = A.limbo;
    // The solid part of the site. Its LED face points at the start; the OTV may reach site_front_overhang over that face.
    var ss = A.site_size || 0, oh = A.site_front_overhang || 0, toStart = start.y > site.y ? 1 : -1;
    var siteBox = { x: site.x, y: site.y - toStart * oh / 2, w: ss, h: Math.max(0, ss - oh), kind: 'mission site' };
    var limboWalls = [
      { x: L.x, y: L.y0 + L.wall_width / 2, w: L.wall_thickness, h: L.wall_width, kind: 'limbo wall' },
      { x: L.x, y: L.y1 - L.wall_width / 2, w: L.wall_thickness, h: L.wall_width, kind: 'limbo wall' }
    ];
    var limboRod = { x: L.x, y: (L.y0 + L.y1) / 2, w: L.rod_diameter, h: (L.y1 - L.y0) - 2 * L.wall_width, kind: 'limbo rod' };
    var log = { x: A.log.x, y: (A.log.y0 + A.log.y1) / 2, w: 2 * A.log.radius, h: A.log.y1 - A.log.y0, kind: 'log' };

    return {
      seed: seed, startAtA: startAtA, start: { x: start.x, y: start.y, theta: heading },
      site: site, siteBox: siteBox, siteSquare: siteSq, obstacles: obstacles, limboWalls: limboWalls, limboRod: limboRod, log: log,
      W: A.width, H: A.height
    };
  };

  function nearestRow(rows, y) {
    var best = rows[0];
    rows.forEach(function (r) { if (Math.abs(r - y) < Math.abs(best - y)) best = r; });
    return best;
  }

  SIM.describeArena = function (ar) {
    var s = 'Start ' + (ar.startAtA ? 'A' : 'B') + ' (' + ar.start.x.toFixed(2) + ', ' + ar.start.y.toFixed(2) +
      '), heading ' + ar.start.theta.toFixed(2) + ' rad. Site at (' + ar.site.x.toFixed(3) + ', ' + ar.site.y.toFixed(3) + '). ';
    s += 'Obstacles: ' + ar.obstacles.map(function (o) {
      return (o.kind === 'rumble' ? 'RUMBLE' : 'solid') + ' col ' + o.col + ' (x=' + o.x + ') row y=' + o.y;
    }).join('; ');
    return s;
  };

  // ---------- geometry ----------
  // Corners of a rectangle of size (len along heading, wid across) centred at (x, y), rotated by th
  SIM.rectCorners = function (x, y, th, len, wid) {
    var c = Math.cos(th), s = Math.sin(th), hl = len / 2, hw = wid / 2;
    return [[hl, hw], [-hl, hw], [-hl, -hw], [hl, -hw]].map(function (p) {
      return [x + p[0] * c - p[1] * s, y + p[0] * s + p[1] * c];
    });
  };
  SIM.boxCorners = function (b) {
    if (b._corners) return b._corners;   // static objects never move: cache
    return b._corners = [[b.x - b.w / 2, b.y - b.h / 2], [b.x + b.w / 2, b.y - b.h / 2], [b.x + b.w / 2, b.y + b.h / 2], [b.x - b.w / 2, b.y + b.h / 2]];
  };

  // Separating Axis Test for two convex polygons: true if they overlap
  function bbox(P) {
    if (P._bb) return P._bb;
    var x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
    for (var i = 0; i < P.length; i++) {
      var px = P[i][0], py = P[i][1];
      if (px < x0) x0 = px; if (py < y0) y0 = py;
      if (px > x1) x1 = px; if (py > y1) y1 = py;
    }
    P._bb = [x0, y0, x1, y1];
    return P._bb;
  }
  SIM.polysOverlap = function (P, Q) {
    // quick reject with bounding boxes (makes batch trials much faster); boxes are cached on the arrays
    var a = bbox(P), b = bbox(Q);
    if (a[2] < b[0] || b[2] < a[0] || a[3] < b[1] || b[3] < a[1]) return false;
    var polys = [P, Q];
    for (var pi = 0; pi < 2; pi++) {
      var poly = polys[pi];
      for (var i = 0; i < poly.length; i++) {
        var a = poly[i], b = poly[(i + 1) % poly.length];
        var nx = b[1] - a[1], ny = a[0] - b[0];
        var minP = Infinity, maxP = -Infinity, minQ = Infinity, maxQ = -Infinity;
        P.forEach(function (p) { var d = p[0] * nx + p[1] * ny; minP = Math.min(minP, d); maxP = Math.max(maxP, d); });
        Q.forEach(function (p) { var d = p[0] * nx + p[1] * ny; minQ = Math.min(minQ, d); maxQ = Math.max(maxQ, d); });
        if (maxP < minQ || maxQ < minP) return false;
      }
    }
    return true;
  };

  // What does the footprint hit? Returns a description string or null.
  SIM.checkCollision = function (ar, cfg, corners) {
    for (var i = 0; i < corners.length; i++) {
      var p = corners[i];
      if (p[0] < 0) return 'arena wall (left, x=0)';
      if (p[0] > ar.W) return 'arena wall (right, x=4)';
      if (p[1] < 0) return 'arena wall (bottom, y=0)';
      if (p[1] > ar.H) return 'arena wall (top, y=2)';
    }
    for (var j = 0; j < ar.obstacles.length; j++) {
      var o = ar.obstacles[j];
      if (o.kind === 'solid' && SIM.polysOverlap(corners, SIM.boxCorners(o)))
        return 'solid obstacle (column ' + o.col + ' x=' + o.x + ', row y=' + o.y + ')';
    }
    if (cfg.arena.site_solid && ar.siteBox && ar.siteBox.w > 0 && SIM.polysOverlap(corners, SIM.boxCorners(ar.siteBox)))
      return 'mission site';
    for (var k = 0; k < ar.limboWalls.length; k++) {
      if (SIM.polysOverlap(corners, SIM.boxCorners(ar.limboWalls[k]))) return 'limbo side wall';
    }
    if (cfg.otv.height >= cfg.arena.limbo.clearance && SIM.polysOverlap(corners, SIM.boxCorners(ar.limboRod)))
      return 'limbo rod (OTV ' + (cfg.otv.height * 100).toFixed(1) + ' cm tall, clearance ' + (cfg.arena.limbo.clearance * 100).toFixed(1) + ' cm)';
    return null;
  };

  SIM.onRumble = function (ar, corners) {
    return ar.obstacles.some(function (o) { return o.kind === 'rumble' && SIM.polysOverlap(corners, SIM.boxCorners(o)); });
  };
  SIM.onLog = function (ar, corners) { return SIM.polysOverlap(corners, SIM.boxCorners(ar.log)); };

  // Ray vs axis-aligned box: distance along the ray, or Infinity
  function rayBox(ox, oy, dx, dy, b) {
    var x0 = b.x - b.w / 2, x1 = b.x + b.w / 2, y0 = b.y - b.h / 2, y1 = b.y + b.h / 2;
    var tmin = -Infinity, tmax = Infinity;
    if (Math.abs(dx) < 1e-12) { if (ox < x0 || ox > x1) return Infinity; }
    else { var t1 = (x0 - ox) / dx, t2 = (x1 - ox) / dx; tmin = Math.max(tmin, Math.min(t1, t2)); tmax = Math.min(tmax, Math.max(t1, t2)); }
    if (Math.abs(dy) < 1e-12) { if (oy < y0 || oy > y1) return Infinity; }
    else { var t3 = (y0 - oy) / dy, t4 = (y1 - oy) / dy; tmin = Math.max(tmin, Math.min(t3, t4)); tmax = Math.min(tmax, Math.max(t3, t4)); }
    if (tmax < Math.max(tmin, 0)) return Infinity;
    return tmin >= 0 ? tmin : Infinity;   // starting inside a box: treat as no echo
  }

  // Distance (m) from (ox, oy) along angle a to the first thing the ultrasonic can see
  SIM.castRay = function (ar, cfg, ox, oy, a) {
    var dx = Math.cos(a), dy = Math.sin(a), best = Infinity, what = 'nothing';
    if (cfg.arena.walls_seen_by_ultrasonic) {
      if (dx > 1e-9) { var t = (ar.W - ox) / dx; if (t < best) { best = t; what = 'right wall'; } }
      if (dx < -1e-9) { var t2 = -ox / dx; if (t2 < best) { best = t2; what = 'left wall'; } }
      if (dy > 1e-9) { var t3 = (ar.H - oy) / dy; if (t3 < best) { best = t3; what = 'top wall'; } }
      if (dy < -1e-9) { var t4 = -oy / dy; if (t4 < best) { best = t4; what = 'bottom wall'; } }
    }
    ar.obstacles.forEach(function (o) {
      if (o.kind === 'rumble' && !cfg.arena.rumble_seen_by_ultrasonic) return;
      var d = rayBox(ox, oy, dx, dy, o);
      if (d < best) { best = d; what = o.kind + ' obstacle (col ' + o.col + ', row y=' + o.y + ')'; }
    });
    if (ar.siteBox && ar.siteBox.w > 0) {
      var ds = rayBox(ox, oy, dx, dy, ar.siteBox);
      if (ds < best) { best = ds; what = 'mission site'; }
    }
    ar.limboWalls.forEach(function (w) {
      var d = rayBox(ox, oy, dx, dy, w);
      if (d < best) { best = d; what = 'limbo wall'; }
    });
    return { d: best, what: what };
  };
})();
