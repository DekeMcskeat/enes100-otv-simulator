// render.js
// Draws the arena and the OTV on the canvas (top-down, origin bottom-left, y up).
var SIM = (typeof SIM !== 'undefined') ? SIM : {};

(function () {
  var COL = {
    landing: '#e7eefc', obstacle: '#f1f1ee', open: '#eef6ee', goal: '#fdf3e3',
    solid: '#3d4450', rumble: '#d98a1f', limbo: '#7a4f9e', log: '#8a5a2b',
    otv: 'rgba(40,110,200,0.25)', otvEdge: '#1f5fbf', trace: '#c0392b', ping: '#16a085',
    square: 'rgba(80,130,240,0.35)', site: '#1d3fa8', text: '#333'
  };

  function View(canvas, cfg) {
    this.c = canvas; this.ctx = canvas.getContext('2d'); this.cfg = cfg;
    this.margin = 22;
    this.resize();
  }
  View.prototype.resize = function () {
    var A = this.cfg.arena;
    this.s = (this.c.width - 2 * this.margin) / A.width;   // pixels per meter
    this.c.height = Math.round(A.height * this.s + 2 * this.margin);
  };
  // world (m) -> canvas (px)
  View.prototype.X = function (x) { return this.margin + x * this.s; };
  View.prototype.Y = function (y) { return this.c.height - this.margin - y * this.s; };
  View.prototype.toWorld = function (px, py) {
    return { x: (px - this.margin) / this.s, y: (this.c.height - this.margin - py) / this.s };
  };

  View.prototype.rect = function (x0, y0, x1, y1, fill, stroke) {
    var g = this.ctx;
    g.beginPath(); g.rect(this.X(x0), this.Y(y1), (x1 - x0) * this.s, (y1 - y0) * this.s);
    if (fill) { g.fillStyle = fill; g.fill(); }
    if (stroke) { g.strokeStyle = stroke; g.stroke(); }
  };
  View.prototype.poly = function (pts, fill, stroke, lw) {
    var g = this.ctx, self = this;
    g.beginPath();
    pts.forEach(function (p, i) { if (i) g.lineTo(self.X(p[0]), self.Y(p[1])); else g.moveTo(self.X(p[0]), self.Y(p[1])); });
    g.closePath();
    if (fill) { g.fillStyle = fill; g.fill(); }
    if (stroke) { g.lineWidth = lw || 1; g.strokeStyle = stroke; g.stroke(); g.lineWidth = 1; }
  };
  View.prototype.text = function (t, x, y, color, align, size) {
    var g = this.ctx; g.fillStyle = color || COL.text; g.font = (size || 11) + 'px system-ui, sans-serif';
    g.textAlign = align || 'left'; g.fillText(t, this.X(x), this.Y(y));
  };
  View.prototype.dot = function (x, y, r, fill, stroke) {
    var g = this.ctx; g.beginPath(); g.arc(this.X(x), this.Y(y), r, 0, 2 * Math.PI);
    if (fill) { g.fillStyle = fill; g.fill(); } if (stroke) { g.strokeStyle = stroke; g.stroke(); }
  };
  View.prototype.line = function (x0, y0, x1, y1, color, lw, dash) {
    var g = this.ctx; g.beginPath(); g.moveTo(this.X(x0), this.Y(y0)); g.lineTo(this.X(x1), this.Y(y1));
    g.strokeStyle = color; g.lineWidth = lw || 1; g.setLineDash(dash || []); g.stroke(); g.setLineDash([]); g.lineWidth = 1;
  };

  View.prototype.drawArena = function (ar) {
    var A = this.cfg.arena, g = this.ctx, self = this;
    g.clearRect(0, 0, this.c.width, this.c.height);
    this.rect(0, 0, A.landing_end_x, A.height, COL.landing);
    this.rect(A.landing_end_x, 0, A.obstacle_end_x, A.height, COL.obstacle);
    this.rect(A.obstacle_end_x, 0, A.open_end_x, A.height, COL.open);
    this.rect(A.open_end_x, 0, A.width, A.height, COL.goal);
    // grid every 0.5 m
    for (var x = 0.5; x < A.width; x += 0.5) this.line(x, 0, x, A.height, 'rgba(0,0,0,0.06)');
    for (var y = 0.5; y < A.height; y += 0.5) this.line(0, y, A.width, y, 'rgba(0,0,0,0.06)');
    this.line(A.goal_x, 0, A.goal_x, A.height, 'rgba(39,174,96,0.7)', 1, [6, 4]);
    this.text('goal: whole OTV past the limbo', A.goal_x + 0.02, 0.04, '#27ae60');
    ['Landing / mission', 'Obstacles', 'Open', 'Goal'].forEach(function (n, i) {
      var xs = [0, A.landing_end_x, A.obstacle_end_x, A.open_end_x];
      self.text(n, xs[i] + 0.03, A.height - 0.05, '#777');
    });
    // blue line + squares
    var sa = A.squareA, sb = A.squareB, h = A.square_size / 2;
    this.rect(sa.x - A.blue_line_width / 2, sb.y, sa.x + A.blue_line_width / 2, sa.y, 'rgba(60,110,230,0.5)');
    [['A', sa], ['B', sb]].forEach(function (q) {
      self.rect(q[1].x - h, q[1].y - h, q[1].x + h, q[1].y + h, COL.square, 'rgba(60,110,230,0.6)');
      self.text(q[0], q[1].x - h + 0.02, q[1].y + h - 0.06, '#1d3fa8', 'left', 13);
    });
    // mission site marker
    if (ar) {
      if (ar.siteBox && ar.siteBox.w > 0) this.poly(SIM.boxCorners(ar.siteBox), 'rgba(29,63,168,0.25)', COL.site, 2);
      this.dot(ar.site.x, ar.site.y, 6, '#fff', COL.site);
      this.dot(ar.site.x, ar.site.y, 2.5, COL.site);
      this.text('site', ar.site.x + 0.03, ar.site.y - 0.04, COL.site);
      ar.obstacles.forEach(function (o) {
        var c = SIM.boxCorners(o);
        if (o.kind === 'solid') self.poly(c, COL.solid);
        else {
          self.poly(c, 'rgba(217,138,31,0.35)', COL.rumble, 2);
          for (var yy = o.y - o.h / 2 + 0.03; yy < o.y + o.h / 2; yy += 0.04)
            self.line(o.x - o.w / 2, yy, o.x + o.w / 2, yy, COL.rumble);
          self.text('rumble', o.x, o.y, '#8a4b00', 'center');
        }
      });
      // log and limbo
      this.poly(SIM.boxCorners(ar.log), 'rgba(138,90,43,0.55)', COL.log);
      this.text('log (climb)', ar.log.x + 0.06, 0.5, COL.log);
      ar.limboWalls.forEach(function (w) { self.poly(SIM.boxCorners(w), COL.limbo); });
      this.poly(SIM.boxCorners(ar.limboRod), 'rgba(122,79,158,0.35)', COL.limbo);
      var cl = this.cfg.arena.limbo.clearance, ht = this.cfg.otv.height;
      this.text('limbo ' + (cl * 100).toFixed(1) + ' cm, OTV ' + (ht * 100).toFixed(1) + ' cm (margin ' +
        ((cl - ht) * 100).toFixed(1) + ' cm)', ar.limboRod.x - 0.04, 1.5, (cl - ht) > 0 ? COL.limbo : '#c0392b', 'right');
    }
    this.rect(0, 0, A.width, A.height, null, '#555');
  };

  View.prototype.drawTrace = function (trace, color) {
    if (!trace || trace.length < 2) return;
    var g = this.ctx, self = this;
    g.beginPath();
    trace.forEach(function (p, i) { if (i) g.lineTo(self.X(p.x), self.Y(p.y)); else g.moveTo(self.X(p.x), self.Y(p.y)); });
    g.strokeStyle = color || COL.trace; g.lineWidth = 1.5; g.stroke(); g.lineWidth = 1;
  };

  // OTV body, heading arrow, and wheel states (green = forward, red = backward, black = brake, grey = coast)
  View.prototype.drawOTV = function (pose, wheels, opts) {
    var O = this.cfg.otv, self = this; opts = opts || {};
    var corners = SIM.rectCorners(pose.x, pose.y, pose.theta, O.length, O.width);
    this.poly(corners, opts.fill || COL.otv, opts.edge || COL.otvEdge, 2);
    var c = Math.cos(pose.theta), s = Math.sin(pose.theta);
    this.line(pose.x, pose.y, pose.x + 0.22 * c, pose.y + 0.22 * s, opts.edge || COL.otvEdge, 2);
    var hx = pose.x + 0.22 * c, hy = pose.y + 0.22 * s;
    this.poly([[hx, hy], [hx - 0.05 * c + 0.03 * s, hy - 0.05 * s - 0.03 * c], [hx - 0.05 * c - 0.03 * s, hy - 0.05 * s + 0.03 * c]], opts.edge || COL.otvEdge);
    if (wheels) {
      var pos = { LF: [O.wheel_lx, O.wheel_ly], RF: [O.wheel_lx, -O.wheel_ly], LB: [-O.wheel_lx, O.wheel_ly], RB: [-O.wheel_lx, -O.wheel_ly] };
      SIM.WHEELS.forEach(function (w) {
        var p = pos[w], wx = pose.x + p[0] * c - p[1] * s, wy = pose.y + p[0] * s + p[1] * c;
        var m = wheels[w], col = m.mode === 'coast' ? '#aaa' : m.mode === 'brake' ? '#222' : (m.s > 0 ? '#27ae60' : '#e74c3c');
        var wc = SIM.rectCorners(wx, wy, pose.theta, 0.07, 0.03);
        self.poly(wc, col);
        if (w === 'RF' && O.defect_on) self.text('weak', wx, wy - 0.035, '#c0392b', 'center', 9);
      });
    }
  };

  View.prototype.drawPing = function (ping, now) {
    if (!ping) return;
    var age = (now - ping.t) / 1e6;
    if (age > 1.5) return;
    var a = Math.max(0.15, 1 - age / 1.5);
    var ex = ping.x + ping.d * Math.cos(ping.a), ey = ping.y + ping.d * Math.sin(ping.a);
    this.line(ping.x, ping.y, ex, ey, 'rgba(22,160,133,' + a + ')', 2, [4, 3]);
    this.dot(ex, ey, 3, 'rgba(22,160,133,' + a + ')');
  };

  View.prototype.drawVision = function (v) {
    if (!v) return;
    this.dot(v.x, v.y, 3, null, '#8e44ad');
    this.line(v.x, v.y, v.x + 0.1 * Math.cos(v.theta), v.y + 0.1 * Math.sin(v.theta), '#8e44ad', 1);
  };

  View.prototype.drawCross = function (x, y, color, label) {
    var d = 0.04;
    this.line(x - d, y - d, x + d, y + d, color, 3); this.line(x - d, y + d, x + d, y - d, color, 3);
    if (label) this.text(label, x + 0.05, y + 0.03, color, 'left', 11);
  };

  View.prototype.drawMission = function (r) {
    var self = this;
    var colors = { White: '#999', Red: '#e74c3c', Yellow: '#d4ac0d', Green: '#27ae60', Blue: '#2e86de' };
    r.leds.forEach(function (L) { self.dot(L.x, L.y, 5, colors[L.name] || '#000', '#000'); });
    r.sensors.forEach(function (S, i) {
      var ok = r.cases[i].correct;   // does this color read right when its LED is the lit one?
      self.line(S.x, S.y, r.leds[i].x, r.leds[i].y, ok ? '#27ae60' : 'rgba(192,57,43,0.6)', 1, [3, 3]);
      self.poly(SIM.rectCorners(S.x, S.y, 0, 0.012, 0.012), colors[S.name] || '#000', '#000');
    });
    var A = r.arm;
    this.line(A.pivot.x, A.pivot.y, A.tipStart.x, A.tipStart.y, 'rgba(0,0,0,0.25)', 2, [2, 2]);
    this.line(A.pivot.x, A.pivot.y, A.tip.x, A.tip.y, '#000', 3);
    this.dot(A.pivot.x, A.pivot.y, 3, '#000');
    ['front', 'back'].forEach(function (k) {
      var P = A.pads[k], pr = A.probes.filter(function (p) { return p.pad === k; })[0];
      self.poly(P.corners, pr ? (pr.pass ? 'rgba(39,174,96,0.6)' : 'rgba(200,120,40,0.7)') : 'rgba(200,120,40,0.35)', '#8a5a2b');
      self.text(k + ' pad', P.x + 0.035, P.y - 0.008, '#5a3a10', 'left', 9);
    });
    A.probes.forEach(function (p) { self.dot(p.end.x, p.end.y, 4, p.pass ? '#27ae60' : '#c0392b', '#000'); });
  };

  SIM.View = View;
  SIM.COLORS = COL;
})();
