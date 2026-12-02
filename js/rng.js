// rng.js
// Seeded random numbers, so the same seed always gives the same arena and the same noise.
var SIM = (typeof SIM !== 'undefined') ? SIM : {};

// mulberry32: tiny, fast, good enough for a simulator.
SIM.makeRng = function (seed) {
  var a = (seed >>> 0) || 1;
  var rng = {
    next: function () {            // uniform in [0, 1)
      a = (a + 0x6D2B79F5) >>> 0;
      var t = a;
      t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    },
    uniform: function (lo, hi) { return lo + (hi - lo) * rng.next(); },
    int: function (n) { return Math.floor(rng.next() * n); },   // 0..n-1
    gauss: function () {          // standard normal (Box-Muller)
      var u = 1 - rng.next(), v = rng.next();
      return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
    }
  };
  return rng;
};

// Turn (seed, "stream name") into an independent seed, so arena layout and
// sensor noise use different random streams from the same seed.
SIM.subSeed = function (seed, name) {
  var h = (seed >>> 0) ^ 0x9E3779B9;
  for (var i = 0; i < name.length; i++) {
    h = Math.imul(h ^ name.charCodeAt(i), 0x01000193) >>> 0;
  }
  return h >>> 0;
};
