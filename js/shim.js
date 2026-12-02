// shim.js
// The fake Arduino + Enes100 library your sketch talks to.
// Each function behaves like the real one, including how long it takes:
//   delay(ms)            -> the world advances ms milliseconds (the OTV keeps moving!)
//   Enes100.getX/Y/Theta -> waits for the WiFi module, returns -1 if the marker is not visible
//   pulseIn              -> waits for the echo pulse (or its 1 s timeout) and returns microseconds
//   analogWrite          -> also sets the pin to OUTPUT (the real AVR core does this)
var SIM = (typeof SIM !== 'undefined') ? SIM : {};

(function () {
  var val = function (t, v) { return SIM.val(t, v); };

  // Mega pin names
  SIM.pinNumber = function (p) {
    if (typeof p === 'number') return p;
    var m = /^A(\d+)$/.exec(String(p));
    return m ? 54 + parseInt(m[1], 10) : parseInt(p, 10);
  };
  var MEGA_PWM = { 2: 1, 3: 1, 4: 1, 5: 1, 6: 1, 7: 1, 8: 1, 9: 1, 10: 1, 11: 1, 12: 1, 13: 1, 44: 1, 45: 1, 46: 1 };

  // Arduino Print formatting: floats get 2 decimals by default
  function fmt(r, digits) {
    if (!r) return '';
    if (r.t === 'str') return r.v;
    if (r.t === 'f') {
      var d = digits === undefined ? 2 : digits;
      if (isNaN(r.v)) return 'nan';
      if (!isFinite(r.v)) return 'inf';
      return r.v.toFixed(d);
    }
    if (digits !== undefined && r.t !== 'f') {   // print(x, BASE)
      if (digits === 16) return (r.v >>> 0).toString(16).toUpperCase();
      if (digits === 2) return (r.v >>> 0).toString(2);
    }
    return String(r.v);
  }

  SIM.makeShim = function (world) {
    var cfg = world.cfg;
    var C = {
      HIGH: val('i16', 1), LOW: val('i16', 0), INPUT: val('i16', 0), OUTPUT: val('i16', 1), INPUT_PULLUP: val('i16', 2),
      // #define PI 3.14159... is a double, and double == float on the Mega
      PI: val('f', Math.PI), HALF_PI: val('f', Math.PI / 2), TWO_PI: val('f', Math.PI * 2),
      DEG_TO_RAD: val('f', Math.PI / 180), RAD_TO_DEG: val('f', 180 / Math.PI),
      LED_BUILTIN: val('u8', 13), true: val('bool', 1), false: val('bool', 0),
      DEC: val('i16', 10), HEX: val('i16', 16), BIN: val('i16', 2),
      // Enes100 mission types (exact numbers do not matter for the sim)
      CRASH_SITE: val('i16', 0), DATA: val('i16', 1), MATERIAL: val('i16', 2), FIRE: val('i16', 3),
      WATER: val('i16', 4), SEED: val('i16', 5), HYDROGEN: val('i16', 6),
      // Hydrogen mission value names (placeholders)
      VOLTAGE: val('i16', 0), LED_COLOR: val('i16', 1)
    };
    for (var a = 0; a < 16; a++) C['A' + a] = val('u8', 54 + a);   // static const uint8_t A0 = 54 ...

    var ard = cfg.arduino;
    function wait(us) { return { us: Math.max(1, Math.round(us)) }; }

    var fns = {
      pinMode: function (pin, mode) { world.pinMode(pin.v, mode.v); },
      digitalWrite: function (pin, v) { world.digitalWrite(pin.v, v.v ? 1 : 0); },
      digitalRead: function (pin) { return val('i16', world.digitalRead(pin.v)); },
      analogWrite: function (pin, v) {
        // Copy of the AVR core: pinMode(OUTPUT), then 0 -> LOW, 255 -> HIGH, else PWM
        var p = pin.v, x = SIM.wrapType('i16', v.v);
        world.pinMode(p, 1);
        if (x <= 0) world.setPwm(p, 0);
        else if (x >= 255) world.setPwm(p, 255);
        else if (MEGA_PWM[p]) world.setPwm(p, x);
        else world.setPwm(p, x < 128 ? 0 : 255);
      },
      analogRead: function (pin) { return val('i16', world.analogRead(pin.v)); },
      delay: function* (ms) { var m = SIM.wrapType('u32', ms.v); if (m > 0) yield wait(m * 1000); },
      delayMicroseconds: function* (us) { var u = SIM.wrapType('u16', us.v); if (u > 0) yield wait(u); },
      millis: function () { return val('u32', Math.floor(world.t_us / 1000)); },
      micros: function () { return val('u32', Math.floor(world.t_us)); },
      pulseIn: function* (pin, state, timeout) {
        var to = timeout ? SIM.wrapType('u32', timeout.v) : ard.pulsein_timeout_us;
        var r = world.pulseIn(pin.v, state.v, to);
        yield wait(r.waitUs);
        return val('u32', r.value);
      },
      random: function (a, b) {
        var lo = b ? a.v : 0, hi = b ? b.v : a.v;
        if (hi <= lo) return val('i32', lo);
        return val('i32', lo + Math.floor(world.rng.next() * (hi - lo)));
      },
      randomSeed: function () { },
      map: function (x, inMin, inMax, outMin, outMax) {
        var d = (inMax.v - inMin.v); if (d === 0) return val('i32', -1);
        return val('i32', Math.trunc((x.v - inMin.v) * (outMax.v - outMin.v) / d) + outMin.v);
      },
      sin: function (x) { return val('f', Math.sin(x.v)); },
      cos: function (x) { return val('f', Math.cos(x.v)); },
      tan: function (x) { return val('f', Math.tan(x.v)); },
      atan2: function (y, x) { return val('f', Math.atan2(y.v, x.v)); },
      sqrt: function (x) { return val('f', Math.sqrt(x.v)); },
      pow: function (x, y) { return val('f', Math.pow(x.v, y.v)); },
      fabs: function (x) { return val('f', Math.abs(x.v)); },
      floor: function (x) { return val('f', Math.floor(x.v)); },
      ceil: function (x) { return val('f', Math.ceil(x.v)); }
    };

    function enesGet(which) {
      return function* () {
        yield wait(ard.enes_call_latency_ms * 1000);   // ask the WiFi module, wait for the answer
        var p = world.visionRead();
        if (!p) return val('f', -1);                    // marker not visible -> -1, like the library
        return val('f', which === 'x' ? p.x : which === 'y' ? p.y : p.theta);
      };
    }
    function enesPrint(newline) {
      return function* (x, digits) {
        world.printOut(fmt(x, digits ? digits.v : undefined), newline);
        if (ard.enes_print_latency_ms > 0) yield wait(ard.enes_print_latency_ms * 1000);
      };
    }
    var Enes100 = {
      begin: function* () {
        world.event('Enes100.begin(): connecting...');
        yield wait(ard.enes_begin_ms * 1000);
      },
      getX: enesGet('x'), getY: enesGet('y'), getTheta: enesGet('theta'),
      isVisible: function* () {
        yield wait(ard.enes_call_latency_ms * 1000);
        return val('bool', world.visionRead() ? 1 : 0);
      },
      print: enesPrint(false),
      println: enesPrint(true),
      mission: function* (type, value) {
        world.event('MISSION message: type ' + fmt(type) + ', value ' + fmt(value));
        yield wait(ard.enes_print_latency_ms * 1000);
      },
      updateLocation: function* () { yield wait(ard.enes_call_latency_ms * 1000); }
    };
    function serialPrint(newline) {
      return function (x, digits) { world.printOut(fmt(x, digits ? digits.v : undefined), newline, 'Serial'); };
    }
    var Serial = {
      begin: function () { }, print: serialPrint(false), println: serialPrint(true),
      available: function () { return val('i16', 0); }, read: function () { return val('i16', -1); }
    };

    return {
      constants: C, fns: fns, objects: { Enes100: Enes100, Serial: Serial, Serial1: Serial },
      onWarn: function (w) { world.event('WARNING ' + w); },
      onLoopStart: function (n) { world.event('loop() pass #' + n + ' starts'); }
    };
  };
})();
