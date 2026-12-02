// interp.js
// Runs the parsed sketch like an Arduino Mega would, statement by statement.
//
// Key ideas (plain words):
// - Every value carries an Arduino type. int is 16-bit, long is 32-bit, and float AND double are
//   both 32-bit floats on the Mega. So `const int X = .4;` really stores 0, and `int` wraps at 32767.
// - The interpreter is a JavaScript "generator". Whenever the sketch spends time (delay(), pulseIn(),
//   waiting for the WiFi module, or just running statements), it pauses and tells the simulator
//   "advance the world by N microseconds". The world moves the OTV, then the sketch continues.
//   That is how a blocking sketch runs without freezing the page.
// - abs(), min(), max(), constrain(), sq(), round() are Arduino MACROS, so their argument is
//   evaluated more than once, exactly like on the real board (abs(getTheta()-a) calls getTheta twice).
var SIM = (typeof SIM !== 'undefined') ? SIM : {};

(function () {
  function wrap(t, v) {
    switch (t) {
      case 'f': return Math.fround(v);
      case 'bool': return v ? 1 : 0;
      case 'i8': return (Math.trunc(v) << 24) >> 24;
      case 'u8': return Math.trunc(v) & 0xFF;
      case 'i16': return (Math.trunc(v) << 16) >> 16;
      case 'u16': return Math.trunc(v) & 0xFFFF;
      case 'i32': return Math.trunc(v) | 0;
      case 'u32': return Math.trunc(v) >>> 0;
      default: return v;
    }
  }
  SIM.wrapType = wrap;

  function promote(t) { return (t === 'i8' || t === 'u8' || t === 'bool') ? 'i16' : t; }
  function common(a, b) {
    a = promote(a); b = promote(b);
    if (a === 'str' || b === 'str') return 'str';
    if (a === 'f' || b === 'f') return 'f';
    if (a === 'u32' || b === 'u32') return 'u32';
    if (a === 'i32' || b === 'i32') return 'i32';
    if (a === 'u16' || b === 'u16') return 'u16';
    return 'i16';
  }
  function val(t, v) { return { t: t, v: wrap(t, v) }; }
  SIM.val = val;

  // Arduino.h macros, written out as the C text they expand to.
  var MACROS = {
    abs: { params: ['x'], body: '((x)>0?(x):-(x))' },
    min: { params: ['a', 'b'], body: '((a)<(b)?(a):(b))' },
    max: { params: ['a', 'b'], body: '((a)>(b)?(a):(b))' },
    constrain: { params: ['amt', 'low', 'high'], body: '((amt)<(low)?(low):((amt)>(high)?(high):(amt)))' },
    sq: { params: ['x'], body: '((x)*(x))' },
    round: { params: ['x'], body: '((x)>=0?(long)((x)+0.5):(long)((x)-0.5))' },
    radians: { params: ['deg'], body: '((deg)*DEG_TO_RAD)' },
    degrees: { params: ['rad'], body: '((rad)*RAD_TO_DEG)' }
  };

  function parseExprText(text) {
    var prog = SIM.parseSketch('void __m__(){ __r__ = ' + text + '; }');
    return prog.funcs.__m__.body.body[0].e.value;
  }
  // Replace macro parameter names in a parsed macro body with the caller's argument trees.
  function substitute(node, map) {
    if (!node || typeof node !== 'object') return node;
    if (node.k === 'id' && map.hasOwnProperty(node.name)) return map[node.name];
    var out = Array.isArray(node) ? [] : {};
    for (var key in node) out[key] = substitute(node[key], map);
    return out;
  }
  function setLines(node, line) {
    if (!node || typeof node !== 'object') return;
    if (node.line !== undefined) node.line = line;
    for (var key in node) if (typeof node[key] === 'object') setLines(node[key], line);
  }

  function Signal(kind, value) { this.kind = kind; this.value = value; }

  function Interpreter(prog, shim, opts) {
    this.prog = prog;
    this.shim = shim;               // { constants, fns, objects }
    this.opts = opts || {};
    this.cost = this.opts.cpu_us_per_statement || 4;
    this.pending = 0;               // CPU microseconds not yet handed to the world
    this.globals = {};
    this.frames = [];               // call stack: [{fn, scopes:[{}], line}]
    this.line = 0;
    this.fn = '';
    this.loopCount = 0;
    this.warnings = [];
    this._macroCache = new WeakMap();
    this._defineCache = {};
  }

  Interpreter.prototype.warn = function (msg) {
    var w = 'line ' + this.line + ': ' + msg;
    if (this.warnings.indexOf(w) < 0) {
      this.warnings.push(w);
      if (this.shim.onWarn) this.shim.onWarn(w);
    }
  };

  // ---- time accounting ----
  Interpreter.prototype.tick = function* () {
    this.pending += this.cost;
    if (this.pending >= 1000) { var us = this.pending; this.pending = 0; yield { us: us }; }
  };
  Interpreter.prototype.flush = function* () {
    if (this.pending > 0) { var us = this.pending; this.pending = 0; yield { us: us }; }
  };

  // ---- variables ----
  Interpreter.prototype.lookup = function (name) {
    var f = this.frames[this.frames.length - 1];
    if (f) for (var i = f.scopes.length - 1; i >= 0; i--) if (f.scopes[i].hasOwnProperty(name)) return f.scopes[i][name];
    if (this.globals.hasOwnProperty(name)) return this.globals[name];
    return null;
  };

  Interpreter.prototype.declare = function* (decl, scope) {
    for (var i = 0; i < decl.vars.length; i++) {
      var d = decl.vars[i];
      var cell = { type: decl.type, isConst: decl.isConst, v: decl.type === 'str' ? '' : 0, name: d.name };
      if (d.isArray) {
        var n = 0;
        if (d.arraySize) n = (yield* this.ev(d.arraySize)).v;
        var items = d.init && d.init.k === 'arrinit' ? d.init.items : [];
        cell.arr = [];
        for (var j = 0; j < Math.max(n, items.length); j++) {
          cell.arr.push(j < items.length ? this.convert((yield* this.ev(items[j])), decl.type).v : 0);
        }
      } else if (d.init) {
        var r = yield* this.ev(d.init);
        cell.v = this.convert(r, decl.type).v;
      }
      scope[d.name] = cell;
    }
  };

  Interpreter.prototype.convert = function (r, t) {
    if (t === 'str') return { t: 'str', v: (r.t === 'str') ? r.v : String(r.v) };
    if (r.t === 'str') { this.warn('string used as a number'); return val(t, 0); }
    return val(t, r.v);
  };

  // ---- statements ----
  Interpreter.prototype.exec = function* (s) {
    switch (s.k) {
      case 'block': {
        var f = this.frames[this.frames.length - 1];
        f.scopes.push({});
        try {
          for (var i = 0; i < s.body.length; i++) {
            var sig = yield* this.exec(s.body[i]);
            if (sig) return sig;
          }
        } finally { f.scopes.pop(); }
        return null;
      }
      case 'empty': return null;
    }
    this.line = s.line; this.frames[this.frames.length - 1].line = s.line;
    yield* this.tick();
    switch (s.k) {
      case 'expr': yield* this.ev(s.e); return null;
      case 'decl': {
        var fr = this.frames[this.frames.length - 1];
        yield* this.declare(s, fr.scopes[fr.scopes.length - 1]);
        return null;
      }
      case 'if': {
        var c = yield* this.ev(s.cond);
        if (this.truthy(c)) return yield* this.exec(s.then);
        if (s.els) return yield* this.exec(s.els);
        return null;
      }
      case 'while': {
        for (;;) {
          this.line = s.line; this.frames[this.frames.length - 1].line = s.line;
          var wc = yield* this.ev(s.cond);
          if (!this.truthy(wc)) return null;
          var ws = yield* this.exec(s.body);
          if (ws) { if (ws.kind === 'break') return null; if (ws.kind === 'return') return ws; }
          yield* this.tick();
        }
      }
      case 'dowhile': {
        for (;;) {
          var ds = yield* this.exec(s.body);
          if (ds) { if (ds.kind === 'break') return null; if (ds.kind === 'return') return ds; }
          this.line = s.line;
          var dc = yield* this.ev(s.cond);
          if (!this.truthy(dc)) return null;
          yield* this.tick();
        }
      }
      case 'for': {
        var ff = this.frames[this.frames.length - 1];
        ff.scopes.push({});
        try {
          if (s.init) yield* this.exec(s.init);
          for (;;) {
            this.line = s.line;
            if (s.cond && !this.truthy(yield* this.ev(s.cond))) return null;
            var fs = yield* this.exec(s.body);
            if (fs) { if (fs.kind === 'break') return null; if (fs.kind === 'return') return fs; }
            if (s.update) yield* this.ev(s.update);
            yield* this.tick();
          }
        } finally { ff.scopes.pop(); }
      }
      case 'return': return new Signal('return', s.e ? (yield* this.ev(s.e)) : null);
      case 'break': return new Signal('break');
      case 'continue': return new Signal('continue');
    }
    throw new Error('line ' + s.line + ': cannot run statement ' + s.k);
  };

  Interpreter.prototype.truthy = function (r) { return r.t === 'str' ? r.v.length > 0 : r.v !== 0; };

  // ---- expressions ----
  Interpreter.prototype.ev = function* (e) {
    switch (e.k) {
      case 'num': {
        if (e.isFloat) return { t: 'f', v: Math.fround(parseFloat(e.text)) };   // double == float on AVR
        var n = /^0x/i.test(e.text) ? parseInt(e.text, 16) : (/^0[0-7]+$/.test(e.text) ? parseInt(e.text, 8) : parseInt(e.text, 10));
        var suf = e.suffix;
        if (suf.indexOf('U') >= 0 && suf.indexOf('L') >= 0) return val('u32', n);
        if (suf.indexOf('L') >= 0) return val(n <= 2147483647 ? 'i32' : 'u32', n);
        if (suf.indexOf('U') >= 0) return val(n <= 65535 ? 'u16' : 'u32', n);
        if (n <= 32767) return val('i16', n);
        if (n <= 2147483647) return val('i32', n);
        return val('u32', n);
      }
      case 'str': return { t: 'str', v: e.v };
      case 'chr': return val('i8', e.v);
      case 'bool': return val('bool', e.v);
      case 'id': {
        var cell = this.lookup(e.name);
        if (cell) {
          if (cell.arr) return { t: 'arr', cell: cell };
          return { t: cell.type, v: cell.v };
        }
        if (this.prog.defines.hasOwnProperty(e.name)) {
          if (!this._defineCache[e.name]) this._defineCache[e.name] = parseExprText(this.prog.defines[e.name]);
          return yield* this.ev(this._defineCache[e.name]);
        }
        var k = this.shim.constants[e.name];
        if (k) return { t: k.t, v: k.v };
        throw new Error('line ' + e.line + ': "' + e.name + '" is not declared');
      }
      case 'comma': yield* this.ev(e.a); return yield* this.ev(e.b);
      case 'cond': {
        var c = yield* this.ev(e.c);
        // C rule: both branches are converted to their common type
        var r = this.truthy(c) ? (yield* this.ev(e.a)) : (yield* this.ev(e.b));
        return r;
      }
      case 'cast': return this.convert(yield* this.ev(e.a), e.type);
      case 'unary': {
        var a = yield* this.ev(e.a);
        if (e.op === '!') return val('i16', this.truthy(a) ? 0 : 1);
        var pt = promote(a.t);
        if (e.op === '-') return val(pt, -a.v);
        if (e.op === '+') return val(pt, a.v);
        if (e.op === '~') return val(pt, ~a.v);
        break;
      }
      case 'bin': return yield* this.binary(e);
      case 'assign': return yield* this.assign(e);
      case 'preinc':
      case 'postinc': {
        var old = yield* this.ev(e.a);
        var nv = val(old.t, old.v + (e.op === '++' ? 1 : -1));
        this.store(e.a, nv, yield* this.indexOf(e.a));
        return e.k === 'preinc' ? nv : old;
      }
      case 'index': {
        var arr = yield* this.ev(e.obj);
        var idx = (yield* this.ev(e.idx)).v;
        if (arr.t !== 'arr') throw new Error('line ' + e.line + ': not an array');
        if (idx < 0 || idx >= arr.cell.arr.length) { this.warn('array index ' + idx + ' out of range (garbage on a real Arduino)'); return val(arr.cell.type, 0); }
        return { t: arr.cell.type, v: arr.cell.arr[idx] };
      }
      case 'call': return yield* this.call(e);
      case 'member': throw new Error('line ' + e.line + ': member "' + e.name + '" used without calling it');
    }
    throw new Error('line ' + e.line + ': cannot evaluate ' + e.k);
  };

  Interpreter.prototype.binary = function* (e) {
    var op = e.op;
    if (op === '&&') {
      var l = yield* this.ev(e.a);
      if (!this.truthy(l)) return val('i16', 0);
      return val('i16', this.truthy(yield* this.ev(e.b)) ? 1 : 0);
    }
    if (op === '||') {
      var l2 = yield* this.ev(e.a);
      if (this.truthy(l2)) return val('i16', 1);
      return val('i16', this.truthy(yield* this.ev(e.b)) ? 1 : 0);
    }
    var a = yield* this.ev(e.a), b = yield* this.ev(e.b);
    return this.applyOp(op, a, b);
  };

  Interpreter.prototype.applyOp = function (op, a, b) {
    var t = common(a.t, b.t);
    if (t === 'str') {
      if (op === '+') return { t: 'str', v: String(a.v) + String(b.v) };
      if (op === '==') return val('i16', a.v == b.v ? 1 : 0);
      if (op === '!=') return val('i16', a.v != b.v ? 1 : 0);
      this.warn('operator ' + op + ' on a string'); return val('i16', 0);
    }
    var x = wrap(t, a.v), y = wrap(t, b.v);
    switch (op) {
      case '+': return val(t, x + y);
      case '-': return val(t, x - y);
      case '*': return val(t, t === 'f' ? x * y : (t === 'i32' || t === 'u32') ? Math.imul(x, y) : x * y);
      case '/':
        if (t === 'f') return val(t, x / y);
        if (y === 0) { this.warn('integer division by zero'); return val(t, -1); }
        return val(t, Math.trunc(x / y));                  // C integer division truncates toward 0
      case '%':
        if (t === 'f') { this.warn('% on a float does not compile in C'); return val(t, x % y); }
        if (y === 0) { this.warn('modulo by zero'); return val(t, 0); }
        return val(t, x % y);
      case '<': return val('i16', x < y ? 1 : 0);
      case '>': return val('i16', x > y ? 1 : 0);
      case '<=': return val('i16', x <= y ? 1 : 0);
      case '>=': return val('i16', x >= y ? 1 : 0);
      case '==': return val('i16', x === y ? 1 : 0);
      case '!=': return val('i16', x !== y ? 1 : 0);
      case '&': return val(t, x & y);
      case '|': return val(t, x | y);
      case '^': return val(t, x ^ y);
      case '<<': return val(promote(a.t), wrap(promote(a.t), a.v) << b.v);
      case '>>': return val(promote(a.t), wrap(promote(a.t), a.v) >> b.v);
    }
    throw new Error('unknown operator ' + op);
  };

  Interpreter.prototype.indexOf = function* (target) {
    if (target.k === 'index') return (yield* this.ev(target.idx)).v;
    return null;
  };

  Interpreter.prototype.store = function (target, r, idx) {
    var name = target.k === 'index' ? target.obj.name : target.name;
    if (target.k !== 'id' && target.k !== 'index') throw new Error('line ' + target.line + ': cannot assign to this');
    var cell = this.lookup(name);
    if (!cell) throw new Error('line ' + target.line + ': "' + name + '" is not declared');
    if (cell.isConst) throw new Error('line ' + target.line + ': assignment to const "' + name + '"');
    var v = this.convert(r, cell.type).v;
    if (target.k === 'index') {
      if (idx < 0 || idx >= cell.arr.length) { this.warn('array write out of range (memory corruption on a real Arduino)'); return; }
      cell.arr[idx] = v;
    } else cell.v = v;
    return { t: cell.type, v: v };
  };

  Interpreter.prototype.assign = function* (e) {
    var idx = yield* this.indexOf(e.target);
    var r = yield* this.ev(e.value);
    if (e.op !== '=') {
      var cur = e.target.k === 'index' ? (function (self) {
        var c = self.lookup(e.target.obj.name); return { t: c.type, v: c.arr[idx] };
      })(this) : yield* this.ev(e.target);
      r = this.applyOp(e.op.slice(0, -1), cur, r);
    }
    return this.store(e.target, r, idx);
  };

  Interpreter.prototype.call = function* (e) {
    // Member call like Enes100.getX() or Serial.println()
    if (e.fn.k === 'member') {
      var objName = e.fn.obj.name;
      var obj = this.shim.objects[objName];
      if (!obj || !obj[e.fn.name]) throw new Error('line ' + e.line + ': ' + objName + '.' + e.fn.name + '() is not in the simulator shim');
      var margs = [];
      for (var i = 0; i < e.args.length; i++) margs.push(yield* this.ev(e.args[i]));
      yield* this.flush();
      return yield* this.runBuiltin(obj[e.fn.name], margs);
    }
    var name = e.fn.name;
    // User function from the sketch
    var f = this.prog.funcs[name];
    if (f) {
      var args = [];
      for (var j = 0; j < e.args.length; j++) args.push(yield* this.ev(e.args[j]));
      return yield* this.callUser(f, args);
    }
    // Arduino macro (argument evaluated more than once)
    if (MACROS[name]) {
      var exp = this._macroCache.get(e);
      if (!exp) {
        var m = MACROS[name], map = {};
        for (var p = 0; p < m.params.length; p++) map[m.params[p]] = e.args[p];
        var body = parseExprText(m.body);
        setLines(body, e.line);
        exp = substitute(body, map);
        this._macroCache.set(e, exp);
      }
      return yield* this.ev(exp);
    }
    var bf = this.shim.fns[name];
    if (!bf) throw new Error('line ' + e.line + ': function ' + name + '() is not defined (and not in the shim)');
    var bargs = [];
    for (var k = 0; k < e.args.length; k++) bargs.push(yield* this.ev(e.args[k]));
    yield* this.flush();
    return yield* this.runBuiltin(bf, bargs);
  };

  Interpreter.prototype.runBuiltin = function* (fn, args) {
    var r = fn.apply(null, args);
    if (r && typeof r.next === 'function') r = yield* r;   // generator: it may spend time
    return r || val('i16', 0);
  };

  Interpreter.prototype.callUser = function* (f, args) {
    var scope = {};
    for (var i = 0; i < f.params.length; i++) {
      var p = f.params[i];
      if (!p.name) continue;
      var a = args[i] || val('i16', 0);
      scope[p.name] = { type: p.type, v: this.convert(a, p.type).v, name: p.name };
    }
    if (this.frames.length > 200) throw new Error('stack overflow (too many nested calls)');
    this.frames.push({ fn: f.name, scopes: [scope], line: f.line });
    var callerFn = this.fn; this.fn = f.name;
    try {
      var sig = yield* this.exec(f.body);
      if (f.ret === 'void') return val('i16', 0);
      if (sig && sig.kind === 'return' && sig.value) return this.convert(sig.value, f.ret);
      this.warn(f.name + '() ended without return: value is garbage on a real Arduino (sim uses 0)');
      return val(f.ret, 0);
    } finally {
      this.frames.pop(); this.fn = callerFn;
      var top = this.frames[this.frames.length - 1];
      if (top) this.line = top.line;
    }
  };

  // Whole program: globals, setup() once, loop() forever.
  Interpreter.prototype.run = function* () {
    this.frames.push({ fn: '(globals)', scopes: [{}], line: 0 });
    for (var i = 0; i < this.prog.globals.length; i++) {
      this.line = this.prog.globals[i].line;
      yield* this.declare(this.prog.globals[i], this.globals);
    }
    this.frames.pop();
    if (!this.prog.funcs.setup || !this.prog.funcs.loop) throw new Error('sketch needs setup() and loop()');
    yield* this.callUser(this.prog.funcs.setup, []);
    for (;;) {
      this.loopCount++;
      if (this.shim.onLoopStart) this.shim.onLoopStart(this.loopCount);
      yield* this.callUser(this.prog.funcs.loop, []);
      yield* this.tick();
    }
  };

  Interpreter.prototype.callStack = function () {
    return this.frames.map(function (f) { return f.fn + ':' + f.line; }).join(' > ');
  };

  SIM.Interpreter = Interpreter;
})();
