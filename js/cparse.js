// cparse.js
// A small parser for the subset of Arduino C++ that ENES100 sketches use.
// It turns sketch text into a tree ("AST") that interp.js runs.
// It does NOT change your code: it only reads it. Every statement keeps its line number
// so the UI can show which line is running.
var SIM = (typeof SIM !== 'undefined') ? SIM : {};

(function () {
  // ---------- 1. Tokenizer: split text into words, numbers, symbols ----------
  var PUNCT = ['<<=', '>>=', '==', '!=', '<=', '>=', '&&', '||', '++', '--', '+=', '-=', '*=', '/=', '%=',
    '&=', '|=', '^=', '<<', '>>', '->', '::',
    '+', '-', '*', '/', '%', '=', '<', '>', '!', '~', '&', '|', '^', '?', ':', ';', ',', '.', '(', ')', '{', '}', '[', ']'];

  function tokenize(src) {
    var toks = [], i = 0, line = 1, n = src.length;
    var atLineStart = true;
    while (i < n) {
      var c = src[i];
      if (c === '\n') { line++; i++; atLineStart = true; continue; }
      if (c === ' ' || c === '\t' || c === '\r') { i++; continue; }
      // Preprocessor line (#include, #define ...). #define of simple constants is supported.
      if (c === '#' && atLineStart) {
        var end = src.indexOf('\n', i); if (end < 0) end = n;
        var text = src.slice(i, end);
        var m = /^#\s*define\s+([A-Za-z_]\w*)\s+(.+?)\s*$/.exec(text.replace(/\/\/.*$/, ''));
        if (m) toks.push({ k: 'define', name: m[1], body: m[2], line: line });
        i = end; continue;
      }
      atLineStart = false;
      if (c === '/' && src[i + 1] === '/') { while (i < n && src[i] !== '\n') i++; continue; }
      if (c === '/' && src[i + 1] === '*') {
        i += 2;
        while (i < n && !(src[i] === '*' && src[i + 1] === '/')) { if (src[i] === '\n') line++; i++; }
        i += 2; continue;
      }
      // numbers: 12, 0x1F, .4, 1.5e3, 10UL, 2.0f
      if (/[0-9]/.test(c) || (c === '.' && /[0-9]/.test(src[i + 1]))) {
        var s = i, isFloat = false;
        if (c === '0' && (src[i + 1] === 'x' || src[i + 1] === 'X')) {
          i += 2; while (/[0-9a-fA-F]/.test(src[i])) i++;
        } else {
          while (/[0-9]/.test(src[i])) i++;
          if (src[i] === '.') { isFloat = true; i++; while (/[0-9]/.test(src[i])) i++; }
          if (src[i] === 'e' || src[i] === 'E') {
            isFloat = true; i++; if (src[i] === '+' || src[i] === '-') i++; while (/[0-9]/.test(src[i])) i++;
          }
        }
        var body = src.slice(s, i), suf = '';
        while (/[uUlLfF]/.test(src[i])) { suf += src[i]; i++; }
        if (/f/i.test(suf) && !/^0x/i.test(body)) isFloat = true;
        toks.push({ k: 'num', text: body, suffix: suf.toUpperCase(), isFloat: isFloat, line: line });
        continue;
      }
      if (/[A-Za-z_]/.test(c)) {
        var s2 = i; while (i < n && /\w/.test(src[i])) i++;
        toks.push({ k: 'id', text: src.slice(s2, i), line: line }); continue;
      }
      if (c === '"' || c === "'") {
        var q = c, out = ''; i++;
        while (i < n && src[i] !== q) {
          if (src[i] === '\\') {
            i++; var e = src[i];
            out += e === 'n' ? '\n' : e === 't' ? '\t' : e === 'r' ? '\r' : e === '0' ? '\0' : e;
          } else out += src[i];
          i++;
        }
        i++;
        toks.push({ k: q === '"' ? 'str' : 'chr', text: out, line: line }); continue;
      }
      var p = null;
      for (var j = 0; j < PUNCT.length; j++) {
        if (src.substr(i, PUNCT[j].length) === PUNCT[j]) { p = PUNCT[j]; break; }
      }
      if (!p) throw new Error('Line ' + line + ': unexpected character "' + c + '"');
      toks.push({ k: 'p', text: p, line: line }); i += p.length;
    }
    toks.push({ k: 'eof', text: '<end>', line: line });
    return toks;
  }

  // ---------- 2. Types ----------
  // Arduino Mega (AVR): int = 16 bit, long = 32 bit, float = double = 32-bit float.
  var TYPE_WORDS = { 'const': 1, 'unsigned': 1, 'signed': 1, 'volatile': 1, 'static': 1, 'long': 1, 'int': 1, 'short': 1,
    'char': 1, 'float': 1, 'double': 1, 'void': 1, 'bool': 1, 'boolean': 1, 'byte': 1, 'word': 1, 'String': 1,
    'uint8_t': 1, 'int8_t': 1, 'uint16_t': 1, 'int16_t': 1, 'uint32_t': 1, 'int32_t': 1, 'size_t': 1, 'auto': 1 };

  // Turn a list of type words into one of: i8 u8 i16 u16 i32 u32 f bool void str
  function normType(words) {
    var w = words.filter(function (x) { return x !== 'const' && x !== 'volatile' && x !== 'static' && x !== 'signed'; });
    var uns = w.indexOf('unsigned') >= 0;
    w = w.filter(function (x) { return x !== 'unsigned'; });
    var b = w.join(' ');
    if (b === 'void') return 'void';
    if (b === 'float' || b === 'double' || b === 'long double') return 'f';
    if (b === 'bool' || b === 'boolean') return 'bool';
    if (b === 'char' || b === 'int8_t') return uns ? 'u8' : 'i8';
    if (b === 'byte' || b === 'uint8_t') return 'u8';
    if (b === 'long' || b === 'long int' || b === 'int32_t' || b === 'long long') return uns ? 'u32' : 'i32';
    if (b === 'uint32_t') return 'u32';
    if (b === 'word' || b === 'uint16_t' || b === 'size_t') return 'u16';
    if (b === 'String') return 'str';
    if (b === '' || b === 'int' || b === 'short' || b === 'short int' || b === 'int16_t') return uns ? 'u16' : 'i16';
    return 'i16';
  }

  // ---------- 3. Parser ----------
  function Parser(toks) { this.t = toks; this.i = 0; this.defines = {}; }
  Parser.prototype.peek = function (o) { return this.t[this.i + (o || 0)]; };
  Parser.prototype.next = function () { return this.t[this.i++]; };
  Parser.prototype.is = function (text, o) { var tk = this.peek(o); return tk && (tk.k === 'p' || tk.k === 'id') && tk.text === text; };
  Parser.prototype.eat = function (text) {
    var tk = this.next();
    if (tk.text !== text) throw new Error('Line ' + tk.line + ': expected "' + text + '" but found "' + tk.text + '"');
    return tk;
  };
  Parser.prototype.isTypeStart = function (o) { var tk = this.peek(o); return tk.k === 'id' && TYPE_WORDS[tk.text]; };

  Parser.prototype.parseType = function () {
    var words = [], isConst = false;
    while (this.peek().k === 'id' && TYPE_WORDS[this.peek().text]) {
      var w = this.next().text; if (w === 'const') isConst = true; words.push(w);
    }
    var ptr = false;
    while (this.is('*') || this.is('&')) { this.next(); ptr = true; }
    var t = normType(words);
    if (ptr && t === 'i8') t = 'str';   // char* -> string
    return { type: t, isConst: isConst, words: words.join(' ') };
  };

  Parser.prototype.parseProgram = function () {
    var prog = { globals: [], funcs: {}, defines: {} };
    while (this.peek().k !== 'eof') {
      var tk = this.peek();
      if (tk.k === 'define') { this.next(); prog.defines[tk.name] = tk.body; continue; }
      if (this.is(';')) { this.next(); continue; }
      var line = tk.line;
      var ty = this.parseType();
      var nameTok = this.next();
      if (nameTok.k !== 'id') throw new Error('Line ' + nameTok.line + ': expected a name, found "' + nameTok.text + '"');
      if (this.is('(')) {
        var params = this.parseParams();
        if (this.is(';')) { this.next(); continue; }    // prototype like: void forwardDrive();
        var body = this.parseBlock();
        prog.funcs[nameTok.text] = { name: nameTok.text, ret: ty.type, params: params, body: body, line: line };
      } else {
        var decl = this.parseDeclRest(ty, nameTok, line);
        prog.globals.push(decl);
      }
    }
    return prog;
  };

  Parser.prototype.parseParams = function () {
    this.eat('(');
    var ps = [];
    if (this.is('void') && this.is(')', 1)) { this.next(); }
    while (!this.is(')')) {
      var ty = this.parseType();
      var name = null;
      if (this.peek().k === 'id') name = this.next().text;
      if (this.is('[')) { this.next(); this.eat(']'); }
      if (this.is('=')) { this.next(); this.parseAssign(); }   // default args (rare)
      ps.push({ type: ty.type, name: name });
      if (this.is(',')) this.next();
    }
    this.eat(')');
    return ps;
  };

  // after "type name": [= expr] {, name [= expr]} ;
  Parser.prototype.parseDeclRest = function (ty, nameTok, line) {
    var vars = [];
    var name = nameTok;
    for (;;) {
      var size = null;
      if (this.is('[')) { this.next(); size = this.is(']') ? null : this.parseExpr(); this.eat(']'); }
      var init = null;
      if (this.is('=')) {
        this.next();
        if (this.is('{')) {  // array initializer
          this.next(); var items = [];
          while (!this.is('}')) { items.push(this.parseAssign()); if (this.is(',')) this.next(); }
          this.eat('}');
          init = { k: 'arrinit', items: items, line: name.line };
        } else init = this.parseAssign();
      }
      vars.push({ name: name.text, init: init, arraySize: size, isArray: size !== null || (init && init.k === 'arrinit') });
      if (this.is(',')) { this.next(); while (this.is('*')) this.next(); name = this.next(); continue; }
      break;
    }
    this.eat(';');
    return { k: 'decl', type: ty.type, isConst: ty.isConst, typeText: ty.words, vars: vars, line: line };
  };

  Parser.prototype.parseBlock = function () {
    var open = this.eat('{');
    var body = [];
    while (!this.is('}')) body.push(this.parseStmt());
    var close = this.eat('}');
    return { k: 'block', body: body, line: open.line, endLine: close.line };
  };

  Parser.prototype.parseStmt = function () {
    var tk = this.peek(), line = tk.line;
    if (this.is('{')) return this.parseBlock();
    if (this.is(';')) { this.next(); return { k: 'empty', line: line }; }
    if (tk.k === 'id') {
      switch (tk.text) {
        case 'if': {
          this.next(); this.eat('('); var c = this.parseExpr(); this.eat(')');
          var th = this.parseStmt(), el = null;
          if (this.is('else')) { this.next(); el = this.parseStmt(); }
          return { k: 'if', cond: c, then: th, els: el, line: line };
        }
        case 'while': {
          this.next(); this.eat('('); var wc = this.parseExpr(); this.eat(')');
          return { k: 'while', cond: wc, body: this.parseStmt(), line: line };
        }
        case 'do': {
          this.next(); var db = this.parseStmt(); this.eat('while'); this.eat('(');
          var dc = this.parseExpr(); this.eat(')'); this.eat(';');
          return { k: 'dowhile', cond: dc, body: db, line: line };
        }
        case 'for': {
          this.next(); this.eat('(');
          var init = null;
          if (this.is(';')) this.next();
          else if (this.isTypeStart()) { var fty = this.parseType(); init = this.parseDeclRest(fty, this.next(), line); }
          else { init = { k: 'expr', e: this.parseExpr(), line: line }; this.eat(';'); }
          var fc = this.is(';') ? null : this.parseExpr(); this.eat(';');
          var fu = this.is(')') ? null : this.parseExpr(); this.eat(')');
          return { k: 'for', init: init, cond: fc, update: fu, body: this.parseStmt(), line: line };
        }
        case 'return': {
          this.next(); var rv = this.is(';') ? null : this.parseExpr(); this.eat(';');
          return { k: 'return', e: rv, line: line };
        }
        case 'break': this.next(); this.eat(';'); return { k: 'break', line: line };
        case 'continue': this.next(); this.eat(';'); return { k: 'continue', line: line };
      }
      if (TYPE_WORDS[tk.text] && !(this.peek(1).k === 'p' && this.peek(1).text === '(')) {
        var ty = this.parseType();
        return this.parseDeclRest(ty, this.next(), line);
      }
    }
    var e = this.parseExpr(); this.eat(';');
    return { k: 'expr', e: e, line: line };
  };

  // ----- expressions (lowest to highest precedence) -----
  Parser.prototype.parseExpr = function () {
    var e = this.parseAssign();
    while (this.is(',')) { var l = this.next().line; e = { k: 'comma', a: e, b: this.parseAssign(), line: l }; }
    return e;
  };
  var ASSIGN = { '=': 1, '+=': 1, '-=': 1, '*=': 1, '/=': 1, '%=': 1, '&=': 1, '|=': 1, '^=': 1, '<<=': 1, '>>=': 1 };
  Parser.prototype.parseAssign = function () {
    var left = this.parseTernary();
    var tk = this.peek();
    if (tk.k === 'p' && ASSIGN[tk.text]) {
      this.next();
      return { k: 'assign', op: tk.text, target: left, value: this.parseAssign(), line: tk.line };
    }
    return left;
  };
  Parser.prototype.parseTernary = function () {
    var c = this.parseBin(0);
    if (this.is('?')) {
      var l = this.next().line; var a = this.parseAssign(); this.eat(':'); var b = this.parseAssign();
      return { k: 'cond', c: c, a: a, b: b, line: l };
    }
    return c;
  };
  var LEVELS = [['||'], ['&&'], ['|'], ['^'], ['&'], ['==', '!='], ['<', '>', '<=', '>='], ['<<', '>>'], ['+', '-'], ['*', '/', '%']];
  Parser.prototype.parseBin = function (lvl) {
    if (lvl >= LEVELS.length) return this.parseUnary();
    var left = this.parseBin(lvl + 1);
    for (;;) {
      var tk = this.peek();
      if (tk.k === 'p' && LEVELS[lvl].indexOf(tk.text) >= 0) {
        this.next();
        left = { k: 'bin', op: tk.text, a: left, b: this.parseBin(lvl + 1), line: tk.line };
      } else return left;
    }
  };
  Parser.prototype.parseUnary = function () {
    var tk = this.peek();
    if (tk.k === 'p') {
      if (tk.text === '!' || tk.text === '-' || tk.text === '+' || tk.text === '~') {
        this.next(); return { k: 'unary', op: tk.text, a: this.parseUnary(), line: tk.line };
      }
      if (tk.text === '++' || tk.text === '--') {
        this.next(); return { k: 'preinc', op: tk.text, a: this.parseUnary(), line: tk.line };
      }
      // cast: (int) x, (float) x
      if (tk.text === '(' && this.isTypeStart(1)) {
        this.next(); var ty = this.parseType(); this.eat(')');
        return { k: 'cast', type: ty.type, a: this.parseUnary(), line: tk.line };
      }
    }
    return this.parsePostfix();
  };
  Parser.prototype.parsePostfix = function () {
    var e = this.parsePrimary();
    for (;;) {
      var tk = this.peek();
      if (tk.k !== 'p') return e;
      if (tk.text === '(') {
        this.next(); var args = [];
        while (!this.is(')')) { args.push(this.parseAssign()); if (this.is(',')) this.next(); }
        this.eat(')');
        e = { k: 'call', fn: e, args: args, line: tk.line };
      } else if (tk.text === '.' || tk.text === '->') {
        this.next(); var name = this.next();
        e = { k: 'member', obj: e, name: name.text, line: tk.line };
      } else if (tk.text === '[') {
        this.next(); var idx = this.parseExpr(); this.eat(']');
        e = { k: 'index', obj: e, idx: idx, line: tk.line };
      } else if (tk.text === '++' || tk.text === '--') {
        this.next(); e = { k: 'postinc', op: tk.text, a: e, line: tk.line };
      } else return e;
    }
  };
  Parser.prototype.parsePrimary = function () {
    var tk = this.next();
    if (tk.k === 'num') return { k: 'num', text: tk.text, suffix: tk.suffix, isFloat: tk.isFloat, line: tk.line };
    if (tk.k === 'str') return { k: 'str', v: tk.text, line: tk.line };
    if (tk.k === 'chr') return { k: 'chr', v: tk.text.charCodeAt(0) || 0, line: tk.line };
    if (tk.k === 'id') {
      if (tk.text === 'true') return { k: 'bool', v: 1, line: tk.line };
      if (tk.text === 'false') return { k: 'bool', v: 0, line: tk.line };
      return { k: 'id', name: tk.text, line: tk.line };
    }
    if (tk.text === '(') { var e = this.parseExpr(); this.eat(')'); return e; }
    throw new Error('Line ' + tk.line + ': unexpected "' + tk.text + '"');
  };

  SIM.parseSketch = function (src) {
    var p = new Parser(tokenize(src));
    return p.parseProgram();
  };
  SIM.tokenizeSketch = tokenize;
})();
