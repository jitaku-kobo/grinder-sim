/* CNC 円筒研削盤の NC プログラム解析（一般的な CNC の書式。CNC 旋盤シミュレータの解析器を研削盤用に直したもの）
   プログラムを解析して、ブロック（行）ごとの動作リストに変換する。
   - X は直径値、Z は軸方向。U / W は X / Z の増分指令
   - 研削サイクル（プランジ G65 P9101・トラバース G65 P9102・ドレッシング G65 P9201）は、この機械のメーカーマクロという想定で、
     ここで動きに展開する（書式はこのシミュレータ独自）
   - 動作の座標はすべて「機械座標」{x(直径値), z}（砥石台・テーブルの位置）
   - プログラムの座標 → 機械座標 = プログラム + ワークシフト(G54〜G59) + 工具補正（形状＋摩耗、T□□○○ の ○○）
   - 計算の中では 2 次元の平面 { x: Z, y: 半径, z: 0 } で扱う（円弧・ノーズR補正を XY 平面と同じ式で解くため）
   - 単一形固定サイクル G90/G92/G94、複合形固定サイクル G70〜G76、ねじ切り G32、周速一定 G96、ノーズR補正 G41/G42、
     サブプログラム M98/M99、カスタムマクロ G65 に対応
   画面や three.js には依存しない（自己テストや別のシミュレーターで使い回せる）。 */
(function (global) {
  'use strict';

  const WORD_RE = /([A-Z])\s*([-+]?(?:\d+\.?\d*|\.\d+))/g;
  const TAU = Math.PI * 2;
  const MAX_BLOCKS = 300000;
  const MAX_MOVES = 400000;

  function parseLine(raw) {
    let comment = '';
    let s = raw.replace(/\(([^)]*)\)/g, (m, c) => { comment += c; return ' '; });
    const sc = s.indexOf(';');
    if (sc >= 0) { comment += s.slice(sc + 1); s = s.slice(0, sc); }
    s = s.toUpperCase();
    const words = [];
    WORD_RE.lastIndex = 0;
    let m;
    while ((m = WORD_RE.exec(s))) words.push({ L: m[1], v: parseFloat(m[2]), raw: m[2] });
    const leftover = s.replace(WORD_RE, '').replace(/[\s%\/]/g, '');
    return { words, comment: comment.trim(), leftover };
  }

  const cp = (p) => ({ x: p.x, y: p.y, z: p.z });
  const add = (p, o) => ({ x: p.x + o.x, y: p.y + o.y, z: (p.z || 0) + (o.z || 0) });
  // プログラムの座標 {x:直径, z} ⇔ 計算用の平面 {x:Z, y:半径}
  const toQ = (p) => ({ x: p.z, y: p.x / 2, z: 0 });
  const fromQ = (q) => ({ x: q.y * 2, z: q.x });
  const toM = (q, off) => ({ x: q.y * 2 + off.x, z: q.x + off.z });
  const distP = (a, b) => Math.hypot((a.x - b.x) / 2, a.z - b.z);

  /** 早送りの時間（台形の加減速）。D = 最も長く動く軸の移動量 mm（X は半径値）、v = mm/s、a = mm/s² */
  function rapidTime(D, v, a) {
    if (D <= 0 || v <= 0) return 0;
    const da = (v * v) / a;
    if (D >= da) return D / v + v / a;
    return 2 * Math.sqrt(D / a);
  }
  function rapidProgress(t, D, v, a) {
    const da = (v * v) / a;
    let vp = v;
    if (D < da) vp = Math.sqrt(D * a);
    const ta = vp / a, T = D >= da ? D / v + v / a : 2 * ta;
    if (t <= 0) return 0;
    if (t >= T) return D;
    if (t < ta) return 0.5 * a * t * t;
    if (t > T - ta) { const r = T - t; return D - 0.5 * a * r * r; }
    return 0.5 * a * ta * ta + vp * (t - ta);
  }

  // 仮想刃先番号 → ノーズの中心から仮想刃先へのずれ（平面 {x:Z, y:半径}、R = 1 のとき）。X が上・Z が右の向き
  const TIP = {
    0: [0, 0], 9: [0, 0],
    1: [1, 1], 2: [-1, 1], 3: [-1, -1], 4: [1, -1],
    5: [1, 0], 6: [0, 1], 7: [-1, 0], 8: [0, -1],
  };

  // ---------- 円弧（平面 {x:Z, y:半径}）----------
  // w = { I(Z 方向), J(半径方向), R }。G02 = 時計回り（X が上・Z が右に見て）
  function arcCenter(from, to, w, cw) {
    const a0 = from.x, b0 = from.y, a1 = to.x, b1 = to.y;
    let ca, cb;
    const useR = w.R !== undefined && w.I === undefined && w.J === undefined;
    if (useR) {
      const r = w.R, ar = Math.abs(r);
      const da = a1 - a0, db = b1 - b0, d = Math.hypot(da, db);
      if (d < 1e-9) return { err: tl('R指定では全円を指令できません') };
      if (d > 2 * ar + 1e-4) return { err: tl('PS0020 円弧の半径 R が小さすぎます（始点と終点の距離が直径より大きい）') };
      const h = Math.sqrt(Math.max(0, ar * ar - d * d / 4));
      let sgn = cw ? 1 : -1;
      if (r < 0) sgn = -sgn;
      ca = (a0 + a1) / 2 + sgn * h * db / d;
      cb = (b0 + b1) / 2 - sgn * h * da / d;
    } else {
      if (w.I === undefined && w.J === undefined) return { err: tl('円弧の中心（I・K）または半径 R がありません') };
      ca = a0 + (w.I || 0);
      cb = b0 + (w.J || 0);
    }
    const r0 = Math.hypot(a0 - ca, b0 - cb), r1 = Math.hypot(a1 - ca, b1 - cb);
    if (r0 < 1e-6) return { err: tl('円弧の中心が始点と一致しています') };
    if (Math.abs(r0 - r1) > Math.max(0.02, r0 * 0.002)) {
      return { err: tl('PS0020 円弧の終点が半径と合いません（始点側 R{0} / 終点側 R{1}）', r0.toFixed(3), r1.toFixed(3)) };
    }
    const full = Math.hypot(a1 - a0, b1 - b0) < 1e-6;
    return { ca, cb, r: r0, full };
  }
  function arcPts(from, to, ca, cb, cw, full) {
    const a0 = from.x, b0 = from.y, a1 = to.x, b1 = to.y;
    const r0 = Math.hypot(a0 - ca, b0 - cb), r1 = Math.hypot(a1 - ca, b1 - cb);
    const t0 = Math.atan2(b0 - cb, a0 - ca), t1 = Math.atan2(b1 - cb, a1 - ca);
    let sw = t1 - t0;
    if (cw) { if (full) sw = -TAU; else { while (sw >= -1e-12) sw -= TAU; if (sw < -TAU) sw += TAU; } }
    else { if (full) sw = TAU; else { while (sw <= 1e-12) sw += TAU; if (sw > TAU) sw -= TAU; } }
    const n = Math.min(3000, Math.max(4, Math.ceil(Math.max(Math.abs(sw) / (4 * Math.PI / 180), Math.abs(sw) * Math.max(r0, r1) / 0.5))));
    const pts = [];
    for (let i = 1; i <= n; i++) {
      if (i === n) { pts.push({ x: to.x, y: to.y, z: 0 }); break; }
      const t = i / n, ang = t0 + sw * t, rr = r0 + (r1 - r0) * t;
      pts.push({ x: ca + rr * Math.cos(ang), y: cb + rr * Math.sin(ang), z: 0 });
    }
    return { pts, sweep: sw };
  }

  // ---------- ノーズR補正（G41/G42）の計算（平面 {x:Z, y:半径}）----------
  const left = (t) => ({ x: -t.y, y: t.x });
  const unit = (x, y) => { const l = Math.hypot(x, y); return l < 1e-12 ? { x: 0, y: 0 } : { x: x / l, y: y / l }; };
  function tanAt(g, atEnd) {
    if (g.kind === 'line') return unit(g.b.x - g.a.x, g.b.y - g.a.y);
    const p = atEnd ? g.b : g.a;
    const u = unit(p.x - g.c.x, p.y - g.c.y);
    return g.cw ? { x: u.y, y: -u.x } : { x: -u.y, y: u.x };
  }
  function offPrim(g, side, r) {
    if (g.kind === 'line') {
      const t = tanAt(g, false), n = left(t);
      return { kind: 'line', p: { x: g.a.x + n.x * side * r, y: g.a.y + n.y * side * r }, d: t };
    }
    const R = g.R - side * r * (g.cw ? -1 : 1);
    return { kind: 'circle', c: g.c, R };
  }
  function interLL(p1, d1, p2, d2) {
    const den = d1.x * d2.y - d1.y * d2.x;
    if (Math.abs(den) < 1e-12) return [];
    const t = ((p2.x - p1.x) * d2.y - (p2.y - p1.y) * d2.x) / den;
    return [{ x: p1.x + d1.x * t, y: p1.y + d1.y * t }];
  }
  function interLC(p, d, c, R) {
    const fx = p.x - c.x, fy = p.y - c.y;
    const b = fx * d.x + fy * d.y, cc = fx * fx + fy * fy - R * R, disc = b * b - cc;
    if (disc < -1e-9) return [];
    const s = Math.sqrt(Math.max(0, disc));
    return [-b - s, -b + s].map((t) => ({ x: p.x + d.x * t, y: p.y + d.y * t }));
  }
  function interCC(c1, r1, c2, r2) {
    const dx = c2.x - c1.x, dy = c2.y - c1.y, d = Math.hypot(dx, dy);
    if (d < 1e-12 || d > r1 + r2 + 1e-9 || d < Math.abs(r1 - r2) - 1e-9) return [];
    const a = (r1 * r1 - r2 * r2 + d * d) / (2 * d), h = Math.sqrt(Math.max(0, r1 * r1 - a * a));
    const mx = c1.x + (a * dx) / d, my = c1.y + (a * dy) / d;
    return [{ x: mx + (h * -dy) / d, y: my + (h * dx) / d }, { x: mx - (h * -dy) / d, y: my - (h * dx) / d }];
  }
  function intersect(A, B) {
    if (A.kind === 'line' && B.kind === 'line') return interLL(A.p, A.d, B.p, B.d);
    if (A.kind === 'line') return interLC(A.p, A.d, B.c, B.R);
    if (B.kind === 'line') return interLC(B.p, B.d, A.c, A.R);
    return interCC(A.c, A.R, B.c, B.R);
  }

  // ---------- 面取り ,C・かど R ,R ----------
  /** P0 → C（かど）→ P1 の 2 直線のかどを落とす。戻り値 { a, b, arc? }（a・b = かどの始まりと終わり）、{ err }、まっすぐなら { skip } */
  function cornerGeom(P0, C, P1, kind, val) {
    const l1 = Math.hypot(C.x - P0.x, C.y - P0.y), l2 = Math.hypot(P1.x - C.x, P1.y - C.y);
    const d1 = unit(C.x - P0.x, C.y - P0.y), d2 = unit(P1.x - C.x, P1.y - C.y);
    const cross = d1.x * d2.y - d1.y * d2.x, dot = d1.x * d2.x + d1.y * d2.y;
    if (l1 < 1e-6 || l2 < 1e-6) return { err: tl('PS0055 「,{0}」の大きさに対して、前後の移動が短すぎます（{1}mm 必要）', kind, val.toFixed(3)) };
    if (Math.abs(cross) < 1e-6) return dot > 0 ? { skip: true } : { err: tl('PS0055 折り返しのかどに「,C」「,R」は使えません') };
    const t = kind === 'C' ? val : val * Math.tan(Math.acos(Math.max(-1, Math.min(1, dot))) / 2);
    if (t > l1 + 1e-6 || t > l2 + 1e-6) return { err: tl('PS0055 「,{0}」の大きさに対して、前後の移動が短すぎます（{1}mm 必要）', kind, t.toFixed(3)) };
    const r = { a: { x: C.x - d1.x * t, y: C.y - d1.y * t, z: 0 }, b: { x: C.x + d2.x * t, y: C.y + d2.y * t, z: 0 } };
    if (kind === 'R') {
      const n = left(d1), s = cross > 0 ? 1 : -1, ca = r.a.x + n.x * s * val, cb = r.a.y + n.y * s * val;
      r.arc = { arc: true, kind: 'arc', ca, cb, cw: s < 0, full: false, R: val, c: { x: ca, y: cb } };
    }
    return r;
  }

  // ---------- カスタムマクロ（#変数・式）----------
  const D2R = Math.PI / 180;
  const FUNCS = {
    SIN: (a) => Math.sin(a * D2R), COS: (a) => Math.cos(a * D2R), TAN: (a) => Math.tan(a * D2R),
    ASIN: (a) => Math.asin(a) / D2R, ACOS: (a) => Math.acos(a) / D2R, ATAN: (a) => Math.atan(a) / D2R,
    SQRT: Math.sqrt, ABS: Math.abs, ROUND: (a) => Math.sign(a) * Math.round(Math.abs(a)), FIX: Math.trunc,
    FUP: (a) => (a >= 0 ? Math.ceil(a) : Math.floor(a)), LN: Math.log, EXP: Math.exp,
  };
  function makeExpr(getVar) {
    let s = '', i = 0;
    const err = (m) => { throw new Error(m); };
    const ws = () => { while (s[i] === ' ' || s[i] === '\t') i++; };
    const word = () => { ws(); const m = /^[A-Z]+/.exec(s.slice(i)); return m ? m[0] : ''; };
    const eat = (t) => { ws(); if (s.startsWith(t, i)) { i += t.length; return true; } return false; };
    const num = (v) => (v === undefined ? 0 : v);
    function primary() {
      ws();
      const c = s[i];
      if (c === '-') { i++; return -num(primary()); }
      if (c === '+') { i++; return primary(); }
      if (c === '#') { i++; const n = primary(); return getVar(Math.round(num(n))); }
      if (c === '[') { i++; const v = expr(); if (!eat(']')) err(tl('] がありません')); return v; }
      const m = /^(\d+\.?\d*|\.\d+)/.exec(s.slice(i));
      if (m) { i += m[0].length; return parseFloat(m[0]); }
      const f = word();
      if (f && FUNCS[f] !== undefined) {
        i += f.length;
        if (!eat('[')) err(f + tl(' の後に [ が必要です'));
        const a = num(expr());
        if (f === 'ATAN' && (eat(',') || (eat(']') && eat('/') && eat('[')))) {
          const b = num(expr()); if (!eat(']')) err(tl('] がありません'));
          return Math.atan2(a, b) / D2R;
        }
        if (!eat(']')) err(tl('] がありません'));
        return FUNCS[f](a);
      }
      err(tl('式を読めません: ') + s.slice(i, i + 12));
    }
    function mul() {
      let v = primary();
      for (;;) {
        ws();
        if (s[i] === '*') { i++; v = num(v) * num(primary()); }
        else if (s[i] === '/') { i++; const b = num(primary()); if (b === 0) err(tl('0 で割りました')); v = num(v) / b; }
        else if (word() === 'MOD') { i += 3; v = num(v) % num(primary()); }
        else if (word() === 'AND') { i += 3; v = (num(v) & num(primary())); }
        else return v;
      }
    }
    function addSub() {
      let v = mul();
      for (;;) {
        ws();
        if (s[i] === '+') { i++; v = num(v) + num(mul()); }
        else if (s[i] === '-') { i++; v = num(v) - num(mul()); }
        else if (word() === 'OR') { i += 2; v = (num(v) | num(mul())); }
        else if (word() === 'XOR') { i += 3; v = (num(v) ^ num(mul())); }
        else return v;
      }
    }
    function expr() {
      const v = addSub();
      const op = word();
      if (['EQ', 'NE', 'GT', 'LT', 'GE', 'LE'].includes(op)) {
        i += 2;
        const b = addSub();
        if (op === 'EQ') return (v === undefined && b === undefined) || (v !== undefined && b !== undefined && Math.abs(v - b) < 1e-9) ? 1 : 0;
        if (op === 'NE') return (v === undefined && b === undefined) || (v !== undefined && b !== undefined && Math.abs(v - b) < 1e-9) ? 0 : 1;
        const x = num(v), y = num(b);
        return (op === 'GT' ? x > y : op === 'LT' ? x < y : op === 'GE' ? x >= y - 1e-9 : x <= y + 1e-9) ? 1 : 0;
      }
      return v;
    }
    return { read(str, pos, top) { s = str; i = pos; const v = top ? expr() : primary(); return { v, end: i }; } };
  }
  function wordsWithExpr(body, ex) {
    const words = [];
    let i = 0;
    while (i < body.length) {
      const c = body[i];
      if (c === ' ' || c === '\t' || c === '/') { i++; continue; }
      if (!/[A-Z]/.test(c)) throw new Error(tl('解釈できない文字があります: ') + body.slice(i, i + 8));
      i++;
      const r = ex.read(body, i, false);
      i = r.end;
      if (r.v !== undefined) words.push({ L: c, v: r.v, raw: String(r.v) + (Number.isInteger(r.v) ? '.' : '') });
    }
    return words;
  }
  // 研削サイクル（この機械のメーカーマクロ。NC のメモリに O9101 などが無いときに使う）
  const GCYC = {
    9101: { name: 'プランジ研削', need: ['X', 'Z', 'A', 'F'] },
    9102: { name: 'トラバース研削', need: ['X', 'Z', 'R', 'A', 'I', 'F'] },
    9201: { name: 'ドレッシング', need: ['A'] },
  };
  const ARG = { A: 1, B: 2, C: 3, I: 4, J: 5, K: 6, D: 7, E: 8, F: 9, H: 11, M: 13, Q: 17, R: 18, S: 19, T: 20, U: 21, V: 22, W: 23, X: 24, Y: 25, Z: 26 };
  // サイクルの P・Q（小数点なしは μm）
  const um = (wd) => (wd.raw && wd.raw.includes('.') ? wd.v : wd.v / 1000);

  /**
   * @param {string} src NCプログラム（O番号で区切って複数のプログラムを書ける。先頭がメイン）
   * @param {object} opts
   *   tools: {T: {...}}  タレットの工具（登録の確認用）
   *   wcs: {54:{x,z}, ...}  ワークシフト
   *   ofs: (n)=>{x,z,r,tip}  工具補正（形状＋摩耗）
   *   start: { pos:{x,z}(機械), tool, ofsNo, spin, S, css, smax, cool, modal }
   *   blockSkip, rapidLinear, mdi, mainLines, vars
   */
  function interpret(src, opts) {
    const tools = opts.tools || {};
    const wcsTbl = opts.wcs || {};
    const OFS = opts.ofs || (() => ({ x: 0, z: 0, r: 0, tip: 0 }));
    const start = opts.start || { pos: { x: 0, z: 0 } };
    const lines = src.split(/\r?\n/);
    const steps = [], alarms = [], warnings = [];
    const once = new Set();

    const progAt = {};
    let mainStart = 0, firstO = -1;
    for (let i = 0; i < lines.length; i++) {
      const m = lines[i].match(/^\s*O(\d+)/i);
      if (m) { const n = +m[1]; if (progAt[n] === undefined) progAt[n] = i; if (firstO < 0) firstO = i; }
    }
    if (firstO >= 0 && !opts.mdi && firstO < (opts.mainLines ?? Infinity)) mainStart = firstO;

    const m0 = start.modal || {};
    const st = {
      motion: m0.motion ?? 0, feed: m0.feed ?? 0, perRev: m0.perRev ?? true, scale: m0.scale ?? 1,
      wcs: m0.wcs ?? 54, comp: m0.comp ?? 40, cycle: 0, cyc: null,
      css: start.css ?? (m0.css ?? false), S: start.S || 0, smax: start.smax ?? (m0.smax ?? 0),
      spin: start.spin || 0, tool: start.tool || 0, ofsNo: start.ofsNo ?? (m0.ofsNo ?? 0), cool: !!start.cool,
      g71: { d: 1, e: 0.5 }, g72: { d: 1, e: 0.5 }, g73: { i: 0, k: 0, d: 1 }, g74: { e: 0.5 }, g75: { e: 0.5 },
      rigid: false,   // M29 を指令したか（opts.needM29 の機械だけで意味がある。既定は G84 だけで同期）
      g76: { m: 1, r: 0, a: 60, qmin: 0.05, fin: 0.02 },
    };
    const wcsOf = (n) => wcsTbl[n] || { x: 0, z: 0 };
    let dressAdj = 0;   // この運転の中でドレッシングした分（砥石が小さくなった分、X 補正に足す）
    const GR = opts.grind || null;
    const ofsNow = () => { if (!st.ofsNo) return { x: 0, z: 0, r: 0, tip: 0 }; const o = OFS(st.ofsNo); return { ...o, x: o.x + dressAdj }; };
    const offNow = () => { const w = wcsOf(st.wcs), o = ofsNow(); return { x: w.x + o.x, z: w.z + o.z }; };
    let mpos = { x: start.pos.x, z: start.pos.z };
    const wpos = () => { const o = offNow(); return { x: mpos.x - o.x, z: mpos.z - o.z }; };

    // マクロ変数
    let L = new Array(34);
    // コモン変数 #100〜#199：運転の始めの値（前の運転・手入力の値が残っている。実機は電源を切るまで残る）。書き換えるときは写しを作る
    let common = { ...(opts.commons || {}) };
    const keep = opts.vars || {};
    const vreadSys = (n) => {
      const w = wpos();
      switch (n) {
        case 5001: return w.x; case 5002: return w.z;
        case 5021: return mpos.x; case 5022: return mpos.z;
        case 4001: return st.motion; case 4002: return 18; case 4005: return st.perRev ? 99 : 98; case 4006: return st.scale === 1 ? 21 : 20;
        case 4007: return st.comp; case 4014: return st.wcs;
        case 4109: return st.feed; case 4119: return st.S; case 4120: return st.tool * 100 + st.ofsNo;
        default: return undefined;
      }
    };
    const getVar = (n) => {
      if (n === 0) return undefined;
      if (n >= 1 && n <= 33) return L[n];
      if (n >= 100 && n <= 199) return common[n];
      if (n >= 500 && n <= 999) return keep[n];
      if (n >= 1000) return vreadSys(n);
      throw new Error(tl('#{0} は使えない変数番号です', n));
    };
    const ex = makeExpr(getVar);
    /** ブロックから「,C5.」「,R[#1]」を取り出す。戻り値 { rest, corner: { kind, val } | null, err? } */
    const pullCorner = (s) => {
      const m = /,\s*([CR])/.exec(s);
      if (!m) return { rest: s, corner: null };
      try {
        const r = ex.read(s, m.index + m[0].length, false);
        const rest = s.slice(0, m.index) + ' ' + s.slice(r.end);
        if (rest.includes(',')) return { rest, corner: null, err: tl('「,C」「,R」は 1 ブロックに 1 つだけです') };
        if (!(r.v > 0)) return { rest, corner: null, err: tl('「,{0}」の値が正しくありません（0 より大きい値）', m[1]) };
        return { rest, corner: { kind: m[1], val: r.v * st.scale } };
      } catch (e) { return { rest: s.slice(0, m.index), corner: null, err: tl('「,{0}」の値が正しくありません（0 より大きい値）', m[1]) }; }
    };
    const cleanLine = (t) => t.replace(/\([^)]*\)/g, ' ').replace(/;.*$/, '').toUpperCase().trim().replace(/^\/\s*/, '').replace(/^N\s*\d+\s*/, '');
    const lineN = lines.map((t) => { const m = t.replace(/\([^)]*\)/g, '').trim().toUpperCase().match(/^\/?\s*N\s*(\d+)/); return m ? +m[1] : -1; });
    const oLines = lines.map((t, k) => (/^\s*O\d+/i.test(t) ? k : -1)).filter((k) => k >= 0);
    const progRange = (li) => {
      let a = 0, b = lines.length;
      for (const k of oLines) { if (k <= li) a = k; else { b = k; break; } }
      return [a, b];
    };
    const findN = (n, li, from) => {
      const [a, b] = progRange(li);
      for (let k = Math.max(a, from ?? a); k < b; k++) if (lineN[k] === n) return k;
      return -1;
    };
    let mainLoops = [];
    const loopsNow = () => (stack.length ? stack[stack.length - 1].loops || (stack[stack.length - 1].loops = []) : mainLoops);

    const recs = [];
    let ended = false, curStep = null, nMoves = 0;
    const emitMove = (rec) => { recs.push(rec); curStep.actions.push(rec.act); nMoves++; };

    const stack = [];
    // 各ブロックに top＝メインプログラムでの行（サブプログラム・マクロの中なら、それを呼んだメインの行）・chain＝呼び出しの道すじ・vars＝その時点の変数を付ける
    const pushStep = steps.push.bind(steps);
    steps.push = (...a) => {
      for (const s of a) if (s && s.top === undefined) {
        const fr = stack.filter((f) => !f.g70);
        s.top = fr.length ? fr[0].ret - 1 : s.line; s.chain = fr.map((f) => f.num);
        s.vars = { L, common, inMacro: fr.length > 0 && !!fr[fr.length - 1].macro };
      }
      return pushStep(...a);
    };
    let pc = mainStart, count = 0;
    const inMain = () => stack.filter((f) => !f.g70).length === 0;
    while (pc < lines.length && !ended) {
      if (++count > MAX_BLOCKS || nMoves > MAX_MOVES) { alarms.push({ line: pc, msg: tl('ブロック数が多すぎます（M99 の無限ループなど）') }); break; }
      const li = pc;
      pc++;
      const raw = lines[li];
      const trimmed = raw.trim();
      if (!trimmed || trimmed === '%') continue;
      const oMatch = trimmed.match(/^O(\d+)/i);
      if (oMatch && li !== mainStart && !(stack.length && li === stack[stack.length - 1].start - 1)) {
        if (inMain()) { warnings.push({ line: li - 1 < 0 ? 0 : li - 1, msg: tl('プログラム終了（M30）がないまま次のプログラム（O 番号）に来ました') }); break; }
        warnings.push({ line: li, msg: tl('サブプログラムに M99 がありません') });
        const fr = stack.pop(); pc = fr.ret; if (fr.macro) L = fr.saved; continue;
      }
      if (trimmed[0] === '/' && opts.blockSkip) continue;

      const warn = (m) => warnings.push({ line: li, msg: m });
      const warnOnce = (k, m) => { if (!once.has(k)) { once.add(k); warn(m); } };
      // ---- カスタムマクロの文 ----
      let cmt = '';
      const body = raw.replace(/\(([^)]*)\)/g, (m1, c) => { cmt += c; return ' '; }).replace(/;.*$/, '').toUpperCase().trim().replace(/^\/\s*/, '').replace(/^N\s*\d+\s*/, '');
      if (/^(#|IF\b|IF\[|GOTO|WHILE|END\s*\d|DO\s*\d)/.test(body)) {
        const mstep = { line: li, text: trimmed, actions: [], macro: true };
        const fail = (m) => { alarms.push({ line: li, msg: m }); mstep.actions.push({ type: 'alarm', msg: m }); steps.push(mstep); ended = true; };
        try {
          const assign = (str) => {
            const r = ex.read(str, 1, false);
            const n = Math.round(r.v === undefined ? 0 : r.v);
            const eq = str.indexOf('=', r.end);
            if (eq < 0) throw new Error(tl('= がありません'));
            const v = ex.read(str, eq + 1, true).v;
            if (n >= 1 && n <= 33) { L = L.slice(); L[n] = v; }   // 写しを作ってから書く（各ブロックの時点の値を変数画面で見せるため）
            else if (n >= 100 && n <= 199) { common = { ...common, [n]: v }; mstep.actions.push({ type: 'setvar', n, v }); }
            else if (n >= 500 && n <= 999) keep[n] = v;
            else if (n === 3000) { fail(`MC${3000 + Math.round(v || 0)} ${cmt.trim() || tl('マクロのアラーム')}`); return; }
            else if (n === 3006) { mstep.actions.push({ type: 'stop', optional: false, msg: cmt.trim() }); steps.push(mstep); return; }
            else throw new Error(tl('#{0} には書き込めません', n));
          };
          const jump = (n) => {
            const k = findN(n, li);
            if (k < 0) throw new Error(tl('GOTO の飛び先 N{0} が見つかりません', n));
            pc = k;
          };
          let m;
          if (body[0] === '#') assign(body);
          else if ((m = /^IF\s*\[/.exec(body))) {
            const r = ex.read(body, m[0].length - 1, false);
            const rest = body.slice(r.end).trim();
            let g;
            if ((g = /^GOTO\s*(.+)$/.exec(rest))) { if (r.v) jump(Math.round(ex.read(g[1], 0, true).v)); }
            else if ((g = /^THEN\s*(#.*)$/.exec(rest))) { if (r.v) assign(g[1]); }
            else throw new Error(tl('IF の後は GOTO か THEN です'));
          } else if ((m = /^GOTO\s*(.+)$/.exec(body))) jump(Math.round(ex.read(m[1], 0, true).v));
          else if ((m = /^WHILE\s*\[/.exec(body))) {
            const r = ex.read(body, m[0].length - 1, false);
            const d = /^DO\s*(\d+)/.exec(body.slice(r.end).trim());
            if (!d) throw new Error(tl('WHILE の後に DO 番号がありません'));
            const id = +d[1], loops = loopsNow();
            const k = loops.findIndex((x) => x.id === id);
            if (k >= 0) loops.splice(k);
            if (r.v) loops.push({ id, line: li });
            else {
              const [, b] = progRange(li);
              let k2 = li + 1;
              for (; k2 < b; k2++) if (new RegExp('^\\s*(N\\d+\\s*)?END\\s*' + id + '\\b', 'i').test(lines[k2].replace(/\([^)]*\)/g, ''))) break;
              if (k2 >= b) throw new Error(tl('WHILE ... DO{0} に対応する END{1} がありません', id, id));
              pc = k2 + 1;
            }
          } else if ((m = /^DO\s*(\d+)/.exec(body))) { loopsNow().push({ id: +m[1], line: li, forever: true }); }
          else if ((m = /^END\s*(\d+)/.exec(body))) {
            const id = +m[1], loops = loopsNow(), k = loops.findIndex((x) => x.id === id);
            if (k < 0) throw new Error(tl('END{0} に対応する DO{1} がありません', id, id));
            const lp = loops[k];
            if (lp.forever) pc = lp.line + 1; else { loops.splice(k); pc = lp.line; }
          }
        } catch (e) { fail(tl('PS0114 マクロの書き方が正しくありません: ') + e.message); }
        if (!ended && !steps.includes(mstep)) steps.push(mstep);   // マクロの文も 1 ブロックとして残す（実行中の行・変数画面用。シングルブロックでは止めない）
        if (ended) break;
        continue;
      }
      let words, leftover = '';
      const pulled = pullCorner(body), corner = pulled.corner;
      if (/[#\[]/.test(pulled.rest)) {
        try { words = wordsWithExpr(pulled.rest, ex); }
        catch (e) { alarms.push({ line: li, msg: 'PS0114 ' + e.message }); steps.push({ line: li, text: trimmed, actions: [{ type: 'alarm', msg: 'PS0114 ' + e.message }] }); break; }
      } else ({ words, leftover } = parseLine(pulled.rest));
      if (leftover) warn(tl('解釈できない文字があります: ') + leftover);
      if (!words.length) continue;

      const step = { line: li, text: trimmed, actions: [] };
      curStep = step;
      const act = (a) => step.actions.push(a);
      let blockAlarm = false;
      const alarm = (m) => { blockAlarm = true; alarms.push({ line: li, msg: m }); act({ type: 'alarm', msg: m }); };

      const w = {}, wr = {}, gs = [], ms = [];
      for (const wd of words) {
        if (wd.L === 'G') gs.push(Math.round(wd.v * 10) / 10);
        else if (wd.L === 'M') ms.push(Math.round(wd.v));
        else if (wd.L === 'N' || wd.L === 'O') { /* シーケンス番号・プログラム番号 */ }
        else {
          if (w[wd.L] !== undefined) warn(tl('アドレス {0} が重複しています', wd.L));
          w[wd.L] = wd.v; wr[wd.L] = wd;
        }
      }
      const sc = () => st.scale;
      if (pulled.err) alarm(pulled.err);
      if (w.X !== undefined && w.U !== undefined) { alarm(tl('X と U を同じブロックに指令しています')); }
      if (w.Z !== undefined && w.W !== undefined) { alarm(tl('Z と W を同じブロックに指令しています')); }
      if (w.Y !== undefined) warnOnce('y', tl('Y 軸はこの機械にありません（無視します）'));
      // 目標位置（プログラムの座標）
      const tgt = (p0) => ({
        x: w.X !== undefined ? w.X * sc() : w.U !== undefined ? p0.x + w.U * sc() : p0.x,
        z: w.Z !== undefined ? w.Z * sc() : w.W !== undefined ? p0.z + w.W * sc() : p0.z,
      });
      const hasMove = () => w.X !== undefined || w.U !== undefined || w.Z !== undefined || w.W !== undefined;

      const ncomp = () => st.comp !== 40 && !(ofsNow().r > 0) ? 40 : st.comp;
      // プログラムの座標 to へ動く
      const moveW = (to, rapid, geo, extra) => {
        const off = offNow(), from = wpos();
        if (distP(from, to) < 1e-9 && !(geo && geo.full)) return;
        const o = ofsNow();
        const a = {
          type: 'move', rapid, feed: rapid ? 0 : (extra && extra.lead ? extra.lead : st.feed), perRev: extra && extra.lead ? true : st.perRev,
          lin: !!opts.rapidLinear, ox: off.x, on: st.ofsNo, thread: extra && extra.lead ? { lead: extra.lead } : null, tap: !!(extra && extra.tap), pts: null,
        };
        const comp = extra && extra.noComp ? 40 : ncomp();
        const rec = { act: a, off, a: toQ(from), b: toQ(to), comp, D: o.r, tip: TIP[o.tip] || TIP[0], line: li, kind: 'line' };
        if (geo) Object.assign(rec, geo);
        emitMove(rec);
        mpos = { x: to.x + off.x, z: to.z + off.z };
      };
      const moveM = (to) => {
        if (Math.hypot(mpos.x - to.x, mpos.z - to.z) < 1e-9) return;
        const a = { type: 'move', rapid: true, feed: 0, lin: !!opts.rapidLinear, ox: offNow().x, pts: null };
        emitMove({ act: a, kind: 'mach', mto: { x: to.x, z: to.z }, comp: 40, line: li });
        mpos = { x: to.x, z: to.z };
      };
      const checkFeed = () => {
        if (!st.tool) warnOnce('notool', tl('工具が選ばれていない状態で切削送りを指令しています'));
        if (st.feed > 0) return true;
        alarm(tl('PS0011 送り速度 F が指令されていません'));
        return false;
      };
      const noCompCycle = (g) => { if (st.comp !== 40) warnOnce('cyccomp' + g, tl('G{0} の中ではノーズR補正をかけずに動きます', g)); };

      // かど（C）の次のブロックの終点を先読みする。戻り値 { to } か { err }
      const peekNext = (C) => {
        const miss = { err: tl('PS0051 「,C」「,R」の次のブロックに移動がありません') };
        const fr = stack[stack.length - 1];
        if (fr && fr.g70 && li === fr.endLine) return miss;
        for (let k = pc; k < lines.length; k++) {
          const t0 = lines[k].trim();
          if (!t0 || t0 === '%' || (t0[0] === '/' && opts.blockSkip)) continue;
          if (/^O\d/i.test(t0)) return miss;
          const b = cleanLine(lines[k]);
          if (!b) continue;
          if (/^(#|IF\b|IF\[|GOTO|WHILE|END\s*\d|DO\s*\d)/.test(b)) return miss;
          let ws;
          try { const r = pullCorner(b).rest; ws = /[#\[]/.test(r) ? wordsWithExpr(r, ex) : parseLine(r).words; } catch (e) { return miss; }
          const q = {};
          for (const wd of ws) {
            if (wd.L === 'G') { if (![1, 40, 41, 42, 96, 97, 98, 99].includes(Math.round(wd.v))) return { err: tl('PS0052 「,C」「,R」の次のブロックは G01 の直線にしてください') }; } else q[wd.L] = wd.v;
          }
          const to = {
            x: q.X !== undefined ? q.X * sc() : q.U !== undefined ? C.x + q.U * sc() : C.x,
            z: q.Z !== undefined ? q.Z * sc() : q.W !== undefined ? C.z + q.W * sc() : C.z,
          };
          return distP(C, to) < 1e-9 ? miss : { to };
        }
        return miss;
      };

      // ---- 研削サイクル（この機械のメーカーマクロという想定。書式はこのシミュレータ独自） ----
      function grindCycle(num) {
        const N = { noComp: true }, need = (ks) => ks.filter((k) => w[k] === undefined);
        const miss = need(GCYC[num].need);
        if (miss.length) { alarm(tl('PS0061 G65 P{0}（{1}）に {2} がありません', num, tl(GCYC[num].name), miss.join('・'))); return; }
        if (st.perRev) { alarm(tl('研削サイクルは毎分送り（G98）で使います')); return; }
        if (!GR) { alarm(tl('研削サイクルの設定がありません')); return; }
        const f0 = st.feed, feedTo = (p, f) => { st.feed = f; moveW(p, false, null, N); };
        const v = (k, d) => (w[k] !== undefined ? w[k] * (['F', 'E', 'C', 'D', 'K'].includes(k) ? 1 : sc()) : d);
        if (num === 9101) {
          // プランジ研削：Z の位置で、X をエアカット → 粗研 → 精研 → スパークアウト → 開始点の X へ戻る
          const X = v('X'), Z = v('Z'), A = v('A'), B = Math.min(v('B', Math.min(0.02, A)), A), F = v('F');
          const E = v('E', F / 4), C = v('C', F * 5), D = v('D', 1.5), gap = GR.gap;
          const P0 = wpos(), K = Math.round(v('K', 0)), Q = v('Q', 0.002);
          if (!(A > 0) || !(F > 0) || !(E > 0)) { alarm(tl('P9101: A（取り代）・F・E は 0 より大きい値にしてください')); return; }
          if (P0.x < X + A + gap - 1e-6) { alarm(tl('P9101: 開始点の X（{0}）は、仕上げ径 X＋取り代 A＋すきま {1} より大きくします（砥石をワークから離した所から始めます）', P0.x.toFixed(3), gap)); return; }
          if (K === 1 && !GR.gauge) { alarm(tl('P9101: K1（定寸装置を使う）ですが、この機械に定寸装置がありません（パラメータ）')); return; }
          const tag = (o) => { const r = recs[recs.length - 1]; if (r) r.act.gauge = o; };
          moveW({ x: P0.x, z: Z }, true, null, N);
          if (K === 1) act({ type: 'gauge', on: true, target: X });
          moveW({ x: X + A + gap, z: Z }, true, null, N);
          feedTo({ x: X + A, z: Z }, C);
          if (A - B > 1e-9) { feedTo({ x: X + B, z: Z }, F); if (K === 1) tag({ stage: 'r', X, sig: B }); }
          if (K === 1) { feedTo({ x: X - GR.over, z: Z }, E); tag({ stage: 'f', X, sig: Q }); }
          else if (B > 1e-9) feedTo({ x: X, z: Z }, E);
          if (D > 0) act({ type: 'dwell', t: D, spark: true });
          moveW({ x: P0.x, z: Z }, true, null, N);
          if (K === 1) act({ type: 'gauge', on: false });
        } else if (num === 9102) {
          // トラバース研削：Z〜R を往復し、往復の端ごとに切り込む（粗 I → 精 J）→ スパークアウトの往復 → 開始点の X へ戻る
          const X = v('X'), Z = v('Z'), R = v('R'), A = v('A'), B = Math.min(v('B', 0), A), I = v('I'), J = v('J', I / 2), F = v('F');
          const D = Math.round(v('D', 2)), gap = GR.gap, inF = GR.infeed;
          const P0 = wpos();
          if (!(R > Z)) { alarm(tl('P9102: R（右の折り返し）は Z（左の折り返し）より右（大きい値）にします')); return; }
          if (!(A > 0) || !(I > 0) || !(J > 0) || !(F > 0)) { alarm(tl('P9102: A・I・J・F は 0 より大きい値にしてください')); return; }
          if (P0.x < X + A + gap - 1e-6) { alarm(tl('P9102: 開始点の X（{0}）は、仕上げ径 X＋取り代 A＋すきま {1} より大きくします', P0.x.toFixed(3), gap)); return; }
          moveW({ x: P0.x, z: R }, true, null, N);
          moveW({ x: X + A + gap, z: R }, true, null, N);
          feedTo({ x: X + A, z: R }, inF * 4);
          let cx = X + A, side = R, n = 0;
          const stroke = () => { side = side === R ? Z : R; feedTo({ x: cx, z: side }, F); n++; };
          while (cx > X + 1e-9 && n < 4000) {
            cx = cx > X + B + 1e-9 ? Math.max(X + B, cx - I) : Math.max(X, cx - J);
            feedTo({ x: cx, z: side }, inF);
            stroke();
          }
          for (let k = 0; k < D; k++) stroke();
          if (n >= 4000) { alarm(tl('P9102: 往復の回数が多すぎます（I・J が小さすぎます）')); return; }
          moveW({ x: P0.x, z: side }, true, null, N);
        } else if (num === 9201) {
          // ドレッシング：テーブルの単石ダイヤモンドで砥石の外周を A ずつ K 回なでる。終わったら X 補正を砥石が小さくなった分だけ直す
          const A = v('A'), K = Math.max(1, Math.round(v('K', 1))), F = v('F', 200);
          if (!(A > 0) || A > 0.05) { alarm(tl('P9201: A（1 回のドレス量・半径）は 0〜0.05mm で指令してください')); return; }
          if (!(F > 0)) { alarm(tl('P9201: F は 0 より大きい値にしてください')); return; }
          const off = offNow(), o = ofsNow();
          const xc = 2 * GR.dresser.r + o.x;                    // 機械座標：砥石の外周がダイヤモンドの先に届く X
          const zA = GR.dresser.h - GR.width - 3 - GR.zref, zB = GR.dresser.h + 3 - GR.zref;
          const M0 = { ...mpos };
          if (M0.x < xc + 2) { alarm(tl('P9201: 開始点の X が低すぎます（砥石台を後退させてから。G28 U0. など）')); return; }
          const toW = (m) => ({ x: m.x - off.x, z: m.z - off.z });
          moveW(toW({ x: M0.x, z: zA }), true, null, N);
          moveW(toW({ x: xc + 0.5, z: zA }), true, null, N);
          let z = zA;
          for (let k = 1; k <= K; k++) {
            feedTo(toW({ x: xc - 2 * A * k, z }), 10);
            z = z === zA ? zB : zA;
            feedTo(toW({ x: xc - 2 * A * k, z }), F);
          }
          moveW(toW({ x: M0.x, z }), true, null, N);
          dressAdj -= 2 * A * K;
          act({ type: 'dressed', dx: -2 * A * K, k: K, a: A });
        }
        st.feed = f0;
      }

      // ---- 仕上げ形状（N ns 〜 N nf）を読む ----
      function contour(ns, nf, A) {
        const kNs = findN(ns, li), kNf = kNs >= 0 ? findN(nf, li, kNs) : -1;
        if (kNs < 0) { alarm(tl('PS0060 シーケンス番号 N{0} が見つかりません', ns)); return null; }
        if (kNf < 0) { alarm(tl('PS0060 シーケンス番号 N{0} が見つかりません', nf)); return null; }
        let p = { ...A }, mo = st.motion;
        const segs = [];
        let firstRapid = true, nsHasZ = false, nsHasX = false;
        for (let k = kNs; k <= kNf; k++) {
          const t = lines[k];
          if (/[#\[]/.test(t.replace(/\([^)]*\)/g, ''))) { alarm(tl('PS0061 仕上げ形状の中にマクロの式は使えません（{0}行）', k + 1)); return null; }
          const pc2 = pullCorner(cleanLine(t));
          if (pc2.err) { alarm(pc2.err + tl('（{0}行）', k + 1)); return null; }
          const { words: ws } = parseLine(pc2.rest);
          if (!ws.length) continue;
          const q = {};
          let moved = false;
          for (const wd of ws) {
            if (wd.L === 'G') {
              const g = Math.round(wd.v);
              if (g >= 0 && g <= 3) mo = g;
              else if (![40, 41, 42, 96, 97, 98, 99].includes(g)) { alarm(tl('PS0065 仕上げ形状の中で G{0} は使えません（{1}行）', g, k + 1)); return null; }
            } else q[wd.L] = wd.v;
          }
          if (k === kNs) { firstRapid = mo === 0; nsHasZ = q.Z !== undefined || q.W !== undefined; nsHasX = q.X !== undefined || q.U !== undefined; }
          const to = {
            x: q.X !== undefined ? q.X * sc() : q.U !== undefined ? p.x + q.U * sc() : p.x,
            z: q.Z !== undefined ? q.Z * sc() : q.W !== undefined ? p.z + q.W * sc() : p.z,
          };
          moved = Math.abs(to.x - p.x) > 1e-9 || Math.abs(to.z - p.z) > 1e-9;
          if (!moved) continue;
          if (mo >= 2) {
            const r = arcCenter(toQ(p), toQ(to), { I: q.K !== undefined ? q.K * sc() : undefined, J: q.I !== undefined ? q.I * sc() : undefined, R: q.R !== undefined ? q.R * sc() : undefined }, mo === 2);
            if (r.err) { alarm(r.err + tl('（{0}行）', k + 1)); return null; }
            const ap = arcPts(toQ(p), toQ(to), r.ca, r.cb, mo === 2, r.full).pts.map(fromQ);
            segs.push({ arc: true, pts: ap, line: k, corner: pc2.corner });
          } else segs.push({ pts: [to], line: k, corner: pc2.corner, rapid: mo === 0 });
          p = to;
        }
        if (!segs.length) { alarm(tl('PS0062 仕上げ形状に移動がありません')); return null; }
        // 先頭（ns のブロック）を除いた形状の点列
        const pts = [segs[0].pts[segs[0].pts.length - 1]];
        if (segs[0].corner) { alarm(tl('PS0050 仕上げ形状の最初のブロックに「,C」「,R」は使えません') + tl('（{0}行）', segs[0].line + 1)); return null; }
        for (let s = 1; s < segs.length; s++) {
          const g = segs[s], nx = segs[s + 1];
          if (!g.corner) { for (const q of g.pts) pts.push(q); continue; }
          const at = tl('（{0}行）', g.line + 1);
          if (g.arc || g.rapid) { alarm(tl('PS0050 「,C」「,R」は G01 の直線のブロックで使います') + at); return null; }
          if (!nx) { alarm(tl('PS0051 「,C」「,R」の次のブロックに移動がありません') + at); return null; }
          if (nx.arc || nx.rapid) { alarm(tl('PS0052 「,C」「,R」の次のブロックは G01 の直線にしてください') + at); return null; }
          const cg = cornerGeom(toQ(pts[pts.length - 1]), toQ(g.pts[0]), toQ(nx.pts[0]), g.corner.kind, g.corner.val);
          if (cg.err) { alarm(cg.err + at); return null; }
          if (cg.skip) { pts.push(g.pts[0]); continue; }
          pts.push(fromQ(cg.a));
          if (cg.arc) for (const q of arcPts(cg.a, cg.b, cg.arc.ca, cg.arc.cb, cg.arc.cw, false).pts) pts.push(fromQ(q));
          else pts.push(fromQ(cg.b));
        }
        return { pts, kNs, kNf, firstRapid, nsHasZ, nsHasX };
      }

      // ---- 複合形固定サイクル G71 / G72（荒削り、タイプ I）----
      function rough(kind, A, C, prm, du, dw) {
        const pts = C.pts.map((q) => ({ x: q.x + du, z: q.z + dw }));
        const Df = kind === 71 ? (p) => p.x / 2 : (p) => p.z;
        const Lf = kind === 71 ? (p) => p.z : (p) => p.x / 2;
        const mkP = kind === 71 ? (D, Lv) => ({ x: 2 * D, z: Lv }) : (D, Lv) => ({ x: 2 * Lv, z: D });
        const d = prm.d, e = prm.e;
        if (!(d > 0)) { alarm(tl('PS0062 G{0} の切込み量が 0 です', kind)); return; }
        const P1 = pts[0], last = pts[pts.length - 1];
        const aD = Df(A), aL = Lf(A);
        if (Math.abs(Df(P1) - aD) < 1e-6) { alarm(tl('PS0062 G{0} の仕上げ形状の始点がサイクル開始点と同じ高さです', kind)); return; }
        const sg = Df(P1) < aD ? -1 : 1;            // 切込んでいく向き
        const ld = Lf(last) < Lf(P1) ? -1 : 1;       // 削っていく向き
        // 単調かどうか（タイプ I）
        let prev = P1;
        for (const q of pts) {
          if ((Df(q) - Df(prev)) * sg > 1e-6 || (Lf(q) - Lf(prev)) * ld < -1e-6) {
            alarm(tl('PS0064 仕上げ形状が単調に変化していません（G{0} タイプ I。くぼみのある形は G73 を使います）', kind)); return;
          }
          prev = q;
        }
        // 高さ lv で形状にぶつかる位置
        const hitAt = (lv) => {
          let a = P1;
          for (let i = 1; i < pts.length; i++) {
            const b = pts[i];
            const da = (Df(a) - lv) * -sg, db = (Df(b) - lv) * -sg;   // 負 = まだ削る側（形状が高さ lv に届いていない）
            if (db >= -1e-9 && da < -1e-9) {
              const t = da / (da - db);
              return Lf(a) + (Lf(b) - Lf(a)) * t;
            }
            a = b;
          }
          return Lf(last);
        };
        let lv = aD + sg * d, cur = A;
        const go = (p, rapid) => { moveW(p, rapid, null, { noComp: true }); cur = p; };
        let n = 0;
        while ((lv - Df(P1)) * sg < -1e-9 && n < 2000) {
          const le = hitAt(lv);
          go(mkP(lv, Lf(cur)), C.firstRapid);           // 切込み
          if ((le - Lf(cur)) * ld > 1e-9) go(mkP(lv, le), false);   // 削る
          go(mkP(lv - sg * e, le - ld * e), false);     // 45° に逃げる
          go(mkP(lv - sg * e, aL), true);               // 戻る
          lv += sg * d; n++;
        }
        // 仕上げ代を残して形状に沿って 1 回
        go({ x: P1.x, z: P1.z }, C.firstRapid);
        for (let i = 1; i < pts.length; i++) go(pts[i], false);
        go(A, true);
      }
      // ---- G73（閉ループ切削）----
      function pattern(A, C, prm, du, dw) {
        const n = Math.max(1, Math.round(prm.d));
        for (let j = 1; j <= n; j++) {
          const f = n > 1 ? (n - j) / (n - 1) : 0;
          const sx = du + 2 * prm.i * f, sz = dw + prm.k * f;
          const pts = C.pts.map((q) => ({ x: q.x + sx, z: q.z + sz }));
          moveW(pts[0], true, null, { noComp: true });
          for (let i = 1; i < pts.length; i++) moveW(pts[i], false, null, { noComp: true });
          moveW(A, true, null, { noComp: true });
        }
      }

      // ---- G コード ----
      let motionThis = -1, nonModal = 0, cycleThis = 0, compThis = 0, g50 = false;
      for (const g of gs) {
        switch (g) {
          case 0: case 1: case 2: case 3: motionThis = g; break;
          case 4: case 28: case 53: case 65: nonModal = g; break;
          case 32: case 33: case 36: case 37: case 41: case 42: case 50: case 96: case 99:
          case 70: case 71: case 72: case 73: case 74: case 75: case 76: case 83: case 84: case 90: case 92: case 94:
          case 17: case 19: alarm(tl('PS0010 G{0} はこの機械（円筒研削盤）では使えません（研削は G65 P9101 / P9102 のサイクルか G01 で）', g)); break;
          case 18: break;
          case 20: st.scale = 25.4; break;
          case 21: st.scale = 1; break;
          case 40: compThis = 40; break;
          case 41: case 42: compThis = g; break;
          case 50: g50 = true; break;
          case 54: case 55: case 56: case 57: case 58: case 59: st.wcs = g; break;
          case 80: st.cycle = 0; st.rigid = false; break;
          case 83: case 84: case 90: case 92: case 94: cycleThis = g; break;
          case 96: st.css = true; break;
          case 97: st.css = false; break;
          case 98: st.perRev = false; break;
          case 99: st.perRev = true; break;
          case 15: case 64: case 69: case 22: case 23: case 25: case 26: break;
          default: alarm(tl('PS0010 G{0} は使えない G コードです', g));
        }
      }
      if (blockAlarm) { steps.push(step); ended = true; break; }

      // ---- G65 マクロ呼び出し ----
      if (nonModal === 65) {
        if (w.P === undefined) { alarm(tl('G65 に呼び出すプログラム番号 P がありません')); steps.push(step); ended = true; break; }
        const num = Math.round(w.P), rep_ = w.L !== undefined ? Math.round(w.L) : 1;
        if (GCYC[num] && progAt[num] === undefined) {
          grindCycle(num);
          step.modal = modalText(); step.F = st.feed; step.S = st.S; step.off = offNow(); step.snap = snapshot();
          steps.push(step);
          if (blockAlarm) { ended = true; break; }
          continue;
        }
        if (progAt[num] === undefined) { alarm(tl('PS0078 プログラム O{0} が見つかりません', String(num).padStart(4, '0'))); steps.push(step); ended = true; break; }
        if (stack.length >= 10) { alarm(tl('PS0077 マクロ・サブプログラムの呼び出しが多すぎます（10 重まで）')); steps.push(step); ended = true; break; }
        const args = new Array(34);
        for (const wd of words) {
          if (wd.L === 'G' || wd.L === 'P' || wd.L === 'L' || wd.L === 'N' || wd.L === 'O') continue;
          if (ARG[wd.L] === undefined) { warn(tl('G65 の引数 {0} は使えません', wd.L)); continue; }
          args[ARG[wd.L]] = wd.v;
        }
        step.snap = snapshot(); step.off = offNow(); step.modal = steps.length ? steps[steps.length - 1].modal : '';
        steps.push(step);
        if (rep_ > 0) {
          const s0 = progAt[num] + 1;
          stack.push({ ret: pc, start: s0, left: rep_, num, macro: true, saved: L, args });
          L = args.slice();
          pc = s0;
        }
        continue;
      }

      // ---- G50（主軸最高回転数の制限）----
      if (g50) {
        if (w.S !== undefined) { st.smax = w.S; delete w.S; act({ type: 'smax', smax: st.smax }); }
        if (hasMove()) { warn(tl('G50 X_ Z_（座標系設定）は未対応です。工具補正（形状）で原点を決めてください')); delete w.X; delete w.Z; delete w.U; delete w.W; }
      }

      // ---- F / S / T ----
      const cycFirst = (nonModal >= 71 && nonModal <= 76) && !(w.P !== undefined && w.Q !== undefined) && !hasMove();
      if (w.F !== undefined && !cycFirst) st.feed = st.perRev ? w.F : w.F * sc();
      const hasSpinM = ms.some((m) => m === 3 || m === 4);
      const spinAct = () => act({ type: 'spindle', dir: st.spin, S: st.S, css: st.css, smax: st.smax });
      if (w.S !== undefined) {
        st.S = w.S;
        if (st.spin && !hasSpinM) spinAct();
      } else if ((gs.includes(96) || gs.includes(97)) && st.spin && !hasSpinM) spinAct();
      if (w.T !== undefined) {
        const tv = Math.round(w.T);
        let tn = tv, on = tv;
        if (tv >= 100) { tn = Math.floor(tv / 100); on = tv % 100; }
        else warnOnce('t2', tl('T は 4 桁（T0101 = 工具 01・補正 01）で指令してください（T{0} は T{1} として扱います）', tv, String(tv).padStart(2, '0') + String(tv).padStart(2, '0')));
        if (tn && !tools[tn]) { alarm(tl('T{0} の工具はタレットにありません（工具表を確認）', String(tn).padStart(2, '0'))); steps.push(step); ended = true; break; }
        if (st.comp !== 40 && tn !== st.tool) warnOnce('tccomp', tl('ノーズR補正中に工具を割り出しています（G40 で取り消してください）'));
        if (tn !== st.tool) { act({ type: 'toolchange', tool: tn, from: st.tool }); st.tool = tn; }
        st.ofsNo = on;
        act({ type: 'ofs', no: on });
        if (on) { const o = OFS(on); if (!o.x && !o.z) warn(tl('補正番号 {0} の形状補正が 0 です（工具補正画面を確認）', String(on).padStart(2, '0'))); }
      }

      // ---- 移動前の M コード ----
      let callSub = null, ret = false;
      for (const m of ms) {
        switch (m) {
          case 3: case 4:
            st.spin = m === 3 ? 1 : -1;
            if (!(st.S > 0)) warn(tl('工作主軸の回転数 S が指令されていません'));
            if (m === 4) warnOnce('m04', tl('工作主軸の逆転（M04）です。ふつうは正転（M03）で研削します'));
            spinAct();
            break;
          case 7: case 8: st.cool = true; act({ type: 'coolant', on: true }); break;
          case 50: act({ type: 'gauge', on: true, target: null }); break;   // この機械の M コード：定寸装置 前進（測定位置へ）
          case 51: act({ type: 'gauge', on: false }); break;               // 定寸装置 後退
          case 33: st.wheel = 1; act({ type: 'wheel', on: true }); break;   // この機械の M コード：砥石軸 起動（定格回転に上がるまで待つ）
          case 98: {
            if (w.P === undefined) { alarm(tl('M98 に呼び出すプログラム番号 P がありません')); break; }
            const praw = Math.round(w.P);
            let num = praw, rep = w.L !== undefined ? Math.round(w.L) : 1;
            if (w.L === undefined && praw > 9999) { num = praw % 10000; rep = Math.floor(praw / 10000); }
            if (progAt[num] === undefined) { alarm(tl('PS0078 プログラム O{0} が見つかりません', String(num).padStart(4, '0'))); break; }
            if (stack.length >= 10) { alarm(tl('PS0077 サブプログラムの呼び出しが多すぎます（10 重まで）')); break; }
            if (rep > 0) callSub = { num, rep };
            break;
          }
          case 99: ret = true; break;
          case 0: case 1: case 2: case 5: case 9: case 30: break;
          case 35: break;
          default: warn(tl('M{0} は未対応のため無視します', m));
        }
      }
      if (blockAlarm) { steps.push(step); ended = true; break; }

      // ---- ノーズR補正の切り替え ----
      if (compThis === 40) st.comp = 40;
      else if (compThis) {
        const o = ofsNow();
        if (!(o.r > 0)) warn(tl('G{0}: 補正番号 {1} のノーズR（R）が 0 です（補正なしで動きます）', compThis, String(st.ofsNo).padStart(2, '0')));
        else if (!(o.tip >= 1 && o.tip <= 9)) warn(tl('G{0}: 補正番号 {1} の仮想刃先番号（T）が 0 です（ノーズの中心で補正します）', compThis, String(st.ofsNo).padStart(2, '0')));
        st.comp = compThis;
      }

      // ---- 移動 ----
      if (motionThis >= 0) { st.motion = motionThis; if (!cycleThis) st.cycle = 0; }
      if (cycleThis) { st.cycle = cycleThis; st.cyc = { R: 0, x: null, z: null }; }
      let g70Frame = null;

      if (nonModal === 4) {
        const t = w.X !== undefined ? w.X : w.U !== undefined ? w.U : w.P !== undefined ? (wr.P.raw.includes('.') ? w.P : w.P / 1000) : 0;
        if (t > 0) act({ type: 'dwell', t });
      } else if (nonModal === 28) {
        const p0 = wpos(), mid = tgt(p0);
        const axes = ['x', 'z'].filter((a) => (a === 'x' ? w.X !== undefined || w.U !== undefined : w.Z !== undefined || w.W !== undefined));
        if (!axes.length) warn(tl('G28 に軸の指令がありません（例: G28 U0. W0.）'));
        if (st.comp !== 40) warnOnce('g28comp', tl('ノーズR補正中の G28 です。補正を取り消してから使ってください'));
        moveW(mid, true, null, { noComp: true });
        const t2 = { ...mpos };
        for (const a of axes) t2[a] = 0;
        moveM(t2);
      } else if (nonModal === 36 || nonModal === 37) {
        // 自動工具補正：測定位置へ向かって測定送りで動き、ツールセッターに当たった位置との差を摩耗補正に足す
        const ax = nonModal === 36 ? 'x' : 'z', v = ax === 'x' ? w.X : w.Z;
        if (v === undefined) alarm(tl('G{0} には測定位置 {1} を指令してください（例: G{0} {1}135.）', nonModal, ax.toUpperCase()));
        else if (!st.ofsNo) alarm(tl('G{0}: 補正番号が 0 です（T0101 のように補正番号を選んでから）', nonModal));
        else {
          if (st.comp !== 40) warnOnce('g36c', tl('ノーズR補正中の G36/G37 です。G40 で取り消してから使ってください'));
          const p0 = wpos(), tg = { ...p0 }; tg[ax] = v * sc();
          const d = tg[ax] - p0[ax], sgn = Math.sign(d) || -1, E = ax === 'x' ? 12 : 6;   // 減速位置（X は直径で 12 = 半径 6）
          if (Math.abs(d) > E) { const a1 = { ...tg }; a1[ax] = tg[ax] - sgn * E; moveW(a1, true, null, { noComp: true }); }
          const off = offNow();
          const end = { x: tg.x + off.x, z: tg.z + off.z }; end[ax] += sgn * (ax === 'x' ? 8 : 4);
          act({ type: 'measure', axis: ax, target: tg[ax], no: st.ofsNo, sgn, end, ox: off.x, on: st.ofsNo });
          mpos = { x: tg.x + off.x, z: tg.z + off.z };
        }
      } else if (nonModal === 53) {
        const t2 = { ...mpos };
        if (w.X !== undefined) t2.x = w.X * sc();
        if (w.Z !== undefined) t2.z = w.Z * sc();
        if (w.U !== undefined || w.W !== undefined) warn(tl('G53 は X・Z（機械座標の絶対値）で指令してください'));
        moveM(t2);
      } else if (nonModal === 71 || nonModal === 72 || nonModal === 73) {
        const k = nonModal;
        if (w.P !== undefined && w.Q !== undefined) {
          if (!checkFeed()) { /* */ }
          else {
            noCompCycle(k);
            const A = wpos();
            const C = contour(Math.round(w.P), Math.round(w.Q), A);
            if (C) {
              const du = (w.U || 0) * sc(), dw = (w.W || 0) * sc();
              if (k === 71 && C.nsHasZ) warnOnce('t2' + k, tl('G71 の最初のブロック（N{0}）に Z があります。タイプ II は未対応のためタイプ I として扱います', Math.round(w.P)));
              if (k === 72 && C.nsHasX) warnOnce('t2' + k, tl('G72 の最初のブロック（N{0}）に X があります。タイプ II は未対応のためタイプ I として扱います', Math.round(w.P)));
              if (k === 73) pattern(A, C, st.g73, du, dw);
              else rough(k, A, C, k === 71 ? st.g71 : st.g72, du, dw);
              if (!blockAlarm) pc = C.kNf + 1;   // 形状のブロックは読み飛ばす
            }
          }
        } else if (k === 71) { if (w.U !== undefined) st.g71.d = w.U * sc(); if (w.R !== undefined) st.g71.e = w.R * sc(); }
        else if (k === 72) { if (w.W !== undefined) st.g72.d = w.W * sc(); if (w.R !== undefined) st.g72.e = w.R * sc(); }
        else { if (w.U !== undefined) st.g73.i = w.U * sc(); if (w.W !== undefined) st.g73.k = w.W * sc(); if (w.R !== undefined) st.g73.d = w.R; }
      } else if (nonModal === 70) {
        if (w.P === undefined || w.Q === undefined) alarm(tl('G70 には P（形状の最初の N）と Q（最後の N）が必要です'));
        else {
          const kNs = findN(Math.round(w.P), li), kNf = kNs >= 0 ? findN(Math.round(w.Q), li, kNs) : -1;
          if (kNs < 0 || kNf < 0) alarm(tl('PS0060 シーケンス番号 N{0} が見つかりません', kNs < 0 ? Math.round(w.P) : Math.round(w.Q)));
          else if (stack.some((f) => f.g70)) alarm(tl('G70 の中で G70 は使えません'));
          else g70Frame = { g70: true, ret: pc, endLine: kNf, A: wpos(), start: kNs + 1, loops: [] };
        }
      } else if (nonModal === 74 || nonModal === 75) {
        const k = nonModal, prm = k === 74 ? st.g74 : st.g75;
        if (!hasMove()) { if (w.R !== undefined) prm.e = w.R * sc(); }
        else if (checkFeed()) {
          noCompCycle(k);
          const A = wpos(), T = tgt(A);
          const di = wr.P ? um(wr.P) : 0, dk = wr.Q ? um(wr.Q) : 0, e = prm.e;
          if (k === 74) {
            // 端面方向の突っつき（X を指令しなければ穴あけ）
            const peck = dk > 0 ? dk : Math.abs(T.z - A.z);
            const xs = [];
            if (Math.abs(T.x - A.x) > 1e-6 && di > 0) { const sgx = Math.sign(T.x - A.x); for (let x = A.x; (T.x - x) * sgx > -1e-6; x += sgx * 2 * di) xs.push(x); if (Math.abs(xs[xs.length - 1] - T.x) > 1e-6) xs.push(T.x); }
            else xs.push(T.x);
            const sz = Math.sign(T.z - A.z) || -1;
            for (const x of xs) {
              moveW({ x, z: A.z }, true, null, { noComp: true });
              let z = A.z;
              while ((T.z - z) * sz > 1e-6) {
                const nz = (T.z - (z + sz * peck)) * sz > 0 ? z + sz * peck : T.z;
                moveW({ x, z: nz }, false, null, { noComp: true });
                z = nz;
                if ((T.z - z) * sz > 1e-6) moveW({ x, z: z - sz * e }, true, null, { noComp: true });
              }
              moveW({ x, z: A.z }, true, null, { noComp: true });
            }
            moveW(A, true, null, { noComp: true });
          } else {
            // 外径方向の突っつき（溝入れ）
            const peck = di > 0 ? 2 * di : Math.abs(T.x - A.x);
            const zs = [];
            if (Math.abs(T.z - A.z) > 1e-6 && dk > 0) { const sgz = Math.sign(T.z - A.z); for (let z = A.z; (T.z - z) * sgz > -1e-6; z += sgz * dk) zs.push(z); if (Math.abs(zs[zs.length - 1] - T.z) > 1e-6) zs.push(T.z); }
            else zs.push(T.z);
            const sx = Math.sign(T.x - A.x) || -1;
            for (const z of zs) {
              moveW({ x: A.x, z }, true, null, { noComp: true });
              let x = A.x;
              while ((T.x - x) * sx > 1e-6) {
                const nx = (T.x - (x + sx * peck)) * sx > 0 ? x + sx * peck : T.x;
                moveW({ x: nx, z }, false, null, { noComp: true });
                x = nx;
                if ((T.x - x) * sx > 1e-6) moveW({ x: x - sx * 2 * e, z }, true, null, { noComp: true });
              }
              moveW({ x: A.x, z }, true, null, { noComp: true });
            }
            moveW(A, true, null, { noComp: true });
          }
        }
      } else if (nonModal === 76) {
        const g = st.g76;
        if (!hasMove()) {
          if (w.P !== undefined) { const p = Math.round(w.P); g.m = Math.max(1, Math.floor(p / 10000)); g.r = Math.floor(p / 100) % 100; g.a = p % 100; }
          if (wr.Q) g.qmin = um(wr.Q);
          if (w.R !== undefined) g.fin = Math.abs(w.R * sc());
        } else {
          noCompCycle(76);
          const A = wpos(), T = tgt(A);
          const kH = wr.P ? um(wr.P) : 0, d1 = wr.Q ? um(wr.Q) : 0, lead = w.F ?? st.feed;
          if (!(lead > 0)) alarm(tl('PS0011 G76 にねじのリード F がありません'));
          else if (!(kH > 0) || !(d1 > 0)) alarm(tl('PS0062 G76 にねじ山の高さ P と 1 回目の切込み Q が必要です（例: P920 Q400 ＝ 0.92mm・0.4mm）'));
          else {
            const tap = (w.R || 0) * sc(), sgn = Math.sign(A.x - T.x) || 1, tanA = Math.tan((g.a / 2) * D2R);
            const depths = [];
            let n = 1, d = d1;
            while (d < kH - g.fin - 1e-9 && depths.length < 200) {
              depths.push(d);
              n++;
              const nd = d1 * Math.sqrt(n);
              d = nd - d < g.qmin ? d + g.qmin : nd;
            }
            depths.push(kH - g.fin);
            for (let i = 0; i < g.m; i++) depths.push(kH);
            const sz = Math.sign(T.z - A.z) || -1;
            for (const dd of depths) {
              const shift = sz * dd * tanA;   // 片刃切削：切込むたびに刃の進む側へずらす（逃げ側のフランクは削らない）
              const xr = T.x + sgn * 2 * (kH - dd);
              moveW({ x: xr + 2 * tap, z: A.z + shift }, true, null, { noComp: true });
              moveW({ x: xr, z: T.z }, false, null, { noComp: true, lead });
              moveW({ x: A.x, z: T.z }, true, null, { noComp: true });
              moveW({ x: A.x, z: A.z }, true, null, { noComp: true });
            }
          }
        }
      } else if (w.B !== undefined) {
        alarm(tl('PS0009 B 軸はこの機械にありません'));
      } else if ((st.cycle === 83 || st.cycle === 84) && hasMove() && motionThis < 0) {
        // 端面の穴あけ G83・タップ G84（主軸の中心の穴。戻りは開始点）
        const code = st.cycle, c = st.cyc;
        if (w.R !== undefined) c.R = Math.abs(w.R * sc());
        if (w.Q !== undefined) c.Q = Math.abs(um(wr.Q));
        if (w.P !== undefined) c.P = wr.P.raw.includes('.') ? w.P : w.P / 1000;
        if (checkFeed()) {
          noCompCycle(code);
          const A = wpos(), x = w.X !== undefined ? w.X * sc() : w.U !== undefined ? A.x + w.U * sc() : A.x;
          const zT = w.Z !== undefined ? w.Z * sc() : null;
          const sz = zT !== null ? (Math.sign(zT - A.z) || -1) : (Math.sign(w.W !== undefined ? w.W : -1) || -1);
          const Rz = A.z + sz * (c.R || 0);                       // R = 開始点から R 点までの距離
          const Zb = zT !== null ? zT : w.W !== undefined ? Rz + w.W * sc() : c.z;   // W は R 点から
          if (Zb === null) alarm(tl('G{0} に穴底 Z（W）の指令がありません', code));
          else if ((Zb - Rz) * sz <= 0) alarm(tl('G{0} の穴底が R 点より手前にあります', code));
          else {
            c.z = Zb;
            const N = { noComp: true }, to = (z, rapid, ex2) => moveW({ x, z }, rapid, null, ex2 || N);
            if (Math.abs(x) > 1e-6) warnOnce('cyc83x', tl('G{0} は X0.（主軸の中心）で使います（回転工具はこの機械にありません）', code));
            moveW({ x, z: A.z }, true, null, N);
            to(Rz, true);
            if (code === 83) {
              const q = c.Q > 0 ? c.Q : Math.abs(Zb - Rz);
              let d = Rz, n = 0;
              while ((Zb - d) * sz > 1e-9 && n++ < 2000) {
                const nd = (Zb - (d + sz * q)) * sz > 0 ? d + sz * q : Zb;
                if (n > 1) to(d - sz * Math.min(1, q / 2), true);   // 前の深さの手前まで早送り
                to(nd, false);
                d = nd;
                if ((Zb - d) * sz > 1e-9) to(Rz, true);             // R 点まで戻して切りくずを出す
              }
              if (c.P) act({ type: 'dwell', t: c.P });
              to(A.z, true);
            } else {
              if (st.css) warnOnce('g84css', tl('G84 タップは G97（回転数一定）で使います'));
              if (!st.perRev) warnOnce('g84fr', tl('G84 タップは G99（毎回転送り）で F = ピッチ が分かりやすいです（G98 なら F = S × ピッチ）'));
              const rigid = st.rigid || !opts.needM29;   // 主軸と Z 軸を同期（主軸は NC が回すので M03 は不要）
              if (rigid && !(st.S > 0)) { alarm(tl('タップサイクルに主軸回転数 S がありません')); }
              if (!rigid) {
                warnOnce('float', tl('M29 がないので、主軸と同期しない従来のタップになります（伸び縮みするタップホルダが必要。パラメータ「M29 が必要」がオン）'));
                if (st.spin !== 1) warn(tl('G84 タップは主軸正転（M03）で指令してください'));
              }
              const dir = rigid ? 1 : st.spin || 1, T = { noComp: true, tap: true };
              const turn = (d) => act({ type: 'spindle', dir: d, S: st.S, css: st.css, smax: st.smax });
              if (rigid) turn(dir);
              to(Zb, false, T);
              if (c.P) act({ type: 'dwell', t: c.P });
              turn(-dir);
              to(Rz, false, T);
              turn(rigid ? 0 : dir);   // リジッドタップは戻ったら主軸停止
              if (rigid) st.spin = 0;
              to(A.z, true);
            }
          }
        }
      } else if (st.cycle && hasMove() && motionThis < 0) {
        // 単一形固定サイクル G90 / G92 / G94
        if (w.R !== undefined) st.cyc.R = w.R * sc();
        if (checkFeed()) {
          noCompCycle(st.cycle);
          // X・Z はモーダル（変える方だけ書けばよい）
          const A = wpos(), c = st.cyc;
          const T = {
            x: w.X !== undefined ? w.X * sc() : w.U !== undefined ? A.x + w.U * sc() : c.x !== null ? c.x : A.x,
            z: w.Z !== undefined ? w.Z * sc() : w.W !== undefined ? A.z + w.W * sc() : c.z !== null ? c.z : A.z,
          };
          c.x = T.x; c.z = T.z;
          const r = c.R || 0;
          if (st.cycle === 90) {
            moveW({ x: T.x + 2 * r, z: A.z }, true, null, { noComp: true });
            moveW(T, false, null, { noComp: true });
            moveW({ x: A.x, z: T.z }, false, null, { noComp: true });
            moveW(A, true, null, { noComp: true });
          } else if (st.cycle === 94) {
            moveW({ x: A.x, z: T.z + r }, true, null, { noComp: true });
            moveW(T, false, null, { noComp: true });
            moveW({ x: T.x, z: A.z }, false, null, { noComp: true });
            moveW(A, true, null, { noComp: true });
          } else {
            moveW({ x: T.x + 2 * r, z: A.z }, true, null, { noComp: true });
            moveW(T, false, null, { noComp: true, lead: st.feed });
            moveW({ x: A.x, z: T.z }, true, null, { noComp: true });
            moveW(A, true, null, { noComp: true });
          }
        }
      } else if (cycleThis && !hasMove()) {
        // サイクルの G だけ（次の X/Z で動く）
      } else if (hasMove() || (st.motion >= 2 && ['I', 'K', 'R'].some((k) => w[k] !== undefined))) {
        // 前のブロックが「,C」「,R」なら、U・W や省略した軸は、落とす前のかどの点が基準
        const p0 = wpos(), base = st.virt || p0, to = tgt(base);
        st.virt = null;
        if (corner && st.motion !== 1) alarm(tl('PS0050 「,C」「,R」は G01 の直線のブロックで使います'));
        else if (st.motion === 0) moveW(to, true);
        else if (st.motion === 32) {
          if (!(w.F > 0) && !(st.feed > 0)) alarm(tl('PS0011 G32 にねじのリード F がありません'));
          else { if (st.comp !== 40) warnOnce('g32c', tl('ねじ切り（G32）ではノーズR補正をかけません')); moveW(to, false, null, { noComp: true, lead: st.feed }); }
        } else if (!checkFeed()) { /* アラーム済み */ }
        else if (st.motion === 1 && corner) {
          const nx = peekNext(to), cg = nx.err ? nx : distP(p0, to) < 1e-9 ? { err: tl('PS0055 「,C」「,R」のブロックに移動がありません') } : cornerGeom(toQ(p0), toQ(to), toQ(nx.to), corner.kind, corner.val);
          if (cg.err) alarm(cg.err);
          else if (cg.skip) moveW(to, false);
          else {
            moveW(fromQ(cg.a), false);
            moveW(fromQ(cg.b), false, cg.arc || null);
            st.virt = to;
          }
        } else if (st.motion === 1) moveW(to, false);
        else {
          const cw = st.motion === 2;
          const r = arcCenter(toQ(p0), toQ(to), { I: w.K !== undefined ? w.K * sc() : undefined, J: w.I !== undefined ? w.I * sc() : undefined, R: w.R !== undefined ? w.R * sc() : undefined }, cw);
          if (r.err) alarm(r.err);
          else moveW(to, false, { arc: true, kind: 'arc', ca: r.ca, cb: r.cb, cw, full: r.full, R: r.r, c: { x: r.ca, y: r.cb } });
        }
      }

      // ---- 移動後の M コード ----
      for (const m of ms) {
        if (m === 5) { st.spin = 0; act({ type: 'spindle', dir: 0, S: st.S, css: st.css, smax: st.smax }); }
        else if (m === 9) { st.cool = false; act({ type: 'coolant', on: false }); }
        else if (m === 35) { st.wheel = 0; act({ type: 'wheel', on: false }); }
        else if (m === 0 || m === 1) act({ type: 'stop', optional: m === 1 });
        else if (m === 2 || m === 30) {
          if (!inMain()) warn(tl('M{0} がサブプログラムの中にあります', m));
          act({ type: 'end', code: m }); ended = true;
        }
      }

      step.modal = modalText();
      step.F = st.feed; step.S = st.S;
      step.off = offNow();
      step.snap = snapshot();
      steps.push(step);
      if (blockAlarm) { ended = true; break; }

      // ---- G70：形状のブロックを実行して開始点へ戻る ----
      if (g70Frame) { stack.push(g70Frame); pc = g70Frame.start - 1; continue; }
      const top = stack[stack.length - 1];
      if (top && top.g70 && li === top.endLine) {
        const s2 = { line: li, text: trimmed, actions: [] };
        curStep = s2;
        moveW(top.A, true, null, { noComp: true });
        s2.modal = modalText(); s2.off = offNow(); s2.snap = snapshot(); s2.F = st.feed; s2.S = st.S;
        if (s2.actions.length) steps.push(s2);
        stack.pop(); pc = top.ret;
        continue;
      }

      // ---- サブプログラムの呼び出し・戻り ----
      if (callSub) {
        const s0 = progAt[callSub.num] + 1;
        stack.push({ ret: pc, start: s0, left: callSub.rep, num: callSub.num, loops: [] });
        pc = s0;
      } else if (ret) {
        if (inMain()) {
          if (!opts.mdi) warn(tl('メインプログラムの M99 です（先頭に戻る繰り返しはしません。プログラム終了として扱います）'));
          act({ type: 'end', code: 99 }); ended = true;
        } else {
          const fr = stack[stack.length - 1];
          fr.loops = [];
          if (--fr.left > 0) { pc = fr.start; if (fr.macro) L = fr.args.slice(); }
          else { stack.pop(); pc = fr.ret; if (fr.macro) L = fr.saved; }
        }
      }
    }
    if (!ended && !opts.mdi && steps.length) warnings.push({ line: steps[steps.length - 1].line, msg: tl('プログラム終了（M30）がありません') });

    function snapshot() {
      return {
        motion: st.motion, feed: st.feed, perRev: st.perRev, scale: st.scale, wcs: st.wcs, comp: st.comp,
        css: st.css, S: st.S, smax: st.smax, ofsNo: st.ofsNo, tool: st.tool, cycle: st.cycle,
      };
    }
    function modalText() {
      const g2 = (n) => 'G' + String(n).padStart(2, '0');
      return [g2(st.motion), 'G18', st.scale === 1 ? 'G21' : 'G20', 'G' + st.comp, 'G' + st.wcs, st.css ? 'G96' : 'G97', st.perRev ? 'G99' : 'G98', st.cycle ? 'G' + st.cycle : 'G80'].join(' ');
    }

    applyComp(recs, alarms, steps);
    return { steps, alarms, warnings, modal: snapshot() };
  }

  // 記録した動作にノーズR補正をかけ、機械座標の点列（act.pts）を入れる
  function applyComp(recs, alarms, steps) {
    const isXY = (r) => r.kind === 'arc' || (r.kind === 'line' && Math.hypot(r.b.x - r.a.x, r.b.y - r.a.y) > 1e-6);
    let cur = null, compPrev = 40, curTip = null;
    const fail = (r, msg) => {
      alarms.push({ line: r.line, msg });
      r.act.type = 'alarm'; r.act.msg = msg;
      const si = steps.findIndex((s) => s.actions.includes(r.act));
      if (si >= 0) { const s = steps[si], k = s.actions.indexOf(r.act); s.actions.length = k + 1; steps.length = si + 1; }
      return true;
    };
    const plain = (r) => {
      if (r.kind === 'mach') { r.act.pts = [{ x: r.mto.x, z: r.mto.z }]; return; }
      if (r.arc) r.act.pts = arcPts(r.a, r.b, r.ca, r.cb, r.cw, r.full).pts.map((q) => toM(q, r.off));
      else r.act.pts = [toM(r.b, r.off)];
    };
    // 補正後の点（ノーズの中心）→ 仮想刃先の位置（機械座標）
    const M = (q, r) => toM({ x: q.x + r.tip[0] * r.D, y: q.y + r.tip[1] * r.D }, r.off);
    const nextXY = (i) => {
      for (let j = i + 1; j < recs.length; j++) {
        const r = recs[j];
        if (r.kind === 'mach') return null;
        if (r.comp === 40) return { cancel: r };
        if (isXY(r)) return { seg: r };
      }
      return null;
    };
    for (let i = 0; i < recs.length; i++) {
      const r = recs[i];
      if (r.act.type !== 'move') break;
      const side = r.comp === 41 ? 1 : r.comp === 42 ? -1 : 0;
      if (r.kind === 'mach') { cur = null; plain(r); compPrev = 40; continue; }
      if (!side) {
        if (compPrev !== 40 && cur) {
          if (r.arc) { fail(r, tl('PS0034 ノーズR補正の取消し（G40）のブロックに円弧は使えません')); return; }
          r.act.pts = [toM(r.b, r.off)];
          cur = null;
        } else plain(r);
        compPrev = 40;
        continue;
      }
      const rad = r.D;
      if (!isXY(r)) { if (cur) r.act.pts = [M(cur, r)]; else plain(r); compPrev = r.comp; continue; }
      if (rad <= 0) { plain(r); cur = null; compPrev = 40; continue; }
      const startup = compPrev === 40 || !cur;
      if (startup && r.arc) { fail(r, tl('PS0034 ノーズR補正のスタートアップ（G41/G42 の最初の移動）に円弧は使えません')); return; }
      const nx = nextXY(i);
      let endPt;
      const Ek = (g) => { const t = tanAt(g, true), n = left(t); return { x: g.b.x + n.x * side * rad, y: g.b.y + n.y * side * rad }; };
      const Sk = (g) => { const t = tanAt(g, false), n = left(t); return { x: g.a.x + n.x * side * rad, y: g.a.y + n.y * side * rad }; };
      if (startup) {
        const base = nx && nx.seg ? nx.seg : r;
        if (base === r) endPt = Ek(r);
        else { endPt = Sk(base); nx.seg._start = endPt; }
        r.act.pts = [M(endPt, r)];
        cur = endPt; compPrev = r.comp; curTip = r.tip;
        continue;
      }
      const sp = r._start || cur;
      const prim = offPrim(r, side, rad);
      if (prim.kind === 'circle' && prim.R <= 1e-6) { fail(r, tl('PS0041 ノーズR補正で干渉（円弧の半径がノーズR より小さい）')); return; }
      if (nx && nx.seg) {
        const g = nx.seg, tk = tanAt(r, true), tn = tanAt(g, false);
        const cross = tk.x * tn.y - tk.y * tn.x, dot = tk.x * tn.x + tk.y * tn.y;
        const e = Ek(r), s = Sk(g);
        if (Math.hypot(e.x - s.x, e.y - s.y) < 1e-6) { endPt = e; g._start = e; }
        else if (side * cross > 1e-9 && dot > -0.9999) {
          const P = r.b, cand = intersect(prim, offPrim(g, side, rad));
          if (!cand.length) { fail(r, tl('PS0033 ノーズR補正の交点が求まりません')); return; }
          cand.sort((a, b) => Math.hypot(a.x - P.x, a.y - P.y) - Math.hypot(b.x - P.x, b.y - P.y));
          endPt = cand[0]; g._start = endPt;
        } else {
          endPt = e; g._start = s;
          g._corner = { c: { x: r.b.x, y: r.b.y }, from: e, to: s, cw: side > 0 };
        }
      } else endPt = Ek(r);
      const pts = [];
      if (r._corner) {
        const k = r._corner;
        for (const q of arcPts({ x: k.from.x, y: k.from.y }, { x: k.to.x, y: k.to.y }, k.c.x, k.c.y, k.cw, false).pts) pts.push(M(q, r));
      }
      if (prim.kind === 'line') {
        const dx = endPt.x - sp.x, dy = endPt.y - sp.y, t = tanAt(r, false);
        if (dx * t.x + dy * t.y < -1e-4) { fail(r, tl('PS0041 ノーズR補正で干渉（補正すると経路が逆向きになり、削り込みます）')); return; }
        pts.push(M(endPt, r));
      } else {
        const res = arcPts({ x: sp.x, y: sp.y }, { x: endPt.x, y: endPt.y }, r.c.x, r.c.y, r.cw, r.full && Math.hypot(sp.x - endPt.x, sp.y - endPt.y) < 1e-6);
        const orig = arcPts(r.a, r.b, r.ca, r.cb, r.cw, r.full).sweep;
        if (Math.abs(res.sweep) > Math.abs(orig) + 0.2 && !r.full) { fail(r, tl('PS0041 ノーズR補正で干渉（円弧が短すぎて補正できません）')); return; }
        for (const q of res.pts) pts.push(M(q, r));
      }
      r.act.pts = pts;
      cur = endPt; compPrev = r.comp;
    }
    for (const r of recs) if (r.act.type === 'move' && !r.act.pts) plain(r);
    void curTip;
  }

  /** 行の中の #変数の参照を、実際の番号と値にして返す（変数画面用）。[{ ref, n, v }] */
  function varRefs(text, getVar) {
    const body = String(text).replace(/\([^)]*\)/g, ' ').replace(/;.*$/, '').toUpperCase();
    const ex = makeExpr(getVar), out = [], seen = new Set();
    for (let i = 0; i < body.length; i++) {
      if (body[i] !== '#') continue;
      try {
        const r = ex.read(body, i + 1, false), n = Math.round(r.v === undefined ? 0 : r.v);
        const ref = body.slice(i, r.end).replace(/\s+/g, '');
        if (!seen.has(ref)) { seen.add(ref); out.push({ ref, n, v: getVar(n) }); }
      } catch (e) { /* 読めない参照は飛ばす */ }
    }
    return out;
  }
  global.NC = { interpret, parseLine, rapidTime, rapidProgress, TIP, varRefs, ARG, GCYC };
})(typeof window !== 'undefined' ? window : globalThis);
