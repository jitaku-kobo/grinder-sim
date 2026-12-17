/* CNC 円筒研削盤シミュレータ - 運転制御・CNC 画面・機械操作盤（CNC 旋盤シミュレータの app.js を研削盤用に直したもの） */
(function () {
  'use strict';
  const $ = (id) => document.getElementById(id);
  const SPEC = Grinder3D.SPEC, WH = SPEC.wheel;

  // ================= 定数 =================
  const RAPID = SPEC.rapid;          // 早送り mm/min（X は半径値）
  const ACC = SPEC.accel;
  const SPN_ACC = 400;               // 工作主軸の加減速 min⁻¹/s
  const WHL_ACC = 500;               // 砥石軸の加減速 min⁻¹/s（起動に約 4 秒）
  const HND_MAX = 2000;              // ハンドル送りの上限 mm/min
  const LH = 20, PAD = 6;            // エディタの 1 行の高さ・上の余白
  const AX = ['x', 'z'];
  const NOFS = 32;                   // 補正の組数
  const DZW = 0.5;                   // 砥石の外周の形を持つ間隔 mm
  const NW = Math.round(WH.W / DZW);
  const TAU = 0.35;                  // 研削の弾性変形（たわみ）が戻る速さ（時定数 秒）
  const GRATIO = 60;                 // 研削比（削ったワークの体積 ÷ 減った砥石の体積）
  const QWARN = 3, QMAX = 9;         // 比研削量 Q' mm³/(mm·s)：焼けの注意 / 過負荷のアラーム
  const GAUGE_T = 1.0;               // 定寸装置のアームの動き 秒
  const GAUGE_RANGE = 0.6;           // 定寸装置の測定範囲（直径の差 ±mm）
  const WORKS = {
    step: { name: '段付き軸（φ30・φ50・φ40、長さ 200）', len: 200, steps: [[0, 40, 30.3], [40, 120, 50.3], [120, 200, 40.3]] },
    straight: { name: 'まっすぐな軸（φ40、長さ 200）', len: 200, steps: [[0, 200, 40.3]] },
    long: { name: '長い軸（φ25・φ35、長さ 320）', len: 320, steps: [[0, 40, 25.3], [40, 320, 35.3]] },
  };
  const DEFAULT_MODAL = { motion: 0, feed: 0, perRev: false, scale: 1, wcs: 54, comp: 40, css: false, S: 0, smax: 0, ofsNo: 0, tool: 0, cycle: 0 };
  const FEED_OV = [0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130, 140, 150];
  const JOG_FEEDS = [0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000];
  const SP_OV = [50, 60, 70, 80, 90, 100, 110, 120];

  const store = {
    get(k, d) { try { const v = localStorage.getItem(k); return v === null ? d : JSON.parse(v); } catch (e) { return d; } },
    set(k, v) { try { localStorage.setItem(k, JSON.stringify(v)); } catch (e) { /* 保存できない環境 */ } },
  };

  // ================= 設定・状態 =================
  const cfg0 = store.get('grsim.cfg', {});
  const cfg = {
    work: WORKS[cfg0.work] ? cfg0.work : 'step', res: cfg0.res || 0.05,
    view: Object.assign({ path: true, cover: true, chips: true }, cfg0.view || {}),
    resetCommons: cfg0.resetCommons ?? false, gauge: cfg0.gauge ?? true, defl: cfg0.defl ?? true,
    linRapid: cfg0.linRapid ?? false, autoMeasure: cfg0.autoMeasure ?? true, needRef: cfg0.needRef ?? false, v: 1,
  };
  const saveCfg = () => store.set('grsim.cfg', cfg);
  const toolIdx = { 1: { type: 'wheel' } };   // 砥石は 1 枚（T01）。補正 01 = 左の側面、02 = 右の側面
  const ofs = loadOfs();
  const saveOfs = () => store.set('grsim.ofs', ofs);
  const macroVars = store.get('grsim.vars', {});
  const ovr = { feed: 100, rapid: 100, spindle: 100, speed: 3, single: false, skip: false, opt: false, jogFeed: 100, rapidJog: false };

  // 砥石：外周の半径を幅方向 0.5mm ごとに持つ（ドレッシング・摩耗で減る）。dNom = NC の補正が思っている外径
  const wheel = loadWheel();
  const saveWheel = () => store.set('grsim.wheel', { prof: Array.from(wheel.prof, (v) => +v.toFixed(5)), dNom: wheel.dNom, dressed: wheel.dressed });
  const sim = {
    mode: 'REF', run: 'reset', alarm: null, emg: false, done: false,
    ref: { x: !cfg.needRef, z: !cfg.needRef },
    pos: { x: 0, z: 0 },
    tool: 1, ofsNo: 0, spin: 0, S: 0, css: false, smax: 0, sAct: 0, ox: 0,
    whOn: false, whRpm: 0,
    cool: false, door: 0, doorTarget: 0, tail: 1, tailPos: 1,
    gauge: 0, gaugePos: 0, gTarget: null,
    defl: 0, contactT: -1e9, rate: 0, qw: 0,
    modal: { ...DEFAULT_MODAL }, src: 'MEM', prog: null, si: 0, ai: 0, as: null, entered: -1, curStep: null,
    time: 0, removed: 0, frameRemoved: 0, parts: 0, rel: { x: 0, z: 0 },
    jog: null, hnd: { axis: 'x', mul: 1, q: 0 }, refMove: null, feedNow: 0, moving: false, holdPending: false,
    mvars: {}, runLib: null, alarmHist: [],
  };
  {
    const last = store.get('grsim.machine', null);
    if (last && last.pos && AX.every((k) => Number.isFinite(last.pos[k])) && !cfg.needRef) sim.pos = { ...last.pos };
  }
  let noAutoSave = false;
  const saveMachine = () => { if (!noAutoSave) { store.set('grsim.machine', { pos: sim.pos }); saveWheel(); } };
  setInterval(saveMachine, 2000);
  window.addEventListener('pagehide', saveMachine);

  function newWheelProf() {
    // 新しい砥石は少し振れ・形くずれがある（使う前にドレッシングで取る）
    const p = new Float32Array(NW), ph = Math.random() * 6;
    for (let k = 0; k < NW; k++) p[k] = WH.D / 2 + 0.012 + 0.008 * Math.sin(ph + k * 0.21) + Math.random() * 0.004;
    return p;
  }
  function loadWheel() {
    const s = store.get('grsim.wheel', null);
    if (s && Array.isArray(s.prof) && s.prof.length === NW && s.prof.every((v) => v > 100 && v < 260)) return { prof: Float32Array.from(s.prof), dNom: s.dNom, dressed: !!s.dressed };
    return { prof: newWheelProf(), dNom: WH.D, dressed: false };
  }
  let maxProfC = 0, minProfC = 0;
  function wheelStat() {
    let mx = 0, mn = 1e9;
    for (let k = 0; k < NW; k++) { mx = Math.max(mx, wheel.prof[k]); mn = Math.min(mn, wheel.prof[k]); }
    maxProfC = mx; minProfC = mn;
    return { mx, mn };
  }
  wheelStat();
  function loadOfs() {
    const z = () => Array.from({ length: NOFS + 1 }, () => ({ x: 0, z: 0, r: 0, t: 0 }));
    const s = store.get('grsim.ofs', null);
    const o = { wcs: {}, G: z(), W: z() };
    if (s && Array.isArray(s.G) && s.G.length === NOFS + 1) { o.G = s.G; o.W = s.W; o.wcs = s.wcs || {}; }
    for (let g = 54; g <= 59; g++) o.wcs[g] = Object.assign({ x: 0, z: 0 }, o.wcs[g] || {});
    o.fresh = !s;
    return o;
  }
  const ofsVal = (n) => (n > 0 && n <= NOFS ? { x: ofs.G[n].x + ofs.W[n].x, z: ofs.G[n].z + ofs.W[n].z, r: 0, tip: 0 } : { x: 0, z: 0, r: 0, tip: 0 });
  const offOf = (m) => { const w = ofs.wcs[m.wcs] || { x: 0, z: 0 }, o = ofsVal(m.ofsNo); return { x: w.x + o.x, z: w.z + o.z }; };
  const f3 = (v) => { if (Math.abs(v) < 0.0005) v = 0; return ((v < 0 ? '-' : '') + Math.abs(v).toFixed(3)).padStart(9, ' '); };
  const fmtTime = (s) => { const m = Math.floor(s / 60), r = s - m * 60; return String(m).padStart(2, '0') + ':' + r.toFixed(1).padStart(4, '0'); };
  const isAuto = () => sim.run === 'run' || sim.run === 'hold' || sim.run === 'stop';
  const tcode = () => String(sim.tool).padStart(2, '0') + String(sim.ofsNo).padStart(2, '0');

  // ================= 3D =================
  const v3 = Grinder3D.create($('three'));
  v3.hideCam.on = cfg.view.cover;
  let stock = null, LW = 200;           // ワーク・その長さ（プログラムの Z0 = ワークの右端）
  function placeStock() {
    if (stock) stock.dispose();
    const W = WORKS[cfg.work];
    LW = W.len;
    const prof = (h) => { for (const [a, b, d] of W.steps) if (h >= a && h < b) return d; return W.steps[W.steps.length - 1][2]; };
    const dmax = Math.max(...W.steps.map((s) => s[2]));
    stock = new Stock(dmax, W.len, 0, 0, cfg.res, prof);
    stock.mat.dispose();
    stock.mat = new THREE.MeshStandardMaterial({ vertexColors: true, metalness: 0.75, roughness: 0.3, envMap: v3.envMap, envMapIntensity: 0.6 });
    stock.mesh.material = stock.mat;
    v3.setStock(stock.mesh, { len: W.len, rAt: (h) => stock.outerAt(h) });
    v3.clearChips();
  }
  /** 砥石とワークから補正を入れ直す：01 = 砥石の左の側面、02 = 右の側面。X は NC が思っている砥石の外径（dNom）から */
  function measure(msg) {
    const x = +(wheel.dNom - 2 * SPEC.C0).toFixed(3), z1 = +(LW - SPEC.zref).toFixed(3);
    ofs.G[1] = { x, z: z1, r: 0, t: 0 }; ofs.G[2] = { x, z: +(z1 - WH.W).toFixed(3), r: 0, t: 0 };
    ofs.W[1] = { x: 0, z: 0, r: 0, t: 0 }; ofs.W[2] = { x: 0, z: 0, r: 0, t: 0 };
    saveOfs(); renderOfs();
    if (msg) addMsg('info', msg);
  }

  // ---- 経路（テーブルの上：h = 主軸台のセンタの先から、r = 砥石の当たる半径）----
  const tipOf = (pos) => ({ h: SPEC.zref + pos.z + WH.W / 2, r: SPEC.C0 + pos.x / 2 - wheel.dNom / 2 });
  function rapidPos(p0, q, u, lin) {
    const D = Math.max(Math.abs(q.x - p0.x) / 2, Math.abs(q.z - p0.z));
    if (lin) { const k = D > 0 ? u / D : 1; return { x: p0.x + (q.x - p0.x) * k, z: p0.z + (q.z - p0.z) * k }; }
    const dx = q.x - p0.x, dz = q.z - p0.z;
    return { x: p0.x + Math.sign(dx) * Math.min(2 * u, Math.abs(dx)), z: p0.z + Math.sign(dz) * Math.min(u, Math.abs(dz)) };
  }
  const rapidD = (p, q) => Math.max(Math.abs(q.x - p.x) / 2, Math.abs(q.z - p.z));
  const segLen = (p, q) => Math.hypot((q.x - p.x) / 2, q.z - p.z);
  const lerp = (p, q, k) => ({ x: p.x + (q.x - p.x) * k, z: p.z + (q.z - p.z) * k });
  const whTarget = () => (sim.whOn && !sim.emg ? Math.min(WH.maxRpm, (WH.vRated * 60000) / (Math.PI * 2 * maxProfC)) : 0);
  function buildPath(prog, start) {
    const rap = [], fed = [];
    let p = { ...start.pos }, t = 0, cutLen = 0, whOn = sim.whOn;
    const push = (arr, a, b) => { const A = tipOf(a), B = tipOf(b); arr.push(A.h, A.r, 0, B.h, B.r, 0); };
    const v = RAPID / 60;
    for (const s of prog.steps) {
      for (const a of s.actions) {
        if (a.type === 'move' && a.pts) {
          if (a.rapid) {
            const q = a.pts[a.pts.length - 1];
            if (a.lin) push(rap, p, q);
            else {
              const br = [...new Set([Math.abs(q.x - p.x) / 2, Math.abs(q.z - p.z)].filter((d) => d > 1e-6))].sort((x, y) => x - y);
              let pp = p;
              for (const u of br) { const n = rapidPos(p, q, u, false); push(rap, pp, n); pp = n; }
            }
            t += NC.rapidTime(rapidD(p, q), v, ACC);
            p = q;
          } else {
            for (const q of a.pts) { const d = segLen(p, q); push(fed, p, q); cutLen += d; if (a.feed > 0) t += (d / a.feed) * 60; p = q; }
          }
        } else if (a.type === 'dwell') t += a.t;
        else if (a.type === 'gauge') t += GAUGE_T;
        else if (a.type === 'wheel') { if (a.on && !whOn) t += WH.maxRpm * 0.8 / WHL_ACC; whOn = a.on; }
        else if (a.type === 'spindle') t += 0.5;
      }
    }
    v3.setPath(rap, fed);
    return { t, cutLen };
  }

  // ================= 解析 =================
  function ncOpts(mdi) {
    return {
      tools: toolIdx, wcs: ofs.wcs, ofs: ofsVal, blockSkip: ovr.skip, rapidLinear: cfg.linRapid, mdi, mainLines,
      vars: Object.assign({}, macroVars), commons: { ...sim.mvars },
      grind: { dresser: SPEC.dresser, width: WH.W, zref: SPEC.zref, gap: SPEC.gap, infeed: SPEC.infeed, gauge: cfg.gauge, over: 0.05 },
      start: { pos: { ...sim.pos }, tool: sim.tool, ofsNo: sim.ofsNo, spin: sim.spin, S: sim.S, css: false, smax: 0, cool: sim.cool, modal: { ...sim.modal } },
    };
  }
  let preview = null;
  function compilePreview() {
    clearTimeout(compileTimer); compileTimer = 0;
    commitEditor();
    preview = NC.interpret(buildSrc(), ncOpts(false));
    const est = buildPath(preview, ncOpts(false).start);
    marks = new Map();
    for (const w of preview.warnings) if (w.line < mainLines) marks.set(w.line, 'warn');
    for (const a of preview.alarms) if (a.line < mainLines) marks.set(a.line, 'alarm');
    renderGutter();
    showParseMsgs();
    $('progInfo').textContent = tl('{0} ブロック ・ 予測 {1} ・ 研削送り {2} mm', preview.steps.length, fmtTime(est.t), est.cutLen.toFixed(1));
  }

  // ================= アラーム・状態 =================
  function setRun(r) {
    sim.run = r;
    document.body.dataset.state = sim.emg ? 'emg' : sim.alarm ? 'alarm' : r;
    ta.readOnly = !(sim.mode === 'EDIT' && !isAuto());
    $('editHint').hidden = sim.mode === 'EDIT';
  }
  function raise(msg, opt = {}) {
    sim.alarm = msg;
    sim.jog = null; sim.refMove = null; sim.hnd.q = 0;
    if (opt.stopSpindle) { sim.spin = 0; }
    if (sim.run === 'run') sim.run = 'hold';
    setRun(sim.run);
    const ln = sim.src === 'MEM' ? curLine() : -1;
    addMsg('alarm', tl('アラーム: ') + msg, ln);
    sim.alarmHist.unshift({ t: new Date(), msg });
    if (sim.alarmHist.length > 30) sim.alarmHist.pop();
    const b = $('alarmBanner');
    b.textContent = '⚠ ' + msg;
    b.hidden = false;
    renderAlarms();
  }
  const curLine = () => (sim.curStep ? sim.curStep.line : -1);
  function programEnd(code) {
    const wasMem = sim.src === 'MEM';
    if (wasMem || code === 30 || code === 2) { sim.spin = 0; sim.cool = false; sim.gauge = 0; }
    sim.curStep = null; sim.si = 0; sim.ai = 0; sim.as = null; sim.entered = -1;
    setRun('reset');
    sim.done = true;
    if (wasMem && code !== undefined) {
      sim.parts++;
      sim.modal = { ...DEFAULT_MODAL, ofsNo: sim.ofsNo, tool: sim.tool };
      addMsg('ok', tl('プログラム終了（M{0}）　サイクルタイム {1}　研削した体積 {2} mm³', code, fmtTime(sim.time), sim.removed.toFixed(0)));
    } else if (wasMem) addMsg('warn', tl('プログラムの最後に到達しました（M30 がありません）'));
    else addMsg('info', tl('MDI の実行が終わりました'));
    compilePreview();
  }

  // ================= 主軸（工作主軸・砥石軸） =================
  function spindleTarget() {
    if (!sim.spin || sim.emg) return 0;
    return sim.spin * Math.min(SPEC.maxRpm, sim.S * ovr.spindle / 100);
  }
  function spinStep(dt) {
    const tgt = spindleTarget();
    sim.sAct += Math.sign(tgt - sim.sAct) * Math.min(Math.abs(tgt - sim.sAct), SPN_ACC * dt);
    const wt = whTarget();
    sim.whRpm += Math.sign(wt - sim.whRpm) * Math.min(Math.abs(wt - sim.whRpm), (wt < sim.whRpm ? WHL_ACC * 0.6 : WHL_ACC) * dt);
  }
  const whSpeed = () => (Math.PI * 2 * maxProfC * sim.whRpm) / 60000;   // 砥石の周速 m/s
  const whReady = () => sim.whOn && whTarget() > 0 && sim.whRpm >= whTarget() * 0.95;

  // ================= 運転（自動） =================
  function currentAction() {
    const steps = sim.prog.steps;
    for (;;) {
      if (sim.si >= steps.length) { programEnd(); return null; }
      const s = steps[sim.si];
      if (sim.entered !== sim.si) { sim.entered = sim.si; sim.curStep = s; }
      if (sim.ai < s.actions.length) return s.actions[sim.ai];
      if (s.snap) sim.modal = { ...s.snap };
      sim.si++; sim.ai = 0; sim.as = null;
      if (ovr.single && s.actions.length && !s.macro) { setRun('stop'); return null; }
    }
  }
  function nextAct() { sim.ai++; sim.as = null; }
  function timed(T, budget) {
    if (!sim.as) sim.as = { left: T, T };
    const use = Math.min(budget, sim.as.left);
    sim.as.left -= use;
    sim.time += use;
    if (sim.as.left <= 1e-9) nextAct();
    return budget - use;
  }
  function execRapid(a, budget) {
    const q = a.pts[a.pts.length - 1];
    sim.ox = a.ox;
    if (!sim.as || sim.as.ov !== ovr.rapid) {
      const p0 = { ...sim.pos }, D = rapidD(p0, q), v = (RAPID / 60) * ovr.rapid / 100;
      sim.as = { p0, D, v, T: NC.rapidTime(D, v, ACC), t: 0, ov: ovr.rapid };
    }
    const s = sim.as;
    if (s.D < 1e-9) { nextAct(); return budget; }
    const use = Math.min(budget, s.T - s.t, 0.05);
    const u0 = NC.rapidProgress(s.t, s.D, s.v, ACC), u1 = NC.rapidProgress(s.t + use, s.D, s.v, ACC);
    const n = Math.max(1, Math.ceil((u1 - u0) / 2));
    for (let k = 1; k <= n; k++) {
      const u = NC.rapidProgress(s.t + (use * k) / n, s.D, s.v, ACC);
      if (!moveTo(rapidPos(s.p0, q, u, a.lin), true)) return 0;
    }
    s.t += use;
    sim.time += use;
    sim.feedNow = s.v * 60;
    if (s.t >= s.T - 1e-9) { if (!moveTo({ ...q }, true)) return 0; nextAct(); }
    return budget - use;
  }
  /** 定寸装置の読み（ゲージの位置の直径。測っていなければ null） */
  function gaugeDia() {
    if (!cfg.gauge || sim.gaugePos < 0.999 || !stock) return null;
    const r = stock.outerAt(SPEC.zref + sim.pos.z + WH.W / 2);
    return r > 0 ? 2 * r : null;
  }
  function execFeed(a, budget) {
    sim.ox = a.ox;
    if (!sim.as) sim.as = { k: 0 };
    let left = budget;
    while (left > 1e-12 && sim.run === 'run') {
      const rate = Math.min(20000, a.feed * ovr.feed / 100);
      sim.feedNow = rate;
      if (rate <= 0) { if (a.feed <= 0) raise(tl('PS0011 送り速度が 0 です')); return 0; }
      // 定寸装置の信号で送りを切り替える（P9101 K1）
      if (a.gauge) {
        const d = gaugeDia();
        if (d === null) { raise(tl('EX1021 定寸装置が測定位置にありません')); return 0; }
        const e = d - sim.gTarget;
        if (e <= a.gauge.sig + 1e-6) {
          addMsg('info', a.gauge.stage === 'r' ? tl('定寸装置: 粗研終了の信号（残り {0} µm）→ 精研送りへ', Math.round(e * 1000)) : tl('定寸装置: 精研終了の信号（残り {0} µm）→ スパークアウトへ', Math.round(e * 1000)), curLine());
          nextAct(); return left;
        }
      }
      const v = rate / 60;
      const chunk = Math.min(left, 0.02);
      const q = a.pts[sim.as.k];
      const d = segLen(sim.pos, q);
      const can = v * chunk;
      if (can >= d) {
        if (!moveTo({ ...q }, false)) return 0;
        const t = d / v;
        left -= t; sim.time += t; spinStep(t);
        sim.as.k++;
        if (sim.as.k >= a.pts.length) {
          if (a.gauge && a.gauge.stage === 'f') { raise(tl('EX1020 定寸信号が入りません（精研の送りの終わりまで来ても寸法になりませんでした。砥石の補正・ゲージを確認）')); return 0; }
          nextAct(); return left;
        }
      } else {
        const k = can / d, p = sim.pos;
        if (!moveTo({ x: p.x + (q.x - p.x) * k, z: p.z + (q.z - p.z) * k }, false)) return 0;
        left -= chunk; sim.time += chunk; spinStep(chunk);
      }
    }
    return left;
  }
  /** 定寸装置のアームを動かす（終わるまで待つ） */
  function execGauge(a, budget) {
    if (!sim.as) {
      if (!cfg.gauge) { raise(tl('EX1022 この機械に定寸装置がありません（パラメータ）')); return 0; }
      if (a.on) {
        const h = SPEC.zref + sim.pos.z + WH.W / 2, r = stock ? stock.outerAt(h) : 0;
        if (!(r > 0)) { raise(tl('EX1023 定寸装置を下ろす位置にワークがありません')); return 0; }
        const tgt = a.target ?? 2 * r;
        if (Math.abs(2 * r - tgt) > GAUGE_RANGE) { raise(tl('EX1024 定寸装置の測定範囲外です（ゲージの位置の径 φ{0}、目標 φ{1}）', (2 * r).toFixed(3), tgt.toFixed(3))); return 0; }
        sim.gTarget = tgt;
      }
      sim.gauge = a.on ? 1 : 0; sim.as = { g: true };
    }
    const left = Math.abs(sim.gauge - sim.gaugePos) * GAUGE_T;
    if (left < 1e-6) { sim.gaugePos = sim.gauge; nextAct(); return budget; }
    const use = Math.min(budget, left);
    sim.gaugePos += Math.sign(sim.gauge - sim.gaugePos) * use / GAUGE_T;
    sim.time += use;
    return budget - use;
  }
  function exec(a, budget) {
    switch (a.type) {
      case 'move': return a.rapid ? execRapid(a, budget) : execFeed(a, budget);
      case 'dwell': return timed(a.t, budget);
      case 'toolchange': sim.tool = a.tool; nextAct(); return budget;
      case 'ofs': sim.ofsNo = a.no; nextAct(); return budget;
      case 'smax': nextAct(); return budget;
      case 'spindle': {
        if (!sim.as) {
          if (a.dir && sim.door > 0.05) { raise(tl('EX1001 扉が開いているため工作主軸を回せません')); return 0; }
          if (a.dir && sim.tailPos < 0.999) { raise(tl('EX1002 心押し台が後退しているため工作主軸を回せません（ワークをセンタで支えてから）')); return 0; }
          sim.spin = a.dir; sim.S = a.S;
          sim.as = { wait: true };
        }
        const need = Math.abs(spindleTarget() - sim.sAct) / SPN_ACC;
        if (need < 1e-4) { nextAct(); return budget; }
        const use = Math.min(budget, need, 0.05);
        sim.time += use; spinStep(use);
        return budget - use;
      }
      case 'wheel': {
        if (!sim.as) {
          if (a.on && sim.door > 0.05) { raise(tl('EX1001 扉が開いているため砥石を回せません')); return 0; }
          sim.whOn = a.on; sim.as = { w: true };
          if (!a.on) { nextAct(); return budget; }
        }
        // 起動：定格の回転に上がるまで待つ
        const need = Math.abs(whTarget() - sim.whRpm) / WHL_ACC;
        if (need < 1e-3) { nextAct(); return budget; }
        const use = Math.min(budget, need, 0.05);
        sim.time += use; spinStep(use);
        return budget - use;
      }
      case 'gauge': return execGauge(a, budget);
      case 'coolant': sim.cool = a.on; nextAct(); return budget;
      case 'setvar': sim.mvars[a.n] = a.v; nextAct(); return budget;
      case 'dressed': {
        for (const n of [1, 2]) ofs.G[n].x = +(ofs.G[n].x + a.dx).toFixed(4);
        wheel.dNom = +(wheel.dNom + a.dx).toFixed(4); wheel.dressed = true;
        saveOfs(); saveWheel(); renderOfs(); wheelStat();
        addMsg('ok', tl('ドレッシング {0} 回（1 回 {1} mm）: 砥石の外径 φ{2}、補正 01・02 の X 形状を {3} 直しました', a.k, a.a.toFixed(3), wheel.dNom.toFixed(3), a.dx.toFixed(3)), curLine());
        if (wheel.dNom < WH.Dmin) raise(tl('EX1030 砥石が使用限度径 φ{0} を下回りました（砥石を交換します）', WH.Dmin));
        nextAct(); return budget;
      }
      case 'stop':
        nextAct();
        if (!a.optional || ovr.opt) {
          setRun('stop');
          addMsg('info', a.msg ? tl('メッセージ（#3006）: {0} — サイクルスタートで再開', a.msg) : a.optional ? tl('オプショナルストップ（M01）— サイクルスタートで再開') : tl('プログラムストップ（M00）— サイクルスタートで再開'), curLine());
          return 0;
        }
        return budget;
      case 'end': nextAct(); programEnd(a.code); return 0;
      case 'alarm': raise(a.msg); return 0;
      default: nextAct(); return budget;
    }
  }
  function advance(dt) {
    let budget = ovr.speed === 0 ? Infinity : dt * ovr.speed;
    const t0 = performance.now();
    while (budget > 1e-12 && sim.run === 'run') {
      if (performance.now() - t0 > 28) break;
      const a = currentAction();
      if (!a) break;
      // 研削中（砥石が当たっている・たわみが残っている）は細かく進めて、たわみの戻りを計算する
      const fine = sim.defl > 0 || sim.time - sim.contactT < 0.1;
      const sub = fine ? Math.min(budget, 0.02) : budget;
      const t0s = sim.time, x0 = sim.pos.x;
      const rem = exec(a, sub);
      budget = sub === budget ? rem : budget - (sub - rem);
      if (a.type !== 'spindle' && a.type !== 'wheel' && !(a.type === 'move' && !a.rapid)) spinStep(Math.min(sim.time - t0s, 1));
      grindTick(sim.time - t0s, x0);
    }
  }

  // ================= 研削・干渉 =================
  const LIM = SPEC.travel;
  const refAll = () => sim.ref.x && sim.ref.z;
  const TAN30 = Math.tan(Math.PI / 6);
  /** テーブルの上の物（ワーク以外）：h の範囲と、砥石の向きへの高さ（ワークの中心から） */
  function objects() {
    const T = SPEC.tail, Lt = LW + (1 - sim.tailPos) * 45, D = SPEC.dresser, C = SPEC.carrier;
    return [
      { ha: -1e9, hb: -75, r: 170, what: tl('主軸台') },
      { ha: -75, hb: -45, r: SPEC.head.plate, what: tl('主軸台の回し板') },
      { ha: -45, hb: 0, r: 22, cone: -1, tip: 0, what: tl('主軸台のセンタ') },
      { ha: C.h0, hb: C.h1, r: C.r, what: tl('ケレ（回し金）') },
      { ha: Lt, hb: Lt + T.cone, r: 22, cone: 1, tip: Lt, what: tl('心押し台のセンタ') },
      { ha: Lt + T.cone, hb: Lt + T.cone + T.quill, r: 33, what: tl('心押し台のクイル') },
      { ha: Lt + T.cone + T.quill, hb: Lt + T.cone + T.quill + T.body, r: 150, what: tl('心押し台') },
      { ha: D.h - 7, hb: D.h + 7, r: D.r - 3, what: tl('ドレッサのホルダ') },
      { ha: D.h - 50, hb: D.h + 50, r: D.r - 28, what: tl('ドレッサの台') },
    ];
  }
  /** 砥石の幅の範囲の物に当たるか */
  function collide(pos) {
    const C = SPEC.C0 + pos.x / 2, hl = SPEC.zref + pos.z, rc = C - maxProfC;
    for (const o of objects()) {
      if (!(hl < o.hb && hl + WH.W > o.ha)) continue;
      // 60° のセンタは円すい：砥石の幅の中でいちばん太い所の半径
      const r = o.cone ? Math.min(o.r, (o.cone > 0 ? Math.min(o.hb, hl + WH.W) - o.tip : o.tip - Math.max(o.ha, hl)) * TAN30) : o.r;
      if (rc < r) return tl('砥石が{0}に衝突しました', o.what);
    }
    return null;
  }
  /** pos で砥石が当たっている所を削る（ドレッサのダイヤモンドなら砥石を削る）。{ vol, depth, err } */
  function grindAt(pos) {
    const C = SPEC.C0 + pos.x / 2, hl = SPEC.zref + pos.z, D = SPEC.dresser;
    let vol = 0, depth = 0, dressed = false;
    if (D.h >= hl && D.h < hl + WH.W) {
      const k = Math.floor((D.h - hl) / DZW), nr = C - D.r;
      if (wheel.prof[k] > nr + 1e-7) {
        const d = wheel.prof[k] - nr;
        if (d > 0.08) return { err: tl('ドレス量が大きすぎて、ダイヤモンドが欠けました（1 回 0.05mm まで）') };
        if (sim.whRpm < 50) return { err: tl('砥石が止まったままダイヤモンドに当てました（M33 で砥石を回してから）') };
        wheel.prof[k] = nr; dressed = true;
      }
    }
    if (dressed) wheelStat();
    if (!stock) return { vol, depth };
    const i0 = Math.max(0, stock.idx(hl)), i1 = Math.min(stock.n - 1, stock.idx(hl + WH.W - 1e-9));
    const RO = stock.ro, defl = cfg.defl ? sim.defl : 0;
    let wear = false;
    for (let i = i0; i <= i1; i++) {
      const ro = RO[i];
      if (ro <= 1e-4) continue;
      const k = Math.floor((stock.hOf(i) - hl) / DZW);
      if (k < 0 || k >= NW) continue;
      const rt = Math.max(0, C - wheel.prof[k] + defl);
      if (ro <= rt) continue;
      const dv = Math.PI * (ro * ro - rt * rt) * stock.dz;
      vol += dv; depth = Math.max(depth, ro - rt);
      RO[i] = rt; stock.mo[i] = 1;
      wheel.prof[k] -= dv / (GRATIO * 2 * Math.PI * wheel.prof[k] * DZW); wear = true;
    }
    if (vol > 0) { stock.dirty = true; stock.removedTotal += vol; }
    if (wear) wheelStat();
    return { vol, depth };
  }
  /** 機械座標 q へ動かす（ソフトリミット・研削・衝突を確かめる）。止まったら false */
  function moveTo(q, rapid) {
    for (const a of AX) {
      const [lo, hi] = LIM[a];
      const soft = refAll() || sim.ref[a];
      const lo2 = soft ? lo : lo - 8, hi2 = soft ? hi : hi + 8;
      if (q[a] > hi2 + 1e-6 || q[a] < lo2 - 1e-6) {
        const plus = q[a] > hi2;
        const t = { ...q }; t[a] = plus ? hi2 : lo2;
        moveTo(t, rapid);
        const code = soft ? (plus ? 'OT0500' : 'OT0501') : (plus ? 'OT0506' : 'OT0507');
        raise(`${code} ${plus ? '+' : '-'}${a.toUpperCase()} ${soft ? tl('オーバトラベル（ソフト）') : tl('オーバトラベル（ハード）')}`);
        return false;
      }
    }
    const p = sim.pos;
    // ざっと離れていれば細かく調べない（砥石の外周が、ワーク・物のいちばん高い所より上）
    const top = Math.max(stock ? stock.d / 2 : 0, 170) + 2;
    const far = (pos) => SPEC.C0 + pos.x / 2 - maxProfC > top;
    if (far(p) && far(q)) { sim.pos = { ...q }; return true; }
    const n = Math.max(1, Math.ceil(Math.max(Math.abs(q.x - p.x) / 2, Math.abs(q.z - p.z)) / 0.1));
    const zMove = Math.abs(q.z - p.z) > Math.abs(q.x - p.x) / 2;
    const stop = (pos, msg) => { sim.pos = pos; raise('SIM ' + msg, { stopSpindle: true }); return false; };
    let vol = 0, prev = p;
    for (let i = 1; i <= n; i++) {
      const pos = lerp(p, q, i / n);
      const c = collide(pos);
      if (c) return stop(prev, c);
      const r = grindAt(pos);
      if (r.err) return stop(pos, r.err);
      vol += r.vol;
      if (r.vol > 1e-4) {
        if (rapid) { addCut(vol); return stop(pos, tl('早送り（G00）のまま砥石がワークに当たりました')); }
        if (zMove && r.depth > 0.03) { addCut(vol); return stop(pos, tl('砥石の側面がワークの肩に当たりました（Z で段に向かって切り込んでいます）')); }
        if (sim.whRpm < 50) { addCut(vol); return stop(pos, tl('砥石が止まったままワークに当たりました（M33 で砥石を回してから）')); }
        if (Math.abs(sim.sAct) < 1) { addCut(vol); return stop(pos, tl('工作物が回っていないまま研削しました（M03 で工作主軸を回してから。止まったままだと削れ方が片寄り、焼けます）')); }
      }
      // 定寸装置を下ろしたまま段のある所へ動かした
      if (sim.gaugePos > 0.05 && stock && sim.gTarget !== null) {
        const gr = stock.outerAt(SPEC.zref + pos.z + WH.W / 2);
        if (Math.abs(2 * gr - sim.gTarget) > GAUGE_RANGE) return stop(prev, tl('定寸装置の接触子がワークの段（または端）に当たりました（M51 でゲージを上げてから Z を動かします）'));
      }
      prev = pos;
    }
    addCut(vol);
    sim.pos = { ...q };
    return true;
  }
  function addCut(v) { if (v > 0) { sim.removed += v; sim.frameRemoved += v; sim.contactT = sim.time; if (!sim.cool && v > 0.01) sim.dry = true; } }
  /** 研削のたわみ：送り込んでいる間は砥石とワークが逃げて、狙いより δ だけ残る。送りを止めると（スパークアウト）δ が時定数 TAU で戻りながら削れる */
  function grindTick(dt, x0) {
    if (!(dt > 0)) return;
    const contact = sim.time - sim.contactT < 0.08;
    if (!contact || !cfg.defl) { sim.defl = 0; return; }
    const vin = Math.max(0, (x0 - sim.pos.x) / 2 / dt);
    const d0 = sim.defl;
    sim.defl = Math.max(0, Math.min(0.03, d0 + (vin - d0 / TAU) * dt));
    if (sim.defl < d0 - 1e-7) { const r = grindAt(sim.pos); addCut(r.vol); }
  }

  // ================= 手動 =================
  function manual(dt) {
    sim.moving = false;
    if (sim.alarm || sim.emg || (isAuto() && sim.run === 'run')) return;
    const x0 = sim.pos.x, t0 = sim.time;
    if (sim.refMove) {
      const a = sim.refMove, d = -sim.pos[a];
      const v = (RAPID / 60) * ovr.rapid / 100 * (a === 'x' ? 2 : 1);
      const slow = Math.abs(d) < 8 ? Math.min(v, 1500 / 60) : v;
      const step = Math.min(Math.abs(d), slow * dt);
      const q = { ...sim.pos }; q[a] += Math.sign(d) * step;
      if (Math.abs(d) < 1e-4) q[a] = 0;
      sim.feedNow = slow * 60; sim.moving = true;
      if (!moveTo(q, true)) return;
      if (Math.abs(sim.pos[a]) < 1e-4) {
        sim.pos[a] = 0; sim.ref[a] = true; sim.refMove = null;
        addMsg('ok', tl('{0} 軸 原点復帰 完了', a.toUpperCase()));
        if (refAll()) { addMsg('ok', tl('全軸の原点復帰が終わりました')); compilePreview(); }
      }
      return;
    }
    if (sim.jog && sim.mode === 'JOG') {
      const { axis, dir } = sim.jog;
      const rate = ovr.rapidJog ? (RAPID * ovr.rapid) / 100 : ovr.jogFeed;
      const q = { ...sim.pos }; q[axis] += dir * (rate / 60) * dt * (axis === 'x' ? 2 : 1);
      sim.feedNow = rate; sim.moving = true;
      sim.time += dt;
      if (!moveTo(q, ovr.rapidJog)) sim.jog = null;
      grindTick(sim.time - t0, x0);
      return;
    }
    if (sim.mode === 'HND' && Math.abs(sim.hnd.q) > 1e-6) {
      const a = sim.hnd.axis, mx = (HND_MAX / 60) * dt;
      const d = Math.sign(sim.hnd.q) * Math.min(Math.abs(sim.hnd.q), mx);
      sim.hnd.q -= d;
      const q = { ...sim.pos }; q[a] += d;
      sim.feedNow = HND_MAX; sim.moving = true;
      sim.time += dt;
      if (!moveTo(q, false)) sim.hnd.q = 0;
      grindTick(sim.time - t0, x0);
      return;
    }
    // 止まっていても、たわみが残っていれば戻りながら削れる
    if (sim.defl > 0) { sim.time += dt; grindTick(dt, x0); }
  }

  // ================= 操作 =================
  function cycleStart() {
    if (sim.emg) { addMsg('warn', tl('非常停止中です')); return; }
    if (sim.alarm) { addMsg('warn', tl('アラーム中です。原因を直して［RESET］を押してください')); return; }
    if (sim.run === 'run') return;
    if (sim.mode !== 'MEM' && sim.mode !== 'MDI') { addMsg('warn', tl('サイクルスタートはモード［メモリ］か［MDI］で押します')); return; }
    if (sim.door > 0.05 || sim.doorTarget > 0) { raise(tl('EX1001 扉が開いています（扉を閉めてからサイクルスタート）')); return; }
    if (sim.tail < 1 || sim.tailPos < 0.999) { raise(tl('EX1002 心押し台が後退しています（ワークをセンタで支えてからサイクルスタート）')); return; }
    if (sim.run === 'hold' || sim.run === 'stop') {
      if (sim.as && sim.curStep && sim.curStep.actions[sim.ai] && sim.curStep.actions[sim.ai].rapid) sim.as = null;
      setRun('run');
      return;
    }
    if (!refAll()) { raise(tl('PS0224 原点復帰が完了していません（モード［原点復帰］で +X → +Z）')); return; }
    const mdi = sim.mode === 'MDI';
    let src;
    if (mdi) {
      const m = $('mdi').value, n = m.split('\n').length, lib = libSrc(null);
      src = m + '\n' + lib;
      sim.runLib = { base: n, map: libMap.map((x) => ({ ...x, start: x.start + n, end: x.end + n })) };
    } else {
      src = buildSrc();
      sim.runLib = { base: mainLines, map: libMap.map((x) => ({ ...x })) };
    }
    if (!src.trim()) { addMsg('warn', mdi ? tl('MDI に入力がありません') : tl('プログラムが空です')); return; }
    const o = ncOpts(mdi);
    sim.prog = NC.interpret(src, o);
    Object.assign(macroVars, o.vars); store.set('grsim.vars', macroVars);
    if (!mdi) buildPath(sim.prog, ncOpts(false).start);
    if (!sim.prog.steps.length) { addMsg('warn', tl('実行するブロックがありません')); return; }
    sim.src = mdi ? 'MDI' : 'MEM';
    sim.si = 0; sim.ai = 0; sim.as = null; sim.entered = -1; sim.curStep = null; sim.holdPending = false;
    sim.time = 0; sim.removed = 0; sim.done = false; burnWarned = false; dryWarned = false;
    addMsg('info', mdi ? tl('MDI 運転開始') : tl('メモリ運転開始 {0}', progLabel()));
    setRun('run');
  }
  function feedHold() { if (sim.run === 'run') setRun('hold'); }
  function reset() {
    sim.alarm = null;
    sim.jog = null; sim.refMove = null; sim.hnd.q = 0; sim.holdPending = false;
    sim.spin = 0; sim.cool = false;
    if (sim.curStep && sim.as && sim.as.g) sim.gaugePos = sim.gauge;
    sim.curStep = null; sim.si = 0; sim.ai = 0; sim.as = null; sim.entered = -1;
    sim.modal = { ...DEFAULT_MODAL, ofsNo: sim.ofsNo, tool: sim.tool };
    if (cfg.resetCommons && Object.keys(sim.mvars).length) { sim.mvars = {}; addMsg('info', tl('RESET で #100〜#199 を空にしました（パラメータ）')); }
    if (sim.emg) sim.alarm = tl('EMG 非常停止中');
    $('alarmBanner').hidden = !sim.alarm;
    setRun('reset');
    renderAlarms();
    compilePreview();
  }
  function setMode(m) {
    if (sim.run === 'run' && m !== sim.mode) { setRun('hold'); addMsg('info', tl('モードを切り替えたのでフィードホールドしました')); }
    sim.mode = m;
    sim.jog = null;
    document.querySelectorAll('#modeSel button').forEach((b) => b.classList.toggle('on', b.dataset.mode === m));
    $('mdiBox').hidden = m !== 'MDI';
    document.body.dataset.mode = m;
    setRun(sim.run);
  }
  function emergency() {
    sim.emg = !sim.emg;
    $('btnEmg').classList.toggle('on', sim.emg);
    if (sim.emg) {
      sim.spin = 0; sim.whOn = false; sim.cool = false; sim.jog = null; sim.refMove = null; sim.hnd.q = 0;
      if (isAuto()) sim.run = 'reset';
      sim.curStep = null; sim.si = 0; sim.ai = 0; sim.as = null;
      raise(tl('EMG 非常停止'));
      setRun('reset');
    } else addMsg('info', tl('非常停止を解除しました。［RESET］を押してください'));
  }
  function door() {
    if (sim.doorTarget === 0) {
      if (sim.run === 'run' || Math.abs(sim.sAct) > 0.5) { addMsg('warn', tl('運転中・工作主軸の回転中は扉がロックされています（フィードホールドして主軸を止めると開きます）')); return; }
      sim.doorTarget = 1;
    } else sim.doorTarget = 0;
  }
  const manualOK = () => {
    if (isAuto() && sim.run !== 'reset') { addMsg('warn', tl('自動運転中は手で操作できません（RESET してから）')); return false; }
    if (sim.emg || sim.alarm) { addMsg('warn', tl('非常停止・アラーム中です')); return false; }
    return true;
  };
  function tailToggle() {
    if (!manualOK()) return;
    if (sim.tail) {
      if (Math.abs(sim.sAct) > 0.5 || sim.spin) { addMsg('warn', tl('工作主軸が回っている間は心押し台を後退できません')); return; }
      if (sim.gaugePos > 0.05) { addMsg('warn', tl('定寸装置を上げてから心押し台を後退します')); return; }
      sim.tail = 0; addMsg('info', tl('心押し台 後退（ワークを外せます）'));
    } else { sim.tail = 1; addMsg('info', tl('心押し台 前進（センタでワークを支えます）')); }
  }
  function manualSpindle(dir) {
    if (!manualOK()) return;
    if (!['JOG', 'HND', 'REF'].includes(sim.mode)) { addMsg('warn', tl('手動の主軸操作はモード［ジョグ］［ハンドル］で行います')); return; }
    if (dir && sim.doorTarget > 0) { addMsg('warn', tl('扉を閉めてください')); return; }
    if (dir && sim.tailPos < 0.999) { addMsg('warn', tl('心押し台を前進させて、ワークを支えてから回します')); return; }
    sim.spin = dir;
    if (dir && (!sim.S || sim.S > SPEC.maxRpm)) sim.S = 150;
  }
  function manualWheel(on) {
    if (!manualOK()) return;
    if (on && sim.doorTarget > 0) { addMsg('warn', tl('扉を閉めてください')); return; }
    sim.whOn = on;
    addMsg('info', on ? tl('砥石軸 起動（周速 {0} m/s まで上がります）', WH.vRated) : tl('砥石軸 停止'));
  }
  function manualGauge() {
    if (!manualOK()) return;
    if (!cfg.gauge) { addMsg('warn', tl('この機械に定寸装置がありません（パラメータで「あり」に）')); return; }
    if (!sim.gauge) {
      const h = SPEC.zref + sim.pos.z + WH.W / 2, r = stock ? stock.outerAt(h) : 0;
      if (!(r > 0)) { addMsg('warn', tl('砥石の位置にワークがありません（ゲージはここで測ります）')); return; }
      sim.gTarget = 2 * r; sim.gauge = 1;
      addMsg('info', tl('定寸装置 前進（今の径 φ{0} を 0 として測ります）', (2 * r).toFixed(3)));
    } else { sim.gauge = 0; addMsg('info', tl('定寸装置 後退')); }
  }
  function manualCoolant(on) {
    if (on && sim.doorTarget > 0) { addMsg('warn', tl('扉を閉めてください')); return; }
    if (isAuto() && sim.run !== 'reset') { addMsg('warn', tl('自動運転中は手動でクーラントを操作できません')); return; }
    sim.cool = on;
  }
  let burnWarned = false, dryWarned = false;
  // ================= エディタ =================
  const ta = $('code'), gutter = $('gutter'), hl = $('hlLine');
  let marks = new Map(), compileTimer = 0;
  function renderGutter() {
    const n = ta.value.split('\n').length, parts = new Array(n);
    for (let i = 0; i < n; i++) { const m = marks.get(i); parts[i] = m ? `<div class="${m}">${i + 1}</div>` : `<div>${i + 1}</div>`; }
    gutter.innerHTML = parts.join('');
    gutter.scrollTop = ta.scrollTop;
  }
  // 左の欄で光らせる行：メインの行はそのまま、サブプログラム・マクロの中なら呼んだ行（黄色）＋「→ O9007 3行」
  function hlLine() {
    const ln = sim.src === 'MEM' && isAuto() ? curLine() : -1;
    if (ln < 0) return { ln: -1 };
    if (ln < mainLines) return { ln };
    const top = sim.curStep && sim.curStep.top !== undefined ? sim.curStep.top : -1, L = libLine(ln);
    return { ln: top >= 0 && top < mainLines ? top : -1, sub: L ? tl('→ {0} {1}行', L.label, L.local + 1) : '→' };
  }
  function positionHL() {
    const h = hlLine(), ln = h.ln;
    if (ln < 0) { hl.style.display = 'none'; return; }
    hl.style.display = 'block';
    hl.classList.toggle('sub', !!h.sub);
    txt('hlSub', h.sub || '');
    hl.style.top = PAD + ln * LH - ta.scrollTop + 'px';
  }
  // サブプログラム・マクロに入ったら、左の欄にその中身を出して実行中の行を光らせる（実機のプログラム画面と同じ。読むだけ）
  let subShown = null, subCur = -1;
  function renderSubView(L) {
    const v = $('subView');
    if (!L) { if (!v.hidden) { v.hidden = true; subShown = null; subCur = -1; } return; }
    const p = progs.find((x) => x.o === L.o);
    if (subShown !== L.o) {
      subShown = L.o; subCur = -1;
      const lines = p ? p.text.split('\n') : [];
      $('subBody').innerHTML = lines.map((t, i) => `<div class="sl"><span class="n">${i + 1}</span><span class="t">${esc(t) || ' '}</span></div>`).join('');
      v.hidden = false;
    }
    if (subCur !== L.local) {
      const body = $('subBody'), rows = body.children;
      if (rows[subCur]) rows[subCur].classList.remove('cur');
      subCur = L.local;
      const r = rows[subCur];
      if (r) {
        r.classList.add('cur');
        const y = r.offsetTop, h = body.clientHeight;
        if (y < body.scrollTop + 20 || y > body.scrollTop + h - 60) body.scrollTop = Math.max(0, y - h / 3);
      }
    }
  }
  // 左の欄の上の帯：今どのプログラムを見ているか・実行しているか
  function renderProgState(sub) {
    const st = { run: tl('実行中'), hold: tl('一時停止'), stop: tl('停止中') }[sim.run] || '';
    let t, cls;
    if (isAuto() && sub) {
      const ch = sim.curStep && sim.curStep.chain && sim.curStep.chain.length ? sim.curStep.chain.map((n) => progLabel(n)) : [sub.label];
      t = tl('{0} {1}', [sim.src === 'MDI' ? 'MDI' : progLabel(), ...ch].join(' → '), st); cls = 'sub';
    } else if (isAuto() && sim.src === 'MDI') { t = tl('MDI {0}', st); cls = 'run'; }
    else if (isAuto()) { t = tl('{0} {1}', progLabel(), st); cls = 'run'; }
    else if (sim.mode === 'EDIT') { t = tl('{0} 編集中', progLabel()); cls = 'edit'; }
    else { t = tl('{0}（編集はモード［編集］で）', progLabel()); cls = ''; }
    const e = $('progState');
    if (e.textContent !== t) e.textContent = t;
    if (e.dataset.k !== cls) e.dataset.k = cls;
  }
  // 今のプログラムの中に書いたサブプログラム・マクロ（同じ文の中の O 番号）を実行中なら { label, local, o }
  function inlineSub(s) {
    if (!s || !s.chain || !s.chain.length || !isAuto()) return null;
    const o = s.chain[s.chain.length - 1];
    if (sim.runLib && s.line >= sim.runLib.base) return null;
    const lines = sim.src === 'MDI' ? $('mdi').value.split('\n') : ta.value.split('\n');
    let k = -1;
    for (let i = 0; i <= s.line && i < lines.length; i++) { const m = lines[i].match(/^\s*O(\d+)/i); if (m && +m[1] === o) k = i; }
    return k >= 0 ? { label: progLabel(o), local: s.line - k, o, inline: true } : null;
  }
  let shownLine = -2;
  function followLine() {
    const ln = hlLine().ln;
    if (ln === shownLine) return;
    shownLine = ln;
    if (ln >= 0) { const y = ln * LH, top = ta.scrollTop, h = ta.clientHeight; if (y < top + LH || y > top + h - LH * 3) ta.scrollTop = Math.max(0, y - h / 3); }
    positionHL();
  }
  function jumpToLine(li) {
    const lines = ta.value.split('\n');
    if (li < 0 || li >= lines.length) return;
    let pos = 0;
    for (let i = 0; i < li; i++) pos += lines[i].length + 1;
    ta.focus(); ta.setSelectionRange(pos, pos + lines[li].length);
    ta.scrollTop = Math.max(0, li * LH - ta.clientHeight / 3);
  }
  function scheduleCompile() { clearTimeout(compileTimer); compileTimer = setTimeout(() => { if (!isAuto()) compilePreview(); }, 400); }
  ta.addEventListener('input', () => { renderGutter(); scheduleCompile(); });
  ta.addEventListener('scroll', () => { gutter.scrollTop = ta.scrollTop; positionHL(); });
  ta.addEventListener('keydown', (e) => { if (e.key === 'Tab' && !ta.readOnly) { e.preventDefault(); ta.setRangeText('    ', ta.selectionStart, ta.selectionEnd, 'end'); ta.dispatchEvent(new Event('input')); } });
  ta.addEventListener('beforeinput', () => { if (ta.readOnly) addMsgOnce('editro', 'warn', tl('モード［編集］で編集できます')); });

  // ================= メッセージ =================
  const msgList = $('msgList');
  function msgItem(kind, text, line, src) {
    const li = document.createElement('li');
    li.className = kind; li.dataset.src = src;
    if (line != null && line >= 0) {
      const s = document.createElement('span'); s.className = 'ln';
      if (line < mainLines) { li.dataset.line = line; s.textContent = tl('{0}行', line + 1); }
      else { const L = libLine(line); s.textContent = L ? tl('{0} {1}行', L.label, L.local + 1) : ''; }
      li.appendChild(s);
    }
    const t = document.createElement('span'); t.textContent = text; li.appendChild(t);
    return li;
  }
  function addMsg(kind, text, line) {
    msgList.appendChild(msgItem(kind, text, line, 'run'));
    const runs = msgList.querySelectorAll('li[data-src=run]');
    if (runs.length > 200) runs[0].remove();
    msgList.scrollTop = msgList.scrollHeight;
  }
  const onceT = {};
  function addMsgOnce(k, kind, text, line) { const n = performance.now(); if (onceT[k] && n - onceT[k] < 3000) return; onceT[k] = n; addMsg(kind, text, line); }
  function showParseMsgs() {
    msgList.querySelectorAll('li[data-src=parse]').forEach((n) => n.remove());
    const all = [...preview.alarms.map((a) => ['alarm', a]), ...preview.warnings.map((w) => ['warn', w])].sort((a, b) => a[1].line - b[1].line);
    const frag = document.createDocumentFragment();
    if (!all.length) frag.appendChild(msgItem('ok', tl('プログラムチェック: 問題は見つかりませんでした'), null, 'parse'));
    all.slice(0, 60).forEach(([k, m]) => frag.appendChild(msgItem(k, m.msg, m.line, 'parse')));
    if (all.length > 60) frag.appendChild(msgItem('warn', tl('ほか {0} 件', all.length - 60), null, 'parse'));
    msgList.insertBefore(frag, msgList.firstChild);
  }
  msgList.addEventListener('click', (e) => { const li = e.target.closest('li[data-line]'); if (li) jumpToLine(+li.dataset.line); });
  $('btnClearMsg').onclick = () => msgList.querySelectorAll('li[data-src=run]').forEach((n) => n.remove());
  // ================= CNC 画面 =================
  const txt = (id, v) => { const e = $(id); if (e && e.textContent !== v) e.textContent = v; };
  function curMove() {
    const s = sim.curStep;
    if (!isAuto() || !s || sim.ai >= s.actions.length) return null;
    const a = s.actions[sim.ai];
    return a && a.type === 'move' ? a : null;
  }
  const um = (v) => (v >= 0 ? '+' : '−') + Math.abs(Math.round(v * 1000));
  function gaugeText() {
    if (!cfg.gauge) return '';
    const d = gaugeDia();
    if (d === null) return sim.gaugePos > 0.01 ? tl('ゲージ 動作中') : tl('ゲージ 上');
    return tl('ゲージ {0} µm', um(d - sim.gTarget));
  }
  function updateUI() {
    const p = sim.pos;
    const m = sim.curStep && sim.curStep.snap && isAuto() ? sim.curStep.snap : sim.modal;
    const off = { x: isAuto() ? sim.ox : offOf({ ...m, ofsNo: sim.ofsNo }).x, z: offOf({ ...m, ofsNo: sim.ofsNo }).z };
    for (const a of AX) {
      txt('mc' + a, f3(p[a]));
      txt('ab' + a, f3(p[a] - off[a]));
      txt('rl' + a, f3(p[a] - sim.rel[a]));
    }
    const mv = curMove();
    const q = mv ? mv.pts[mv.pts.length - 1] : p;
    for (const a of AX) txt('dg' + a, f3(q[a] - p[a]));
    const moving = (sim.run === 'run' && mv) || sim.moving;
    txt('iF', moving ? (sim.feedNow < 10 ? sim.feedNow.toFixed(2) : String(Math.round(sim.feedNow))) : '0');
    txt('iS', String(Math.round(Math.abs(sim.sAct))));
    txt('iW', String(Math.round(sim.whRpm)));
    txt('iV', whSpeed().toFixed(1));
    txt('iT', tcode());
    txt('iTn', sim.ofsNo === 1 ? tl('左の側面') : sim.ofsNo === 2 ? tl('右の側面') : '');
    txt('cycTime', fmtTime(sim.time));
    txt('iParts', String(sim.parts));
    const gd = gaugeDia();
    txt('iG', gd === null ? '---' : um(gd - sim.gTarget));
    $('iG').parentElement.classList.toggle('on', gd !== null);
    txt('iQ', sim.qw.toFixed(2));
    const g2 = (n) => 'G' + String(n).padStart(2, '0');
    txt('modalLine', [g2(m.motion), 'G18', m.scale === 1 ? 'G21' : 'G20', 'G' + m.wcs, 'G97', m.perRev ? 'G99' : 'G98'].join(' ') + `   F${+(+m.feed).toFixed(3)}  S${sim.S}`);
    for (const a of AX) $('ref' + a.toUpperCase()).classList.toggle('on', sim.ref[a]);
    txt('stMode', sim.mode);
    txt('stRun', { reset: '****', run: 'STRT', hold: 'HOLD', stop: 'STOP' }[sim.run]);
    let mtn = '***';
    const a = isAuto() && sim.curStep ? sim.curStep.actions[sim.ai] : null;
    if (sim.run === 'run' && a) mtn = a.type === 'move' ? 'MTN' : a.type === 'dwell' ? 'DWL' : a.type === 'spindle' || a.type === 'wheel' ? 'SPN' : '***';
    else if (sim.moving) mtn = 'MTN';
    txt('stMtn', mtn);
    txt('stAlm', sim.emg ? '-EMG-' : sim.alarm ? 'ALM' : '');
    txt('stClock', new Date().toTimeString().slice(0, 8));
    const s = sim.curStep;
    const libSub = s && isAuto() && sim.runLib && s.line >= sim.runLib.base ? libLine(s.line) : null;
    const inSub = libSub || inlineSub(s);
    const where = !s ? '' : inSub ? tl('{0} {1}行', inSub.label, inSub.local + 1) + ':  ' : sim.src !== 'MEM' ? 'MDI:  ' : tl('{0}行:  ', s.line + 1);
    txt('curBlock', s && isAuto() ? `${where}${s.text}` : '—');
    txt('scrProg', inSub ? `${inSub.label}  N${String(inSub.local + 1).padStart(5, '0')}` : `${sim.src === 'MDI' && isAuto() ? 'MDI  ' : progLabel() + '  '}${s && isAuto() ? 'N' + String(s.line + 1).padStart(5, '0') : 'N-----'}`);
    renderSubView(libSub);
    renderProgState(inSub);
    if (!$('scrVar').hidden) renderVars();
    if (!$('scrWhl').hidden) renderWheel();
    $('btnStart').classList.toggle('lit', sim.run === 'run');
    $('btnHold').classList.toggle('lit', sim.run === 'hold');
    $('btnDoor').classList.toggle('on', sim.doorTarget > 0);
    $('btnTail').classList.toggle('on', !!sim.tail);
    $('btnGauge').classList.toggle('on', !!sim.gauge);
    $('btnGauge').disabled = !cfg.gauge;
    txt('tailSt', tl('心押し {0}　砥石 {1}　{2}', sim.tailPos >= 0.999 ? tl('前進') : sim.tail ? tl('前進中') : tl('後退'),
      sim.whRpm > 1 ? tl('{0} m/s', whSpeed().toFixed(1)) : tl('停止'), gaugeText()));
    $('tailSt').classList.toggle('on', sim.time - sim.contactT < 0.15);
    $('spCW').classList.toggle('on', sim.spin === 1);
    $('whOn').classList.toggle('on', sim.whOn);
    $('clOn').classList.toggle('on', sim.cool);
    followLine();
  }
  // ---- 補正画面（01 = 砥石の左の側面、02 = 右の側面） ----
  function renderOfs() {
    const tb = $('ofsBody');
    if (tb.contains(document.activeElement)) return;
    const rows = [];
    const NAME = { 1: tl('砥石 左'), 2: tl('砥石 右') };
    for (let n = 1; n <= 8; n++) {
      const inp = (k, f) => `<input type="number" step="0.001" data-k="${k}" data-f="${f}" data-n="${n}" value="${(+ofs[k][n][f]).toFixed(3)}">`;
      rows.push(`<tr${n <= 2 ? '' : ' class="dim"'}><th>${String(n).padStart(3, '0')}<small>${NAME[n] || ''}</small></th><td>${inp('G', 'x')}</td><td>${inp('G', 'z')}</td><td>${inp('W', 'x')}</td><td>${inp('W', 'z')}</td></tr>`);
    }
    tb.innerHTML = rows.join('');
    txt('ofsNote2', tl('X 形状 = 砥石の外径 − {0}（砥石の中心とワークの中心の距離を直径で表したもの）。いまの補正の砥石の外径 φ{1}。ドレッシング（P9201）で自動で直ります。', 2 * SPEC.C0, wheel.dNom.toFixed(3)));
  }
  $('ofsBody').addEventListener('change', (e) => {
    const k = e.target.dataset.k, f = e.target.dataset.f, n = +e.target.dataset.n;
    if (!k) return;
    const v = parseFloat(e.target.value);
    if (!Number.isFinite(v)) { e.target.value = ofs[k][n][f]; return; }
    ofs[k][n][f] = v; saveOfs();
    e.target.value = v.toFixed(3);
    if (!isAuto()) compilePreview();
  });
  $('btnMeasure').onclick = () => {
    document.activeElement && document.activeElement.blur();
    measure(tl('補正 01・02 を入れ直しました（X = 砥石の外径 φ{0}、Z0 = ワークの右端、摩耗は 0）', wheel.dNom.toFixed(3)));
    if (!isAuto()) compilePreview();
  };
  // ---- ワーク座標（ワークシフト）画面 ----
  function renderWcs() {
    const tb = $('wcsBody');
    if (tb.contains(document.activeElement)) return;
    const rows = [];
    for (let g = 54; g <= 59; g++) {
      const inp = (a) => `<input type="number" step="0.001" data-g="${g}" data-a="${a}" value="${ofs.wcs[g][a].toFixed(3)}">`;
      rows.push(`<tr><th>G${g}</th><td>${inp('x')}</td><td>${inp('z')}</td></tr>`);
    }
    tb.innerHTML = rows.join('');
  }
  $('wcsBody').addEventListener('change', (e) => {
    const g = e.target.dataset.g, a = e.target.dataset.a;
    if (!g) return;
    const v = parseFloat(e.target.value);
    if (!Number.isFinite(v)) { e.target.value = ofs.wcs[g][a].toFixed(3); return; }
    ofs.wcs[g][a] = v; saveOfs();
    e.target.value = v.toFixed(3);
    if (!isAuto()) compilePreview();
  });
  // ---- マクロ変数画面：止まっているブロックの時点の値（ローカルとコモンは解析のときに記録したもの） ----
  const ARGL = {};
  for (const [k, n] of Object.entries(NC.ARG)) ARGL[n] = k;
  function dispVar(n) {
    const s = isAuto() && sim.curStep ? sim.curStep : null, V = s && s.vars;
    if (n >= 1 && n <= 33) return V ? V.L[n] : undefined;
    if (n >= 100 && n <= 199) return V ? V.common[n] : sim.mvars[n];
    if (n >= 500 && n <= 999) return macroVars[n];
    const m = s && s.snap ? s.snap : { ...sim.modal, ofsNo: sim.ofsNo };
    const off = { x: isAuto() ? sim.ox : offOf(m).x, z: offOf(m).z };
    switch (n) {
      case 5001: return sim.pos.x - off.x; case 5002: return sim.pos.z - off.z;
      case 5021: return sim.pos.x; case 5022: return sim.pos.z;
      case 4001: return m.motion; case 4005: return m.perRev ? 99 : 98; case 4014: return m.wcs; case 4120: return sim.tool * 100 + sim.ofsNo;
    }
    return undefined;
  }
  const fv = (v) => (v === undefined || v === null ? tl('空') : Math.abs(v - Math.round(v)) < 1e-9 && Math.abs(v) < 1e6 ? String(Math.round(v)) : v.toFixed(3));
  const vItem = (label, v, em) => `<div class="vi${em ? ' em' : ''}"><b>${esc(label)}</b><span>${esc(fv(v))}</span></div>`;
  let varMode = 'now', listKey = '', varKey = '';
  document.querySelectorAll('#varTabs button').forEach((b) => {
    b.onclick = () => {
      varMode = b.dataset.v;
      document.querySelectorAll('#varTabs button').forEach((x) => x.classList.toggle('on', x === b));
      $('varAll').hidden = varMode !== 'list'; $('varNow').hidden = varMode !== 'now';
      varKey = ''; listKey = ''; renderVars();
    };
  });
  const RANGE = { 1: [1, 33], 100: [100, 199], 500: [500, 999] };
  // 一覧（実機のマクロ変数画面と同じく番号順に全部。空は空欄、0 は 0）
  function renderVarList() {
    const r = RANGE[$('varRange').value], editable = r[0] >= 100 && !(isAuto() && sim.run !== 'reset');
    const vals = [];
    for (let n = r[0]; n <= r[1]; n++) vals.push(dispVar(n));
    const key = $('varRange').value + '|' + editable + '|' + vals.map((v) => (v === undefined || v === null ? '' : v.toFixed(4))).join(',');
    const box = $('varList');
    if (key === listKey || box.contains(document.activeElement)) return;
    listKey = key;
    box.innerHTML = vals.map((v, i) => {
      const n = r[0] + i, lab = `#${n}${r[0] === 1 && ARGL[n] ? ' (' + ARGL[n] + ')' : ''}`;
      const empty = v === undefined || v === null;
      const val = editable ? `<input type="number" step="0.001" data-n="${n}" value="${empty ? '' : +v.toFixed(4)}">`
        : `<span>${empty ? '' : esc(fv(v))}</span>`;
      return `<div class="vr" data-n="${n}"><b>${lab}</b>${val}</div>`;
    }).join('');
  }
  $('varRange').onchange = () => { listKey = ''; renderVarList(); $('varList').scrollTop = 0; };
  $('varList').addEventListener('change', (e) => {
    const n = +e.target.dataset.n;
    if (!(n >= 100 && n <= 999)) return;
    if (isAuto() && sim.run !== 'reset') { addMsg('warn', tl('運転中は変数を変えられません（RESET してから）')); listKey = ''; renderVarList(); return; }
    const t = e.target.value.trim(), box = n >= 500 ? macroVars : sim.mvars;
    if (t === '') delete box[n]; else { const v = parseFloat(t); if (!Number.isFinite(v)) { listKey = ''; renderVarList(); return; } box[n] = v; }
    if (n >= 500) store.set('grsim.vars', macroVars);
    addMsg('info', t === '' ? tl('#{0} を空にしました', n) : tl('#{0} に {1} を入れました', n, box[n]));
    if (!isAuto()) compilePreview();
  });
  $('varJump').addEventListener('keydown', (e) => {
    if (e.key !== 'Enter') return;
    const n = Math.round(+$('varJump').value);
    const k = n >= 500 && n <= 999 ? '500' : n >= 100 && n <= 199 ? '100' : n >= 1 && n <= 33 ? '1' : null;
    if (!k) { addMsg('warn', tl('#1〜#33、#100〜#199、#500〜#999 の番号を入れてください')); return; }
    if ($('varRange').value !== k) { $('varRange').value = k; listKey = ''; renderVarList(); }
    const row = $('varList').querySelector(`.vr[data-n="${n}"]`);
    if (row) {
      $('varList').querySelectorAll('.vr.hit').forEach((x) => x.classList.remove('hit'));
      row.classList.add('hit');
      $('varList').scrollTop = row.offsetTop - $('varList').offsetTop - 60;
    }
  });
  function renderVars() {
    if (varMode === 'list') { renderVarList(); return; }
    const s = isAuto() && sim.curStep ? sim.curStep : null, V = s && s.vars;
    const key = (s ? sim.si + ':' + sim.ai : 'idle') + '|' + sim.pos.x.toFixed(3) + sim.pos.z.toFixed(3) + '|' + JSON.stringify(sim.mvars);
    if (key === varKey) return;
    varKey = key;
    let where = tl('運転していません（シングルブロックで止めると、その時点の値が出ます）');
    if (s) {
      const L = (sim.runLib && s.line >= sim.runLib.base ? libLine(s.line) : null) || inlineSub(s);
      where = (L ? tl('{0} {1}行', L.label, L.local + 1) : sim.src === 'MDI' ? 'MDI' : tl('{0} {1}行', progLabel(), s.line + 1)) + ':  ' + s.text;
    }
    txt('varCur', where);
    const refs = s ? NC.varRefs(s.text, dispVar) : [];
    const used = new Set(refs.map((r) => r.n));
    $('varLine').innerHTML = refs.length
      ? refs.map((r) => vItem(r.ref === '#' + r.n ? r.ref : `${r.ref} → #${r.n}`, r.v, true)).join('')
      : `<div class="none">${esc(tl('この行に # はありません'))}</div>`;
    const inMac = V && V.inMacro, chain = s && s.chain && s.chain.length ? progLabel(s.chain[s.chain.length - 1]) : '';
    txt('varLocTitle', inMac ? tl('ローカル変数 #1〜#33（{0} の中。右は G65 の引数の文字）', chain) : tl('ローカル変数 #1〜#33（メイン）'));
    const loc = [];
    if (V) for (let n = 1; n <= 33; n++) if (V.L[n] !== undefined) loc.push(vItem(`#${n}${ARGL[n] ? ' (' + ARGL[n] + ')' : ''}`, V.L[n], used.has(n)));
    $('varLoc').innerHTML = loc.join('') || `<div class="none">${esc(tl('なし'))}</div>`;
    const com = V ? V.common : sim.mvars;
    const cs = Object.keys(com).map(Number).sort((a, b) => a - b).map((n) => vItem('#' + n, com[n], used.has(n)));
    $('varCom').innerHTML = cs.join('') || `<div class="none">${esc(tl('なし'))}</div>`;
    $('varSys').innerHTML = [[5001, tl('今の X')], [5002, tl('今の Z')], [5021, tl('機械 X')], [5022, tl('機械 Z')]]
      .map(([n, lab]) => vItem(`#${n} ${lab}`, dispVar(n), used.has(n))).join('');
    const ks = Object.keys(macroVars).map(Number).filter((n) => macroVars[n] !== undefined && macroVars[n] !== null).sort((a, b) => a - b).map((n) => vItem('#' + n, macroVars[n], used.has(n)));
    $('varKeep').innerHTML = ks.join('') || `<div class="none">${esc(tl('なし'))}</div>`;
  }
  // ---- アラーム画面 ----
  function renderAlarms() {
    const ul = $('almList');
    const cur = sim.alarm ? `<li class="now">${esc(sim.alarm)}</li>` : tl('<li class="none">アラームはありません</li>');
    const hist = sim.alarmHist.map((h) => `<li><span>${h.t.toTimeString().slice(0, 8)}</span>${esc(h.msg)}</li>`).join('');
    ul.innerHTML = cur + (hist ? tl('<li class="sep">履歴</li>') + hist : '');
  }
  const esc = (s) => String(s).replace(/[&<>]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;' }[c]));
  // ---- 砥石画面 ----
  let whlKey = '';
  function renderWheel() {
    const { mx, mn } = wheelStat();
    const key = [mx.toFixed(4), mn.toFixed(4), wheel.dNom, Math.round(sim.whRpm), cfg.gauge, sim.gaugePos, wheel.dressed].join('|');
    if (key === whlKey) return;
    whlKey = key;
    const row = (k, v) => `<tr><th>${esc(k)}</th><td>${esc(v)}</td></tr>`;
    $('whlBody').innerHTML = [
      row(tl('砥石の実際の外径'), tl('φ{0}（いちばん大きい所）', (2 * mx).toFixed(3))),
      row(tl('外周の振れ・形くずれ'), tl('{0} µm（半径。0 に近いほど良い）', Math.round((mx - mn) * 1000))),
      row(tl('補正が思っている外径'), 'φ' + wheel.dNom.toFixed(3)),
      row(tl('幅・使用限度径'), tl('{0} mm ・ φ{1}', WH.W, WH.Dmin)),
      row(tl('回転数・周速'), tl('{0} min⁻¹ ・ {1} m/s（定格 {2} m/s・最高使用 {3} m/s）', Math.round(sim.whRpm), whSpeed().toFixed(1), WH.vRated, WH.vMax)),
      row(tl('ドレッシング'), wheel.dressed ? tl('済み') : tl('まだ（新しい砥石は振れがあるので、使う前にドレッシング）')),
      row(tl('ドレッサの位置'), tl('テーブル上 {0} mm、ワークの中心から {1} mm', SPEC.dresser.h, SPEC.dresser.r)),
    ].join('');
  }
  const SCR_TITLE = { scrVar: tl('マクロ変数'), scrPos: tl('位置（総合）'), scrOfs: tl('オフセット（砥石の補正 形状・摩耗）'), scrWcs: tl('ワーク座標系（ワークシフト）'), scrWhl: tl('砥石・定寸装置'), scrAlm: tl('アラームメッセージ') };
  document.querySelectorAll('.softkeys button').forEach((b) => {
    b.onclick = () => {
      document.querySelectorAll('.softkeys button').forEach((x) => x.classList.toggle('on', x === b));
      document.querySelectorAll('.scr').forEach((s) => { s.hidden = s.id !== b.dataset.scr; });
      txt('scrTitle', SCR_TITLE[b.dataset.scr]);
      if (b.dataset.scr === 'scrOfs') renderOfs();
      if (b.dataset.scr === 'scrWcs') renderWcs();
      if (b.dataset.scr === 'scrAlm') renderAlarms();
      if (b.dataset.scr === 'scrWhl') { whlKey = ''; renderWheel(); }
      if (b.dataset.scr === 'scrVar') { varKey = ''; listKey = ''; renderVars(); }
    };
  });
  $('btnOrigin').onclick = () => { sim.rel = { ...sim.pos }; addMsg('info', tl('相対座標を 0 にしました')); };

  // ================= 機械操作盤 =================
  document.querySelectorAll('#modeSel button').forEach((b) => { b.onclick = () => setMode(b.dataset.mode); });
  $('btnStart').onclick = cycleStart;
  $('btnHold').onclick = feedHold;
  $('btnReset').onclick = () => { reset(); addMsg('info', tl('リセットしました')); };
  $('btnEmg').onclick = emergency;
  $('btnDoor').onclick = door;
  $('btnTail').onclick = tailToggle;
  $('btnGauge').onclick = manualGauge;
  const tg = (id, key, after) => { const b = $(id); b.onclick = () => { ovr[key] = !ovr[key]; b.classList.toggle('on', ovr[key]); if (after) after(); }; };
  tg('btnSingle', 'single');
  tg('btnSkip', 'skip', () => { if (!isAuto()) compilePreview(); });
  tg('btnOpt', 'opt');
  tg('btnRapidJog', 'rapidJog');
  const fillSel = (id, list, fmt, val, key) => {
    const s = $(id);
    s.innerHTML = list.map((v) => `<option value="${v}"${v === val ? ' selected' : ''}>${fmt(v)}</option>`).join('');
    s.onchange = () => { ovr[key] = +s.value; };
  };
  fillSel('feedOv', FEED_OV, (v) => v + '%', 100, 'feed');
  fillSel('spOv', SP_OV, (v) => v + '%', 100, 'spindle');
  fillSel('jogFeed', JOG_FEEDS, (v) => v + ' mm/min', 100, 'jogFeed');
  $('rapidOv').onchange = (e) => { ovr.rapid = +e.target.value; };
  document.querySelectorAll('[data-jog]').forEach((b) => {
    const axis = b.dataset.jog[0], dir = b.dataset.jog[1] === '+' ? 1 : -1;
    b.addEventListener('pointerdown', (e) => {
      b.setPointerCapture(e.pointerId);
      if (sim.emg) { addMsg('warn', tl('非常停止中です')); return; }
      if (sim.alarm) { addMsgOnce('jogalm', 'warn', tl('アラーム中です。［RESET］を押してください')); return; }
      if (isAuto() && sim.run === 'run') return;
      if (sim.mode === 'REF') {
        if (dir < 0) { addMsg('warn', tl('原点復帰は ＋ 方向のボタンで行います')); return; }
        if (!sim.ref.x && axis !== 'x') addMsgOnce('refx', 'warn', tl('先に X 軸（砥石台）を原点復帰すると安全です'));
        sim.refMove = axis;
      } else if (sim.mode === 'JOG') sim.jog = { axis, dir };
      else addMsgOnce('jogmode', 'warn', tl('ジョグはモード［ジョグ］、原点復帰はモード［原点復帰］で行います'));
    });
    const up = () => { if (sim.jog && sim.jog.axis === axis) { sim.jog = null; if (!isAuto()) scheduleCompile(); } };
    b.addEventListener('pointerup', up);
    b.addEventListener('pointercancel', up);
  });
  const segSel = (id, cb) => {
    const btns = document.querySelectorAll(`#${id} button`);
    btns.forEach((b) => { b.onclick = () => { btns.forEach((x) => x.classList.toggle('on', x === b)); cb(b.dataset.v); }; });
  };
  segSel('hndAxis', (v) => { sim.hnd.axis = v; });
  segSel('hndMul', (v) => { sim.hnd.mul = +v; });
  document.querySelector('#hndAxis button').classList.add('on');
  document.querySelector('#hndMul button').classList.add('on');
  {
    let html = '';
    for (let i = 0; i < 100; i++) { const a = (i / 100) * Math.PI * 2, r1 = i % 10 ? 50 : 48; html += `<line x1="${Math.sin(a) * r1}" y1="${-Math.cos(a) * r1}" x2="${Math.sin(a) * 55}" y2="${-Math.cos(a) * 55}"/>`; }
    $('wheelTicks').innerHTML = html;
  }
  let wheelAngle = 0;
  function pulse(n) {
    if (sim.mode !== 'HND') { addMsgOnce('hnd', 'warn', tl('ハンドルはモード［ハンドル］で使います')); return; }
    if (sim.alarm || sim.emg) return;
    sim.hnd.q += n * sim.hnd.mul * 0.001;
    wheelAngle += n * 3.6;
    $('wheelRot').setAttribute('transform', `rotate(${wheelAngle})`);
  }
  {
    const w = $('wheel');
    let drag = null;
    const ang = (e) => { const r = w.getBoundingClientRect(); return Math.atan2(e.clientX - (r.left + r.width / 2), -(e.clientY - (r.top + r.height / 2))) * 180 / Math.PI; };
    w.addEventListener('pointerdown', (e) => { w.setPointerCapture(e.pointerId); drag = { a: ang(e), acc: 0 }; });
    w.addEventListener('pointermove', (e) => {
      if (!drag) return;
      let d = ang(e) - drag.a; if (d > 180) d -= 360; if (d < -180) d += 360;
      drag.a = ang(e); drag.acc += d;
      const n = Math.trunc(drag.acc / 3.6);
      if (n) { drag.acc -= n * 3.6; pulse(n); }
    });
    w.addEventListener('pointerup', () => { drag = null; });
    w.addEventListener('wheel', (e) => { e.preventDefault(); pulse(e.deltaY < 0 ? 1 : -1); }, { passive: false });
    $('hndPlus').onclick = () => pulse(1);
    $('hndMinus').onclick = () => pulse(-1);
  }
  $('spCW').onclick = () => manualSpindle(1);
  $('spStop').onclick = () => manualSpindle(0);
  $('whOn').onclick = () => manualWheel(true);
  $('whOff').onclick = () => manualWheel(false);
  $('clOn').onclick = () => manualCoolant(true);
  $('clOff').onclick = () => manualCoolant(false);

  // ================= シミュレータの設定 =================
  {
    const btns = document.querySelectorAll('#speedSeg button');
    const sel = () => btns.forEach((b) => b.classList.toggle('on', +b.dataset.v === ovr.speed));
    btns.forEach((b) => { b.onclick = () => { ovr.speed = +b.dataset.v; sel(); }; });
    sel();
  }
  document.querySelectorAll('.tabs button').forEach((b) => {
    b.onclick = () => {
      document.querySelectorAll('.tabs button').forEach((x) => x.classList.toggle('on', x === b));
      document.querySelectorAll('.tab').forEach((t) => { t.hidden = t.id !== b.dataset.tab; });
    };
  });
  document.querySelector('.tabs button').classList.add('on');
  // ---- 砥石 ----
  $('btnNewWheel').onclick = () => {
    if (!manualOK()) return;
    if (sim.whRpm > 1 || sim.whOn) { addMsg('warn', tl('砥石を止めてから交換します（砥石 停止）')); return; }
    if (SPEC.C0 + sim.pos.x / 2 - WH.D / 2 < (stock ? stock.d / 2 : 0) + 20) { addMsg('warn', tl('砥石台を後退させてから交換します（+X）')); return; }
    wheel.prof = newWheelProf(); wheel.dNom = WH.D; wheel.dressed = false; wheelStat(); saveWheel();
    measure();
    addMsg('info', tl('砥石を新品（φ{0}×{1}）に交換して、補正 01・02 の X を入れ直しました。使う前にドレッシング（G65 P9201）で振れを取ります', WH.D, WH.W));
    if (!isAuto()) compilePreview();
  };
  // ---- ワーク ----
  $('workSel').innerHTML = Object.entries(WORKS).map(([k, w]) => `<option value="${k}"${k === cfg.work ? ' selected' : ''}>${esc(tl(w.name))}</option>`).join('');
  $('stRes').value = String(cfg.res);
  $('stAutoMeas').checked = cfg.autoMeasure;
  $('stAutoMeas').onchange = (e) => { cfg.autoMeasure = e.target.checked; saveCfg(); };
  function newWork(msg) {
    if (isAuto() && sim.run !== 'reset') { addMsg('warn', tl('運転中はワークを交換できません（RESET してから）')); return false; }
    if (Math.abs(sim.sAct) > 0.5 || sim.spin) { addMsg('warn', tl('ワークを交換するときは工作主軸を止めてください')); return false; }
    if (sim.gaugePos > 0.05) { addMsg('warn', tl('定寸装置を上げてからワークを交換します')); return false; }
    if (SPEC.C0 + sim.pos.x / 2 - maxProfC < 60) { addMsg('warn', tl('ワークを交換するときは、砥石台を後退させてください（ジョグで +X、または MDI で G28 U0.）')); return false; }
    placeStock();
    sim.removed = 0;
    if (cfg.autoMeasure) measure();
    if (!isAuto()) compilePreview();
    if (msg) addMsg('info', msg);
    return true;
  }
  $('btnStock').onclick = () => {
    const old = { work: cfg.work, res: cfg.res };
    cfg.work = $('workSel').value; cfg.res = +$('stRes').value;
    if (!newWork(tl('ワークを {0} にしました', tl(WORKS[cfg.work].name)))) { Object.assign(cfg, old); $('workSel').value = cfg.work; return; }
    saveCfg();
  };
  $('btnNewWork').onclick = () => newWork(tl('ワークを新品（研削前）に交換しました'));
  // ---- 表示 ----
  const bindChk = (id, get, set) => { const el = $(id); el.checked = get(); el.onchange = () => { set(el.checked); saveCfg(); }; };
  const setPath = (v) => {
    cfg.view.path = v; saveCfg(); v3.setPathVisible(v);
    $('vPath').checked = v;
    const b = $('btnPath'); b.classList.toggle('on', v); b.textContent = v ? tl('経路 表示') : tl('経路 なし');
  };
  $('vPath').onchange = () => setPath($('vPath').checked);
  $('btnPath').onclick = () => setPath(!cfg.view.path);
  document.addEventListener('keydown', (e) => {
    if (e.key !== 'p' && e.key !== 'P') return;
    const t = e.target;
    if (t && (t.tagName === 'TEXTAREA' || t.tagName === 'INPUT' || t.tagName === 'SELECT')) return;
    setPath(!cfg.view.path);
  });
  setPath(cfg.view.path);
  bindChk('vCover', () => cfg.view.cover, (v) => { cfg.view.cover = v; v3.hideCam.on = v; });
  bindChk('vChips', () => cfg.view.chips, (v) => { cfg.view.chips = v; if (!v) v3.clearChips(); });
  $('btnClearChips').onclick = () => v3.clearChips();
  bindChk('pGauge', () => cfg.gauge, (v) => { cfg.gauge = v; if (!v) { sim.gauge = 0; sim.gaugePos = 0; } if (!isAuto()) compilePreview(); });
  bindChk('pDefl', () => cfg.defl, (v) => { cfg.defl = v; sim.defl = 0; });
  bindChk('pLinRapid', () => cfg.linRapid, (v) => { cfg.linRapid = v; if (!isAuto()) compilePreview(); });
  bindChk('pResetCommons', () => cfg.resetCommons, (v) => { cfg.resetCommons = v; });
  bindChk('pNeedRef', () => cfg.needRef, (v) => { cfg.needRef = v; addMsg('info', v ? tl('次に開いたとき（電源投入）から原点復帰が必要になります') : tl('次に開いたときから原点復帰なしで運転できます')); });
  $('views').innerHTML = Object.entries(v3.VIEWS).map(([k, v]) => `<button data-v="${k}">${v.name}</button>`).join('');
  $('views').addEventListener('click', (e) => { const b = e.target.closest('button'); if (b) v3.setView(b.dataset.v); });
  // ================= プログラム一覧 =================
  let progs = [], curO = 0, mainLines = 0, libMap = [];
  const progNum = (text) => { const m = String(text).match(/^\s*O(\d+)/m); return m ? +m[1] : null; };
  const progLabel = (o = curO) => 'O' + String(o).padStart(4, '0');
  const progTitle = (p) => { const m = p.text.match(/^\s*O\d+\s*\(([^)]*)\)/m); return m ? m[1].trim() : ''; };
  const saveProgs = () => { store.set('grsim.progs', progs); store.set('grsim.cur', curO); };
  const curProg = () => progs.find((p) => p.o === curO);
  const nextFree = (from = 1000) => { let n = from; while (progs.some((p) => p.o === n)) n++; return n; };
  function libSrc(exceptO) {
    libMap = [];
    let text = '', line = 0;
    for (const p of progs) {
      if (p.o === exceptO) continue;
      const n = p.text.split('\n').length;
      libMap.push({ start: line, end: line + n, o: p.o });
      text += (text ? '\n' : '') + p.text;
      line += n;
    }
    return text;
  }
  function buildSrc() {
    mainLines = ta.value.split('\n').length;
    const lib = libSrc(curO);
    for (const m of libMap) { m.start += mainLines; m.end += mainLines; }
    return lib ? ta.value + '\n' + lib : ta.value;
  }
  function libLine(line) {
    const map = isAuto() && sim.runLib ? sim.runLib.map : libMap;
    const m = map.find((x) => line >= x.start && line < x.end);
    return m ? { label: progLabel(m.o), local: line - m.start, o: m.o } : null;
  }
  function commitEditor() {
    const p = curProg();
    if (!p) return;
    p.text = ta.value;
    const n = progNum(ta.value);
    if (n !== null && n !== p.o) {
      if (progs.some((q) => q !== p && q.o === n)) addMsgOnce('dupO', 'warn', tl('{0} はすでに一覧にあります（番号は {1} のまま）', progLabel(n), progLabel(p.o)));
      else { p.o = n; curO = n; }
    }
    saveProgs();
    renderProgList();
  }
  function renderProgList() {
    const sel = $('progSel');
    if (document.activeElement === sel) return;
    sel.innerHTML = progs.slice().sort((a, b) => a.o - b.o)
      .map((p) => `<option value="${p.o}"${p.o === curO ? ' selected' : ''}>${progLabel(p.o)}  ${esc(progTitle(p)).slice(0, 26)}</option>`).join('');
  }
  const busy = () => { if (isAuto() && sim.run !== 'reset') { addMsg('warn', tl('運転中はプログラムを切り替えられません（RESET してから）')); return true; } return false; };
  function selectProg(o) {
    if (busy()) { renderProgList(); return; }
    commitEditor();
    curO = o;
    ta.value = curProg().text; ta.scrollTop = 0;
    saveProgs(); renderProgList(); renderGutter(); compilePreview();
  }
  /** 1 つの文に O 番号がいくつもあれば、O 番号ごとに分ける（実機の NC メモリと同じく、プログラムは O 番号ごとに別々） */
  function splitProgs(text) {
    const lines = String(text).split(/\r?\n/), at = [];
    lines.forEach((t, i) => { if (/^\s*O\d+/i.test(t)) at.push(i); });
    if (at.length <= 1) return [text];
    const trim = (arr) => { while (arr.length && /^\s*%?\s*$/.test(arr[arr.length - 1])) arr.pop(); return arr; };
    const out = [trim(lines.slice(0, at[1])).join('\n') + '\n%'];
    for (let k = 1; k < at.length; k++) out.push('%\n' + trim(lines.slice(at[k], at[k + 1] ?? lines.length)).join('\n') + '\n%');
    return out;
  }
  function addProg(text) {
    if (busy()) return 0;
    const parts = splitProgs(text);
    text = parts[0];
    let n = progNum(text);
    if (n === null) { n = nextFree(); text = `O${String(n).padStart(4, '0')}\n` + text; }
    const old = progs.find((p) => p.o === n);
    if (old && old.text !== text && !confirm(tl('{0} はすでに一覧にあります。上書きしますか？', progLabel(n)))) return 0;
    commitEditor();
    // 後ろのプログラム（マクロ・サブプログラム）は一覧に別に入れる
    for (const t of parts.slice(1)) {
      const k = progNum(t);
      if (k === null) continue;
      const o2 = progs.find((q) => q.o === k);
      if (o2) { if (o2.text !== t) { o2.text = t; addMsg('info', tl('{0} を新しい内容に入れ替えました', progLabel(k))); } }
      else { progs.push({ o: k, text: t }); addMsg('info', tl('{0} を一覧に別のプログラムとして入れました（O 番号ごとに分けて保存）', progLabel(k))); }
    }
    if (old) old.text = text; else progs.push({ o: n, text });
    curO = n;
    ta.value = text; ta.scrollTop = 0;
    saveProgs(); renderProgList(); renderGutter(); compilePreview();
    return n;
  }
  function askNumber(msg, def) {
    const v = prompt(msg, String(def));
    if (v === null) return 0;
    const n = parseInt(String(v).replace(/^\s*O/i, ''), 10);
    if (!(n >= 1 && n <= 9999)) { addMsg('warn', tl('O 番号は 1〜9999 で入れてください')); return 0; }
    if (progs.some((p) => p.o === n)) { addMsg('warn', tl('{0} はすでに一覧にあります', progLabel(n))); return 0; }
    return n;
  }
  $('progSel').onchange = (e) => selectProg(+e.target.value);
  $('btnNewProg').onclick = () => {
    if (busy()) return;
    const n = askNumber(tl('新しいプログラムの O 番号（1〜9999）'), nextFree());
    if (!n) return;
    addProg(`%\nO${String(n).padStart(4, '0')} (NEW)\nG21 G40 G97 G99\n\nM30\n%`);
    setMode('EDIT');
    ta.focus(); const p = ta.value.indexOf('\n\nM30'); if (p >= 0) ta.setSelectionRange(p + 1, p + 1);
    addMsg('info', tl('{0} を作りました（モード［編集］）', progLabel(n)));
  };
  $('btnCopyProg').onclick = () => {
    if (busy()) return;
    const n = askNumber(tl('{0} をコピーする先の O 番号', progLabel()), nextFree(curO + 1));
    if (!n) return;
    commitEditor();
    const t = curProg().text.replace(/^(\s*)O\d+/m, `$1O${String(n).padStart(4, '0')}`);
    addProg(progNum(t) === n ? t : `O${String(n).padStart(4, '0')}\n` + t);
    addMsg('info', tl('{0} にコピーしました', progLabel(n)));
  };
  $('btnDelProg').onclick = () => {
    if (busy()) return;
    if (progs.length <= 1) { addMsg('warn', tl('最後の 1 本は削除できません')); return; }
    if (!confirm(tl('{0} を削除しますか？（元に戻せません）', progLabel()))) return;
    const o = curO;
    progs = progs.filter((p) => p.o !== o);
    curO = progs.slice().sort((a, b) => a.o - b.o)[0].o;
    ta.value = curProg().text; ta.scrollTop = 0;
    saveProgs(); renderProgList(); renderGutter(); compilePreview();
    addMsg('info', tl('{0} を削除しました', progLabel(o)));
  };
  function initProgs() {
    const saved = store.get('grsim.progs', null);
    if (Array.isArray(saved) && saved.length && saved.every((p) => p && p.o > 0 && typeof p.text === 'string')) progs = saved;
    else {
      progs = [];
      for (const k of [0, 1, 2, 3]) { const tt = SAMPLES[k].code(), n = progNum(tt); if (!progs.some((p) => p.o === n)) progs.push({ o: n, text: tt }); }
    }
    curO = store.get('grsim.cur', progs[0].o);
    if (!curProg()) curO = progs[0].o;
    ta.value = curProg().text;
    saveProgs(); renderProgList();
  }
  // ================= ファイル・サンプル =================
  const sampleSel = $('sampleSel');
  sampleSel.innerHTML = tl('<option value="">サンプルを選ぶ…</option>') + SAMPLES.map((s, i) => `<option value="${i}">${s.name}</option>`).join('');
  sampleSel.onchange = () => {
    const i = sampleSel.value;
    sampleSel.value = '';
    if (i === '') return;
    if (isAuto() && sim.run !== 'reset') { addMsg('warn', tl('運転中はプログラムを読み込めません（RESET してから）')); return; }
    if (sim.mode !== 'EDIT') setMode('EDIT');
    const smp = SAMPLES[+i];
    const o = addProg(smp.code());
    if (o) addMsg('info', tl('サンプルを {0} として一覧に入れました: {1}（モードを［編集］にしました）', progLabel(o), smp.name));
    // ワークの指定があるサンプル：ワークを合わせるか聞く
    if (o && smp.work && smp.work !== cfg.work) {
      const name = tl(WORKS[smp.work].name);
      if (confirm(tl('このサンプルはワーク「{0}」を使います。ワークをそれに替えますか？', name))) {
        const old = cfg.work;
        cfg.work = smp.work; $('workSel').value = cfg.work;
        if (newWork(tl('ワークを {0} にしました', name))) saveCfg(); else { cfg.work = old; $('workSel').value = old; }
      }
    }
  };
  $('btnOpen').onclick = () => $('fileInput').click();
  $('fileInput').onchange = (e) => {
    const file = e.target.files[0];
    if (!file) return;
    const rd = new FileReader();
    rd.onload = () => {
      if (isAuto() && sim.run !== 'reset') { addMsg('warn', tl('運転中は読み込めません')); return; }
      const o = addProg(String(rd.result));
      if (o) addMsg('info', tl('ファイル {0} を {1} として一覧に入れました', file.name, progLabel(o)));
    };
    rd.readAsText(file);
    e.target.value = '';
  };
  $('btnSave').onclick = () => {
    const m = ta.value.match(/^\s*O(\d+)/m);
    const name = (m ? 'O' + m[1] : 'program') + '.nc';
    const url = URL.createObjectURL(new Blob([ta.value], { type: 'text/plain' }));
    const a = document.createElement('a'); a.href = url; a.download = name; a.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  };
  // ---- 状態（砥石・補正・ワーク座標・プログラム一覧・機械の位置・設定）をファイルに保存・読込、初期化 ----
  const STATE_KEYS = ['cfg', 'wheel', 'ofs', 'vars', 'progs', 'cur', 'machine'];
  const stamp = () => { const d = new Date(), p = (n) => String(n).padStart(2, '0'); return `${String(d.getFullYear()).slice(2)}${p(d.getMonth() + 1)}${p(d.getDate())}_${p(d.getHours())}${p(d.getMinutes())}`; };
  $('btnStateSave').onclick = () => {
    commitEditor(); saveMachine(); saveCfg(); saveOfs();
    const data = { app: 'grsim-state', ver: 1, saved: new Date().toLocaleString('sv-SE').slice(0, 16) };
    for (const k of STATE_KEYS) data[k] = store.get('grsim.' + k, null);
    const url = URL.createObjectURL(new Blob([JSON.stringify(data, null, 1)], { type: 'application/json' }));
    const a = document.createElement('a'); a.href = url; a.download = `grsim_state_${stamp()}.json`; a.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
    addMsg('ok', tl('状態をファイルに保存しました（砥石・補正・ワーク座標・プログラム {0} 本・機械の位置・設定）', progs.length));
  };
  const reopen = (msg) => {   // 保存した値で開き直す（電源の入れ直しと同じ）
    noAutoSave = true;
    sessionStorage.setItem('grsim.reopenMsg', msg);
    location.reload();
  };
  $('btnStateLoad').onclick = () => {
    if (isAuto() && sim.run !== 'reset') { addMsg('warn', tl('運転中は読み込めません（RESET してから）')); return; }
    $('stateInput').click();
  };
  $('stateInput').onchange = (e) => {
    const file = e.target.files[0];
    e.target.value = '';
    if (!file) return;
    const rd = new FileReader();
    rd.onload = () => {
      let d;
      try { d = JSON.parse(String(rd.result)); } catch (er) { d = null; }
      if (!d || d.app !== 'grsim-state') { addMsg('warn', tl('{0} はこのシミュレータの状態ファイルではありません', file.name)); return; }
      if (!confirm(tl('{0} の状態を読み込みます。今の砥石・補正・ワーク座標・プログラム一覧は置き換わります（ページを開き直します）。よろしいですか？', file.name))) return;
      for (const k of STATE_KEYS) { if (d[k] !== null && d[k] !== undefined) store.set('grsim.' + k, d[k]); }
      reopen(tl('状態ファイル {0} を読み込みました（保存 {1}）。ワークは新品です', file.name, String(d.saved || '').slice(0, 16).replace('T', ' ')));
    };
    rd.readAsText(file);
  };
  $('btnInit').onclick = () => {
    if (isAuto() && sim.run !== 'reset') { addMsg('warn', tl('運転中は初期化できません（RESET してから）')); return; }
    if (!confirm(tl('初期化します：機械の位置・砥石（新品）・ワーク（新品）・ワークシフト（0）・補正（入れ直し）・マクロ変数 #500〜 を最初の状態に戻します。\nプログラム一覧、ワークの種類、表示やパラメータの設定はそのままです。よろしいですか？'))) return;
    commitEditor();
    noAutoSave = true;
    localStorage.removeItem('grsim.ofs');
    localStorage.removeItem('grsim.wheel');
    store.set('grsim.vars', {});
    store.set('grsim.machine', { pos: { x: 0, z: 0 } });
    reopen(tl('初期化しました（機械の位置・砥石・ワーク・ワークシフト・補正・マクロ変数）'));
  };
  $('btnHelp').onclick = () => { $('helpDlg').hidden = false; };
  $('btnCodes').onclick = () => { $('codesDlg').hidden = false; };
  $('helpClose').onclick = () => { $('helpDlg').hidden = true; };
  document.querySelectorAll('[data-close]').forEach((b) => { b.onclick = () => { $(b.dataset.close).hidden = true; }; });
  for (const id of ['helpDlg', 'codesDlg']) $(id).onclick = (e) => { if (e.target.id === id) $(id).hidden = true; };
  document.addEventListener('keydown', (e) => { if (e.key === 'Escape') { $('helpDlg').hidden = true; $('codesDlg').hidden = true; } });

  // ================= 毎フレーム =================
  function machineState(dt) {
    const m = sim.curStep && sim.curStep.snap && isAuto() ? sim.curStep.snap : sim.modal;
    const ox = isAuto() ? sim.ox : offOf({ ...m, ofsNo: sim.ofsNo }).x, oz = offOf({ ...m, ofsNo: sim.ofsNo }).z;
    const s = sim.curStep;
    const title = sim.emg ? tl('EMG 非常停止') : sim.alarm ? 'ALARM' : { run: tl('自動運転中'), hold: tl('フィードホールド'), stop: tl('停止'), reset: sim.mode }[sim.run];
    const color = sim.emg || sim.alarm ? '#b3261e' : sim.run === 'run' ? '#2f6b3f' : sim.run === 'hold' || sim.run === 'stop' ? '#9a7b00' : '#3a4a5c';
    const hl = SPEC.zref + sim.pos.z, gh = hl + WH.W / 2;
    const gr = stock ? stock.outerAt(gh) : 0;
    return {
      pos: sim.pos, wheelR: maxProfC, wheelRpm: sim.whRpm, spin: Math.sign(sim.sAct), S: Math.abs(sim.sAct), cool: sim.cool, door: sim.door,
      tail: sim.tailPos, gauge: cfg.gauge ? sim.gaugePos : 0, gaugeR: gr || 20, hasGauge: cfg.gauge,
      grind: sim.rate > 0.5 && cfg.view.chips ? { h: gh, r: SPEC.C0 + sim.pos.x / 2 - maxProfC, w: WH.W * 0.8, rate: sim.rate } : null,
      lamp: sim.emg || sim.alarm ? 'alarm' : sim.run === 'run' ? 'run' : (sim.run === 'hold' || sim.run === 'stop' || sim.done) ? 'stop' : 'off',
      screen: uiTick ? {
        title, color, o: progLabel(), block: s && isAuto() ? s.text : '',
        x: +(sim.pos.x - ox).toFixed(3), z: +(sim.pos.z - oz).toFixed(3), t: tcode(), s: Math.round(Math.abs(sim.sAct)),
        f: sim.run === 'run' || sim.moving ? Math.round(sim.feedNow) : 0, gauge: gaugeDia() !== null ? gaugeText() : '',
        status: `${$('stMode').textContent} ${$('stRun').textContent} ${$('stMtn').textContent} ${$('stAlm').textContent}`,
      } : lastScreen,
    };
  }
  let lastScreen = {}, uiTick = false;
  let last = performance.now(), lastUI = 0;
  function frame(now) {
    const dt = Math.min(0.05, (now - last) / 1000);
    last = now;
    sim.frameRemoved = 0;
    const t0 = sim.time;
    if (!sim.emg) {
      if (sim.run === 'run' && !sim.alarm) advance(dt);
      manual(dt);
    }
    if (sim.run !== 'run' || sim.emg || sim.alarm) spinStep(dt);
    // 削れる速さ（mm³/s）と比研削量 Q'（砥石の幅 1mm あたり）。火花の量・焼け・過負荷に使う
    const sdt = sim.time - t0;
    const r = sdt > 0 ? sim.frameRemoved / sdt : 0;
    sim.rate += (r - sim.rate) * Math.min(1, dt * 12);
    if (sim.time - sim.contactT > 0.3) sim.rate = 0;
    sim.qw = sim.rate / WH.W;
    if (!sim.alarm && r / WH.W > QMAX) raise(tl('SIM 研削の負荷が大きすぎます（比研削量 {0} mm³/mm·s。砥石軸モータの過負荷）。切込みの送りを遅くします', (r / WH.W).toFixed(1)), { stopSpindle: true });
    else if (r / WH.W > QWARN && !burnWarned) { burnWarned = true; addMsg('warn', tl('研削焼けのおそれ：比研削量 {0} mm³/mm·s（目安 {1} まで）。送りが速すぎます', (r / WH.W).toFixed(1), QWARN), curLine()); }
    if (sim.dry && !dryWarned) { dryWarned = true; addMsg('warn', tl('クーラントなしで研削しています（M08。焼け・寸法の狂いのもと）'), curLine()); }
    sim.dry = false;
    if (sim.door !== sim.doorTarget) sim.door += Math.sign(sim.doorTarget - sim.door) * Math.min(Math.abs(sim.doorTarget - sim.door), dt * 1.2);
    if (sim.tailPos !== sim.tail) sim.tailPos += Math.sign(sim.tail - sim.tailPos) * Math.min(Math.abs(sim.tail - sim.tailPos), dt * 1.5);
    if (!(isAuto() && sim.run === 'run') && sim.gaugePos !== sim.gauge) sim.gaugePos += Math.sign(sim.gauge - sim.gaugePos) * Math.min(Math.abs(sim.gauge - sim.gaugePos), dt / GAUGE_T);
    if (stock) stock.update();
    uiTick = now - lastUI > 80;
    const st = machineState(dt);
    if (uiTick) lastScreen = st.screen;
    v3.update(st, dt);
    v3.render();
    if (uiTick) { updateUI(); lastUI = now; }
    requestAnimationFrame(frame);
  }
  // ---- 左の欄の幅（境目をドラッグ。保存して次も同じ幅。ダブルクリックで元の幅） ----
  {
    const lay = document.querySelector('.layout'), sp = $('split'), DEF = 340;
    const clamp = (w) => Math.max(240, Math.min(w, window.innerWidth - 410 - 320));
    const apply = (w) => lay.style.setProperty('--left-w', clamp(w) + 'px');
    apply(store.get('grsim.leftW', DEF));
    let drag = null;
    sp.addEventListener('pointerdown', (e) => {
      sp.setPointerCapture(e.pointerId);
      drag = { x: e.clientX, w: lay.querySelector('.panel.left').getBoundingClientRect().width };
      document.body.classList.add('splitting');
    });
    sp.addEventListener('pointermove', (e) => { if (drag) apply(drag.w + e.clientX - drag.x); });
    const end = () => {
      if (!drag) return;
      drag = null; document.body.classList.remove('splitting');
      store.set('grsim.leftW', Math.round(lay.querySelector('.panel.left').getBoundingClientRect().width));
      positionHL();
    };
    sp.addEventListener('pointerup', end);
    sp.addEventListener('pointercancel', end);
    sp.addEventListener('dblclick', () => { apply(DEF); store.set('grsim.leftW', DEF); });
    window.addEventListener('resize', () => apply(store.get('grsim.leftW', DEF)));
  }

  // ================= 起動 =================
  initProgs();
  placeStock();
  if (ofs.fresh) measure();
  renderOfs(); renderWcs(); renderAlarms();
  setMode(refAll() ? 'MEM' : 'REF');
  setRun('reset');
  renderGutter();
  compilePreview();
  v3.setView('all');
  v3.resize();
  { const m = sessionStorage.getItem('grsim.reopenMsg'); if (m) { sessionStorage.removeItem('grsim.reopenMsg'); setTimeout(() => addMsg('ok', m), 0); } }
  if (!refAll()) addMsg('info', tl('電源投入（インクリメンタル検出器）。まず原点復帰：モード［原点復帰］で ＋X → ＋Z を押します'));
  else addMsg('info', tl('電源投入。アブソリュート検出器なので、電源を切る前の位置から原点復帰なしで運転できます'));
  if (!wheel.dressed) addMsg('info', tl('砥石は新品です。研削の前にドレッシング（サンプル「ドレッシング」か G65 P9201）で振れを取ります'));
  window.__sim = sim; window.__v3 = v3;
  window.__api = { cycleStart, reset, setMode, door, tailToggle, manualWheel, get stock() { return stock; }, ofs, wheel, compilePreview, get preview() { return preview; }, ovr, measure, newWork, cfg, wheelStat };
  requestAnimationFrame(frame);
})();
