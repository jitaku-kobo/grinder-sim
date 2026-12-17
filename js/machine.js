/* CNC 円筒研削盤（ストレート形・テーブル移動形・2 軸）の 3D
   世界座標：Z が上、単位 mm。ワークの中心線は (x, 0, HC)、オペレータ側（正面）が -Y、砥石台は奥（+Y）。
   砥石台は X（前後 = Y 方向）だけに動き、左右には動かない。テーブル（主軸台・心押し台・ドレッサ・ワーク）が Z（左右）に動く。
   テーブルの上の位置 h = 主軸台のセンタの先からの距離（右が +）。
   機械座標 {x(直径値), z}：
     砥石の中心とワークの中心の距離 C = C0 + x/2
     砥石の左の側面のテーブル上の位置 hl = zref + z（テーブルの世界の位置 = -hl、砥石の左の側面は世界 x = 0 に固定） */
(function (global) {
  'use strict';
  const THREE = global.THREE;

  // ================= 機械の仕様 =================
  const SPEC = {
    travel: { x: [-720, 0], z: [-760, 0] },   // ストローク（機械座標、原点は＋端）。X は直径値
    C0: 520,                    // 機械 X0 のとき、砥石の中心とワークの中心の距離
    zref: 700,                  // 機械 Z0 のとき、砥石の左の側面のテーブル上の位置
    HC: 1050,                   // センタの高さ（床から）
    rapid: 10000,               // 早送り mm/min（X は半径値で）
    accel: 1500,                // 早送りの加速度 mm/s²
    maxRpm: 500,                // 工作主軸の最高回転数 min⁻¹
    wheel: { D: 405, W: 40, Dmin: 305, bore: 127, vRated: 33, vMax: 45, maxRpm: 2200 },   // 砥石（外径・幅・使用限度径・穴）、周速 m/s
    head: { plate: 95 },        // 主軸台：回し板の半径
    tail: { cone: 40, quill: 70, body: 260 },
    carrier: { h0: 6, h1: 26, r: 40 },   // ケレ（回し金）：ワークの左端に付ける
    dresser: { h: 640, r: 85 }, // 単石ダイヤモンドの先：テーブル上の位置 h、ワークの中心からの距離 r（砥石の向き）
    gap: 0.2,                   // 研削サイクルのエアカットのすきま（直径）
    infeed: 2.0,                // トラバース研削の折り返しでの切込みの速さ mm/min
  };
  const WW = SPEC.wheel.W;

  const box = (x, y, z) => new THREE.BoxGeometry(x, y, z);
  const cylX = (r, h, s = 40) => new THREE.CylinderGeometry(r, r, h, s).rotateZ(Math.PI / 2);
  const cylY = (r, h, s = 32) => new THREE.CylinderGeometry(r, r, h, s);
  const cylZ = (r, h, s = 32) => new THREE.CylinderGeometry(r, r, h, s).rotateX(Math.PI / 2);
  const coneX = (r0, r1, h, s = 32) => new THREE.CylinderGeometry(r1, r0, h, s).rotateZ(-Math.PI / 2);   // -X 側が r0、+X 側が r1
  function mk(geo, m, pos = [0, 0, 0]) {
    const o = new THREE.Mesh(geo, m);
    o.position.set(...pos); o.castShadow = true; o.receiveShadow = true;
    return o;
  }
  function outline(mesh, color = 0x111111) {
    mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(mesh.geometry, 25), new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.45 })));
    return mesh;
  }
  function boxAt(parent, mn, mx, m, edge) {
    const o = mk(box(mx[0] - mn[0], mx[1] - mn[1], mx[2] - mn[2]), m, [(mn[0] + mx[0]) / 2, (mn[1] + mx[1]) / 2, (mn[2] + mx[2]) / 2]);
    if (edge) outline(o, edge);
    parent.add(o); return o;
  }
  /** 軸が X の円筒の一部（外周の帯）と両側の扇形。角度 a：y = r sin a、z = r cos a（a = 0 が真上、270° が手前） */
  function guardGeo(r0, r1, x0, x1, a0, a1, seg = 40) {
    const P = [], I = [];
    const v = (x, r, a) => { P.push(x, r * Math.sin(a), r * Math.cos(a)); return P.length / 3 - 1; };
    for (let k = 0; k < seg; k++) {
      const t0 = a0 + ((a1 - a0) * k) / seg, t1 = a0 + ((a1 - a0) * (k + 1)) / seg;
      // 外周
      let a = v(x0, r1, t0), b = v(x1, r1, t0), c = v(x1, r1, t1), d = v(x0, r1, t1);
      I.push(a, b, c, a, c, d);
      // 両側の扇（r0〜r1）
      for (const x of [x0, x1]) { a = v(x, r0, t0); b = v(x, r1, t0); c = v(x, r1, t1); d = v(x, r0, t1); I.push(a, b, c, a, c, d); }
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute(P, 3));
    g.setIndex(I); g.computeVertexNormals();
    return g;
  }

  function create(host) {
    const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.05;
    host.appendChild(renderer.domElement);
    const ENV = new THREE.PMREMGenerator(renderer).fromScene(new global.RoomEnvironment(renderer), 0.04).texture;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x2a3038);
    scene.fog = new THREE.Fog(0x2a3038, 9000, 22000);
    const camera = new THREE.PerspectiveCamera(38, 1, 5, 60000);
    camera.up.set(0, 0, 1);
    const controls = new global.OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.12;

    scene.add(new THREE.HemisphereLight(0xffffff, 0x50555c, 1.3));
    const sun = new THREE.DirectionalLight(0xffffff, 2.0);
    sun.position.set(-1500, -2800, 4200);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    sun.shadow.bias = -0.0004;
    Object.assign(sun.shadow.camera, { left: -2200, right: 2200, top: 2200, bottom: -2200, near: 500, far: 9000 });
    scene.add(sun);
    const inLamp = new THREE.PointLight(0xfff4e0, 1.2, 2600, 1.2);
    inLamp.position.set(-300, -300, 1900); scene.add(inLamp);

    const std = (color, o = {}) => new THREE.MeshStandardMaterial(Object.assign({ color, roughness: 0.55, metalness: 0.2 }, o));
    const M = {
      body: std(0xe4e7ea, { roughness: 0.45, metalness: 0.15 }), dark: std(0x2b3440, { roughness: 0.5, metalness: 0.35 }),
      gray: std(0x6c7782, { roughness: 0.55, metalness: 0.4 }), accent: std(0x2f7d5b, { roughness: 0.4, metalness: 0.2 }),
      cast: std(0xb9c2bd, { roughness: 0.6, metalness: 0.25 }), cast2: std(0x8f9a95, { roughness: 0.6, metalness: 0.3 }),
      steel: std(0xc9ced4, { roughness: 0.25, metalness: 0.9, envMap: ENV }), bright: std(0xe3e6ea, { roughness: 0.15, metalness: 1, envMap: ENV }),
      black: std(0x15181c, { roughness: 0.6 }), inner: std(0x8d969e, { roughness: 0.6, metalness: 0.3 }),
      glass: new THREE.MeshStandardMaterial({ color: 0xa9cfe6, transparent: true, opacity: 0.2, roughness: 0.05, metalness: 0.1, depthWrite: false, envMap: ENV, envMapIntensity: 0.7 }),
      light: std(0xffffff, { emissive: 0xfff6dd, emissiveIntensity: 1.4 }),
      floor: std(0x5b6168, { roughness: 0.9, metalness: 0.05 }),
      wheel: std(0x9c9a8e, { roughness: 0.95, metalness: 0.0 }), wheelFace: std(0xb9b6a8, { roughness: 1.0, metalness: 0 }),
      guard: std(0x2f7d5b, { roughness: 0.45, metalness: 0.3, side: THREE.DoubleSide }),
      diamond: std(0xf2fbff, { roughness: 0.05, metalness: 0.2, emissive: 0x334455 }),
      orange: std(0xff8a1f, { roughness: 0.5 }), brass: std(0xc8873e, { roughness: 0.3, metalness: 0.9, envMap: ENV }),
    };
    const HC = SPEC.HC;

    // 床
    const floor = mk(new THREE.PlaneGeometry(14000, 14000), M.floor, [0, 0, 0]);
    floor.castShadow = false; scene.add(floor);
    const grid = new THREE.GridHelper(14000, 28, 0x6f767e, 0x646a71);
    grid.rotation.x = Math.PI / 2; grid.position.z = 0.5; scene.add(grid);

    // ================= 形の部品 =================
    const RB = global.RoundedBoxGeometry;
    /** 角を丸めた箱（鋳物・カバーらしく見せる） */
    function rbox(parent, mn, mx, m, r = 10, edge) {
      const w = mx[0] - mn[0], d = mx[1] - mn[1], h = mx[2] - mn[2];
      const rr = Math.max(0.5, Math.min(r, w / 2 - 0.5, d / 2 - 0.5, h / 2 - 0.5));
      const o = mk(RB ? new RB(w, d, h, 3, rr) : box(w, d, h), m, [(mn[0] + mx[0]) / 2, (mn[1] + mx[1]) / 2, (mn[2] + mx[2]) / 2]);
      if (edge) outline(o, edge);
      parent.add(o); return o;
    }
    /** 軸が X の輪（内径 ri・外径 ro・厚さ t、x0 から +X へ） */
    function ringX(ri, ro, t, s = 48) {
      return new THREE.LatheGeometry([new THREE.Vector2(ri, 0), new THREE.Vector2(ro, 0), new THREE.Vector2(ro, t), new THREE.Vector2(ri, t), new THREE.Vector2(ri, 0)], s).rotateZ(-Math.PI / 2);
    }
    /** 六角ボルトの頭（向き axis の面に付ける） */
    function bolt(parent, pos, axis, r = 7, m = M.dark) {
      const g = new THREE.CylinderGeometry(r, r, r * 0.7, 6);
      if (axis === 'x') g.rotateZ(Math.PI / 2); else if (axis === 'y') { /* そのまま */ } else g.rotateX(Math.PI / 2);
      const o = mk(g, m, pos); o.castShadow = false; parent.add(o); return o;
    }
    /** 2 点を結ぶ丸棒 */
    function rod(parent, a, b, r, m) {
      const A = new THREE.Vector3(...a), B = new THREE.Vector3(...b), d = B.clone().sub(A);
      const o = mk(new THREE.CylinderGeometry(r, r, d.length(), 14), m);
      o.position.copy(A).add(B).multiplyScalar(0.5);
      o.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d.normalize());
      parent.add(o); return o;
    }
    /** サーボモータ風のモータ（軸は X）。黒い角形の本体、前に角フランジ、後ろは赤いふた（エンコーダ）、上にコネクタ。
     *  xf = フランジ（軸が出る側）の x、xr = 後ろの端の x、a = 本体の角の一辺 */
    function motor(parent, xf, xr, y, z, a) {
      const dir = Math.sign(xr - xf), L = Math.abs(xr - xf), g = new THREE.Group(); parent.add(g);
      const xs = (k) => xf + dir * k;   // フランジから k の位置
      const bx = (k0, k1, w, m, r) => rbox(g, [Math.min(xs(k0), xs(k1)), y - w / 2, z - w / 2], [Math.max(xs(k0), xs(k1)), y + w / 2, z + w / 2], m, r);
      bx(0, L * 0.06, a * 1.12, MM.body, a * 0.05);                 // 角フランジ
      for (const sy of [-1, 1]) for (const sz of [-1, 1]) bolt(g, [xs(L * 0.06 + 2), y + sy * a * 0.45, z + sz * a * 0.45], 'x', a * 0.035, MM.bolt);
      bx(L * 0.06, L * 0.80, a, MM.body, a * 0.16);                  // 本体（角を大きく丸めた角形）
      bx(L * 0.80, L * 0.83, a * 0.9, MM.body, a * 0.1);             // 段
      bx(L * 0.83, L, a * 0.86, MM.red, a * 0.2);                    // 後ろのふた（赤）
      g.add(mk(cylX(a * 0.16, L * 0.06, 24), M.steel, [xs(-L * 0.03), y, z]));   // 軸
      // コネクタ（動力・エンコーダ）と短いケーブル
      for (const [k, w] of [[L * 0.62, 0.26], [L * 0.88, 0.2]]) {
        rbox(g, [xs(k) - a * w / 2, y - a * w / 2, z + a * (k > L * 0.8 ? 0.43 : 0.5)], [xs(k) + a * w / 2, y + a * w / 2, z + a * (k > L * 0.8 ? 0.43 : 0.5) + a * 0.2], MM.conn, 3);
        g.add(mk(cylZ(a * w * 0.32, a * 0.25, 16), MM.conn, [xs(k), y, z + a * (k > L * 0.8 ? 0.43 : 0.5) + a * 0.32]));
      }
      return g;
    }
    /** ベルトカバー：2 つのプーリ（a・b = {y, z, r}）を包む、両端の丸い箱（x0〜x1 の幅）。外の面にボルトとのぞき窓のふた */
    function beltCover(parent, x0, x1, a, b, m) {
      const g = new THREE.Group(); parent.add(g);
      const w = x1 - x0, xc = (x0 + x1) / 2, R = Math.max(a.r, b.r);
      const dy = b.y - a.y, dz = b.z - a.z, L = Math.hypot(dy, dz), ang = Math.atan2(dz, dy);
      g.add(mk(cylX(a.r, w, 48), m, [xc, a.y, a.z]));
      g.add(mk(cylX(b.r, w, 48), m, [xc, b.y, b.z]));
      const mid = mk(new THREE.BoxGeometry(w, L, 2 * Math.min(a.r, b.r)), m, [xc, (a.y + b.y) / 2, (a.z + b.z) / 2]);
      mid.rotation.x = ang; g.add(mid);
      // 外の面（x の外側）の縁取りとボルト
      const xo = Math.abs(x0) > Math.abs(x1) ? x0 : x1, so = Math.sign(xo - xc);
      for (const p of [a, b]) {
        g.add(mk(ringX(p.r - 10, p.r, 4, 48), M.paint2, [xo + (so > 0 ? 0 : -4), p.y, p.z]));
        for (let i = 0; i < 6; i++) { const t = (i / 6) * Math.PI * 2; bolt(g, [xo + so * 2, p.y + Math.sin(t) * (p.r - 18), p.z + Math.cos(t) * (p.r - 18)], 'x', 5); }
      }
      g.add(mk(cylX(30, 8, 24), M.dark, [xo + so * 4, (a.y + b.y) / 2, (a.z + b.z) / 2]));   // 点検口のふた
      void R;
      return g;
    }
    const MG = {
      block: std(0xc9ced3, { roughness: 0.28, metalness: 0.85, envMap: ENV }),   // V ブロック（焼入れ鋼の研削面）
      carbide: std(0x6f747a, { roughness: 0.22, metalness: 0.9, envMap: ENV }),  // 超硬
      stain: std(0xd8dde2, { roughness: 0.2, metalness: 0.95, envMap: ENV }),
      bolt: std(0x24272b, { roughness: 0.35, metalness: 0.7 }),
      knurl: std(0x8a9097, { roughness: 0.5, metalness: 0.8 }),
      jaw: std(0xaeb4ba, { roughness: 0.32, metalness: 0.85, envMap: ENV }),
      boltHead: std(0x3a3e44, { roughness: 0.35, metalness: 0.8 }),
    };
    const MM = {
      body: std(0x1b1d20, { roughness: 0.45, metalness: 0.3 }), red: std(0xc8102e, { roughness: 0.4, metalness: 0.2 }),
      conn: std(0x2b2e33, { roughness: 0.5, metalness: 0.5 }), bolt: std(0x0e0f11, { roughness: 0.4, metalness: 0.6 }),
    };
    // 砥石の外周（白っぽい粒のざらざら）と、側面のラベル
    const grainTex = (() => {
      const c = document.createElement('canvas'); c.width = 256; c.height = 64;
      const g = c.getContext('2d'); g.fillStyle = '#b8b6ad'; g.fillRect(0, 0, 256, 64);
      for (let i = 0; i < 2600; i++) { const v = 140 + Math.random() * 100 | 0; g.fillStyle = `rgb(${v},${v},${v - 8})`; g.fillRect(Math.random() * 256, Math.random() * 64, 1.4, 1.4); }
      const t = new THREE.CanvasTexture(c); t.wrapS = t.wrapT = THREE.RepeatWrapping; t.repeat.set(10, 1); t.colorSpace = THREE.SRGBColorSpace; return t;
    })();
    const labelTex = (() => {
      const S = 512, c = document.createElement('canvas'); c.width = c.height = S;
      const g = c.getContext('2d'), R = S / 2;
      g.fillStyle = '#c9c6bb'; g.beginPath(); g.arc(R, R, R, 0, Math.PI * 2); g.fill();
      for (let i = 0; i < 9000; i++) { const v = 150 + Math.random() * 90 | 0; g.fillStyle = `rgb(${v},${v},${v - 6})`; g.fillRect(Math.random() * S, Math.random() * S, 1.6, 1.6); }
      // ラベル（吸取紙）：穴のまわりの輪
      g.fillStyle = '#2f5d9a'; g.beginPath(); g.arc(R, R, R * 0.47, 0, Math.PI * 2); g.fill();
      g.fillStyle = '#e9eef5'; g.beginPath(); g.arc(R, R, R * 0.44, 0, Math.PI * 2); g.fill();
      g.fillStyle = '#1c3f73'; g.font = `bold ${S * 0.045}px Arial, sans-serif`; g.textAlign = 'center'; g.textBaseline = 'middle';
      g.fillText('WA 60 K 8 V', R, R - R * 0.33); g.fillText('405 x 40 x 127', R, R + R * 0.33);
      g.fillStyle = '#c62828'; g.fillText('MAX 45 m/s', R + R * 0.33, R); g.save(); g.translate(R - R * 0.33, R); g.rotate(-Math.PI / 2); g.fillText('33 m/s', 0, 0); g.restore();
      const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; return t;
    })();
    const MW = {
      rim: new THREE.MeshStandardMaterial({ map: grainTex, roughness: 1, metalness: 0, emissive: 0x2a2924 }),
      back: new THREE.MeshStandardMaterial({ color: 0xb4b1a6, roughness: 1, metalness: 0 }),
      side: new THREE.MeshStandardMaterial({ map: labelTex, roughness: 0.95, metalness: 0 }),
    };
    // 機械の塗装：本体はアイボリー、鋳物はライトグレー、帯は濃い青緑
    M.paint = std(0xdfe1da, { roughness: 0.5, metalness: 0.12 });
    M.paint2 = std(0xc4c9c3, { roughness: 0.55, metalness: 0.2 });
    M.accent = std(0x23595c, { roughness: 0.45, metalness: 0.25 });
    M.guard = std(0xdfe1da, { roughness: 0.5, metalness: 0.15, side: THREE.DoubleSide });
    M.cover = std(0x9aa3a8, { roughness: 0.3, metalness: 0.85, envMap: ENV });   // テレスコピックカバー（ステンレス）
    M.ways = std(0xb9c0c6, { roughness: 0.2, metalness: 0.95, envMap: ENV });

    // ================= ベッド =================
    const BX0 = -1900, BX1 = 1250;
    rbox(scene, [BX0, -560, 0], [BX1, 1500, 140], M.dark, 6);                        // 台座（レベルブロックの上）
    for (const x of [BX0 + 120, BX1 - 120]) for (const y of [-480, 1400]) scene.add(mk(cylZ(45, 40), M.black, [x, y, 20]));
    rbox(scene, [BX0 + 40, -520, 140], [BX1 - 40, 330, 780], M.paint2, 14, 0x8c928d);   // 前のベッド（テーブルの案内）
    boxAt(scene, [BX0 + 60, -526, 300], [BX1 - 60, -520, 340], M.accent);           // 前の帯
    // クーラントのとい（ステンレス、テーブルの手前）
    boxAt(scene, [BX0 + 60, -520, 760], [BX1 - 60, -470, 860], M.cover);
    boxAt(scene, [BX0 + 60, -470, 760], [BX1 - 60, -300, 770], M.cover);
    rbox(scene, [-700, 330, 140], [800, 1460, 800], M.paint2, 14, 0x8c928d);        // 後ろのベッド（砥石台の案内。砥石の下側が通るので低い）
    for (const y of [-170, 60]) boxAt(scene, [BX0 + 60, y - 30, 780], [BX1 - 60, y + 30, 800], M.ways);   // テーブルの案内面
    for (const x of [-560, 420]) boxAt(scene, [x - 35, 360, 800], [x + 35, 1440, 815], M.ways);          // 砥石台の案内面
    // テーブルの両側のテレスコピックカバー（伸び縮み）
    const bellows = [mk(box(1, 330, 24), M.cover), mk(box(1, 330, 24), M.cover)];
    for (const b of bellows) { b.position.set(0, -80, 792); scene.add(b); }
    // 砥石台の後ろのジャバラ
    const backBellows = mk(box(560, 1, 50), M.black); backBellows.position.set(380, 0, 830); scene.add(backBellows);

    // ================= テーブル（Z 軸。主軸台・心押し台・ドレッサ・ワーク） =================
    const table = new THREE.Group(); scene.add(table);
    const TZ = 860;   // テーブル上面（センタの高さ − 190。砥石の下側がテーブルの奥の縁に当たらない高さ）
    // テーブルは奥側（砥石の側）が狭い：ワークの中心から奥へ 95 まで
    rbox(table, [-420, -255, 800], [980, 95, 832], M.paint2, 6, 0x7d8580);         // 下テーブル
    rbox(table, [-400, -225, 832], [960, 90, TZ], M.paint, 4, 0x8c928d);           // 上テーブル（スイベル）
    for (const y of [-150, -65, 20]) boxAt(table, [-400, y - 9, TZ - 6], [960, y + 9, TZ + 0.5], M.dark);   // T 溝
    // スイベルの目盛り板と中心ピン
    boxAt(table, [180, -258, 806], [520, -255, 828], M.ways);
    for (let i = 0; i <= 20; i++) boxAt(table, [190 + i * 16, -259, i % 5 ? 818 : 812], [191.5 + i * 16, -258, 828], M.dark);
    table.add(mk(cylZ(30, 8), M.ways, [350, -150, TZ + 4]));
    // テーブルドッグ（手前の T 溝）
    for (const x of [-300, 860]) { rbox(table, [x - 20, -250, TZ - 40], [x + 20, -225, TZ + 25], M.accent, 3); bolt(table, [x, -252, TZ + 5], 'y', 6); }

    // 主軸台（左）
    const headG = new THREE.Group(); table.add(headG);
    {
      rbox(headG, [-400, -215, TZ], [-70, 90, HC - 95], M.paint, 10, 0x8c928d);      // 台
      rbox(headG, [-385, -200, HC - 115], [-80, 85, HC + 105], M.paint, 30, 0x8c928d);   // 主軸ハウジング
      headG.add(mk(cylX(62, 14, 40), M.paint2, [-80, 0, HC]));                      // 主軸の先
      // モータ（上・奥）とベルトカバー（左）
      motor(headG, -388, -165, -40, HC + 185, 130);                                  // 工作主軸のモータ（フランジは左のベルトカバー側）
      rbox(headG, [-360, -110, HC + 105], [-170, 30, HC + 122], M.paint2, 4);       // モータの台
      beltCover(headG, -500, -388, { y: 0, z: HC, r: 95 }, { y: -40, z: HC + 185, r: 85 }, M.paint);   // ベルトカバー（左。主軸のプーリとモータのプーリ）
      for (const [y, z] of [[-190, TZ + 20], [80, TZ + 20]]) for (const x of [-370, -110]) bolt(headG, [x, y, z], 'z', 8);
    }
    // 回し板（回る）と固定センタ
    const plateG = new THREE.Group(); plateG.position.set(0, 0, HC); headG.add(plateG);
    plateG.add(mk(cylX(SPEC.head.plate, 22, 48), M.paint2, [-64, 0, 0]));
    plateG.add(mk(ringX(SPEC.head.plate - 6, SPEC.head.plate, 23, 48), M.ways, [-75.5, 0, 0]));
    for (let i = 0; i < 6; i++) { const a = (i / 6) * Math.PI * 2 + 0.3; bolt(plateG, [-52.5, Math.sin(a) * 75, Math.cos(a) * 75], 'x', 5); }
    plateG.add(mk(cylX(7, 34, 16), M.bright, [-36, 16, 62]));                      // 回し金のピン（ケレの尾を押す）
    headG.add(mk(cylX(24, 14, 24), M.bright, [-46, 0, HC]));
    headG.add(mk(coneX(22, 0.5, 38), M.bright, [-19, 0, HC]));   // 60° の固定センタ

    // 心押し台（右。ワークの長さに合わせて置き、前進／後退は油圧）
    const tailG = new THREE.Group(); table.add(tailG);
    const tailQ = new THREE.Group(); tailG.add(tailQ);
    {
      const T = SPEC.tail, x0 = T.cone + T.quill, x1 = x0 + T.body;
      rbox(tailG, [x0, -200, TZ], [x1, 85, HC - 70], M.paint, 10, 0x8c928d);
      rbox(tailG, [x0 + 10, -150, HC - 85], [x1 - 10, 82, HC + 82], M.paint, 40, 0x8c928d);
      tailG.add(mk(cylX(62, 12, 40), M.paint2, [x0 + 4, 0, HC]));
      tailG.add(mk(cylX(48, 90, 32), M.accent, [x1 + 40, 0, HC]));                  // 油圧シリンダ（後ろ）
      rbox(tailG, [x1 - 20, -80, HC + 70], [x1 + 30, 20, HC + 110], M.dark, 4);      // 継手のブロック
      rod(tailG, [x1 - 60, -150, HC + 40], [x1 - 60, -230, HC + 160], 9, M.bright); // 手動レバー
      tailG.add(mk(new THREE.SphereGeometry(20, 16, 12), M.black, [x1 - 60, -230, HC + 165]));
      for (const x of [x0 + 30, x1 - 30]) bolt(tailG, [x, -200, TZ + 20], 'y', 9);
      tailQ.add(mk(cylX(32, T.quill + 30), M.bright, [T.cone + (T.quill + 30) / 2, 0, HC]));
      tailQ.add(mk(cylX(25, 14, 24), M.bright, [T.cone + 7, 0, HC]));
      tailQ.add(mk(coneX(0.5, 22, T.cone), M.bright, [T.cone / 2, 0, HC]));
    }

    // ドレッサ（テーブル右端の単石ダイヤモンド。先が砥石の方 +Y を向く）
    {
      const D = SPEC.dresser, g = new THREE.Group(); table.add(g);
      rbox(g, [D.h - 55, -130, TZ], [D.h + 55, 85, TZ + 70], M.paint, 6, 0x8c928d);
      rbox(g, [D.h - 35, -60, TZ + 70], [D.h + 35, 40, HC - 20], M.paint, 6, 0x8c928d);
      rbox(g, [D.h - 22, 20, HC - 40], [D.h + 22, D.r - 40, HC + 20], M.paint2, 4);  // ホルダの台
      g.add(mk(cylY(9, 34), M.bright, [D.h, D.r - 25, HC]));                        // シャンク
      g.add(mk(new THREE.CylinderGeometry(4, 7, 8, 16), M.ways, [D.h, D.r - 6, HC]));
      g.add(mk(new THREE.ConeGeometry(2.2, 3, 8), M.diamond, [D.h, D.r - 1.5, HC]));
      for (const z of [HC - 30, HC + 10]) bolt(g, [D.h + 23, 35, z], 'x', 5);
      boxAt(g, [D.h - 56, -133, TZ + 25], [D.h + 56, -130, TZ + 45], M.orange);
    }

    // ワーク（回る）とケレ（回し金）
    const spin = new THREE.Group(); spin.position.set(0, 0, HC); table.add(spin);
    const carrier = new THREE.Group(); spin.add(carrier);
    {
      const C = SPEC.carrier, m = M.dark, t = C.h1 - C.h0;
      carrier.add(mk(ringX(15.3, 34, t, 40), m, [C.h0, 0, 0]));                     // 輪
      rbox(carrier, [C.h0, -10, 28], [C.h1, 10, 68], m, 3);                         // 尾（外へ）
      rbox(carrier, [-28, 8, 56], [C.h1, 24, 70], m, 3);                            // 尾（回し板のピンの横まで）
      rbox(carrier, [C.h0 + 2, -9, -58], [C.h1 - 2, 9, -30], m, 3);                 // ねじの台
      carrier.add(mk(cylZ(6, 30, 12), M.bright, [(C.h0 + C.h1) / 2, 0, -62]));     // 締めねじ
      bolt(carrier, [(C.h0 + C.h1) / 2, 0, -78], 'z', 8, M.bright);
    }

    // ================= 砥石台（X 軸。手前・奥に動く） =================
    const wheelHead = new THREE.Group(); scene.add(wheelHead);
    const Wc = WW / 2;   // 砥石の幅の中心の世界 x
    {
      const g = wheelHead;
      // 四角い砥石台。砥石はその左の側面に付く（砥石軸は台の中を左右に通り、左の側面から出た軸の先に砥石）
      // 台の前の面は砥石の中心より 90 手前まで（砥石は前に 110 ほど出る）
      rbox(g, [30, -95, 815], [720, 770, 852], M.paint2, 6, 0x7d8580);              // サドル
      rbox(g, [60, -90, 852], [700, 700, HC + 300], M.paint, 28, 0x8c928d);         // 砥石台（箱）
      rbox(g, [60, 240, HC + 290], [700, 700, HC + 350], M.paint, 20);               // 上の段
      boxAt(g, [70, -92, HC + 205], [690, -89, HC + 225], M.accent);                 // 帯
      // 左の側面：主軸の軸受のふた（ボルト留め）と軸の先
      g.add(mk(cylX(130, 14, 48), M.paint2, [53, 0, HC]));
      for (let i = 0; i < 8; i++) { const a = (i / 8) * Math.PI * 2; bolt(g, [45, Math.sin(a) * 112, HC + Math.cos(a) * 112], 'x', 6); }
      g.add(mk(cylX(70, 26, 32), M.steel, [37, 0, HC]));
      // モータ（上・奥）、ベルトカバー（右）、端子箱
      motor(g, 700, 280, 470, HC + 470, 220);                                       // 砥石軸のモータ（フランジは右のベルトカバー側）
      rbox(g, [290, 340, HC + 340], [670, 600, HC + 362], M.paint2, 4);             // モータの台
      beltCover(g, 702, 840, { y: 0, z: HC, r: 150 }, { y: 470, z: HC + 470, r: 140 }, M.paint);       // ベルトカバー（右。砥石軸のプーリとモータのプーリ）
      // 吊り金具
      for (const x of [150, 610]) g.add(mk(new THREE.TorusGeometry(18, 5, 8, 16).rotateX(Math.PI / 2).rotateZ(Math.PI / 2), M.dark, [x, 100, HC + 312]));
      const plate = textPlane(300, 60, (c, W, H) => {
        c.fillStyle = '#23595c'; c.fillRect(0, 0, W, H); c.fillStyle = '#fff'; c.font = `bold ${H * 0.5}px 'Yu Gothic UI', Meiryo, sans-serif`;
        c.textBaseline = 'middle'; c.fillText('CG-30  CNC GRINDER', 14, H / 2);
      }, 512);
      plate.position.set(380, -91, HC + 120); plate.rotation.set(Math.PI / 2, 0, 0); g.add(plate);
      // クーラントの配管（カバーの上から後ろへ）
      rod(g, [Wc, -70, HC + 255], [Wc, -70, HC + 330], 9, M.brass);
      rod(g, [Wc, -70, HC + 330], [Wc + 80, 120, HC + 380], 9, M.brass);
      rod(g, [Wc + 80, 120, HC + 380], [300, 300, HC + 380], 9, M.brass);
    }
    // 砥石（回る）・フランジ・カバー
    const wheelSpin = new THREE.Group(); wheelSpin.position.set(0, 0, HC); wheelHead.add(wheelSpin);
    let wheelMesh = null, wheelR = SPEC.wheel.D / 2;
    function buildWheel(r) {
      if (wheelMesh) { wheelSpin.remove(wheelMesh); wheelMesh.traverse((o) => { if (o.geometry) o.geometry.dispose(); }); }
      const g = new THREE.Group();
      // 外周（研削面）と両側面（左はラベル付き）
      const rim = new THREE.CylinderGeometry(r, r, WW, 96, 1, true).rotateZ(Math.PI / 2);
      g.add(mk(rim, MW.rim, [Wc, 0, 0]));
      const side = (x, m, flip) => { const c = new THREE.CircleGeometry(r, 96).rotateY(flip ? Math.PI / 2 : -Math.PI / 2); const o = mk(c, m, [x, 0, 0]); g.add(o); };
      side(Wc - WW / 2, MW.side, false);
      side(Wc + WW / 2, MW.back, true);
      // フランジ（左右）とバランスのおもり
      g.add(mk(cylX(92, 14, 48), M.steel, [Wc - WW / 2 - 7, 0, 0]));
      g.add(mk(cylX(92, 14, 48), M.steel, [Wc + WW / 2 + 7, 0, 0]));
      g.add(mk(ringX(60, 92, 3, 48), M.ways, [Wc - WW / 2 - 17, 0, 0]));
      for (let i = 0; i < 6; i++) { const a = (i / 6) * Math.PI * 2; bolt(g, [Wc - WW / 2 - 15, Math.sin(a) * 50, Math.cos(a) * 50], 'x', 5); }
      for (const a of [0.4, 2.5, 4.4]) g.add(mk(box(12, 22, 14), M.dark, [Wc - WW / 2 - 17, Math.sin(a) * 78, Math.cos(a) * 78]));
      g.add(mk(cylX(28, 16, 24), M.bright, [Wc - WW / 2 - 22, 0, 0]));              // 軸の先のナット
      wheelMesh = g; wheelSpin.add(g);
      wheelR = r;
    }
    buildWheel(SPEC.wheel.D / 2);
    // 砥石カバー（上と後ろを覆い、手前の下側だけ開いている）
    const guard = new THREE.Group(); wheelHead.add(guard);
    function buildGuard() {
      const RG = SPEC.wheel.D / 2 + 22, x0 = Wc - WW / 2 - 34, x1 = 58;
      const a0 = (300 * Math.PI) / 180, a1 = a0 + (285 * Math.PI) / 180;
      const m = mk(guardGeo(100, RG, x0, x1, a0, a1, 64), M.guard);
      m.position.z = HC; guard.add(m);
      // 左のふた（ヒンジとつまみ）
      for (const a of [0.3, 1.2, 2.1]) bolt(guard, [x0 - 2, Math.sin(a) * (RG - 20), HC + Math.cos(a) * (RG - 20)], 'x', 6);
      guard.add(mk(cylX(12, 30, 12), M.dark, [x0 - 15, -60, HC + 150]));
      // クーラントのノズル（研削点に向けた平たい口）
      const nz = new THREE.Group(); guard.add(nz);
      nz.position.set(Wc, -RG * 0.5, HC + RG * 0.72);
      nz.rotation.x = -0.75;
      nz.add(mk(box(WW + 6, 30, 70), M.brass));
      nz.add(mk(box(WW + 14, 8, 30), M.brass, [0, -12, -40]));
    }
    buildGuard();

    // ================= 定寸装置（砥石台に固定。砥石カバーの前上の揺動ユニットから腕を振り下ろし、V ブロックをワークの上に乗せて測る 3 点式） =================
    const gauge = new THREE.Group(); scene.add(gauge);
    const GP = new THREE.Vector3(Wc, -250, HC + 262);   // 揺動の軸（砥石台の座標）
    const gBase = new THREE.Group(); wheelHead.add(gBase);
    {
      rbox(gBase, [-10, -120, HC + 300], [120, -40, HC + 330], M.paint2, 5);           // 砥石台の上から前へ出した腕木
      rbox(gBase, [-10, -270, HC + 285], [60, -100, HC + 318], M.paint2, 5);
      rbox(gBase, [Wc - 45, -292, HC + 225], [Wc + 45, -215, HC + 300], M.dark, 8);   // 揺動ユニット（油圧）
      gBase.add(mk(cylX(16, 104, 20), M.bright, [Wc, GP.y, GP.z]));                  // 揺動の軸
      rbox(gBase, [Wc - 46, -292, HC + 278], [Wc + 46, -240, HC + 290], M.orange, 3);
      rod(gBase, [Wc + 40, -230, HC + 300], [120, -90, HC + 335], 7, M.black);       // 油圧ホース
    }
    const gArm = new THREE.Group(); gauge.add(gArm);   // 腕（平行リンク風の 2 本）
    for (const dx of [-11, 11]) gArm.add(mk(new THREE.BoxGeometry(7, 1, 16), M.paint2, [dx, 0, 0]));
    const gHead = new THREE.Group(); gauge.add(gHead);   // 原点 = V の谷
    const gProbe = mk(cylZ(1.6, 1, 10), M.bright); gHead.add(gProbe);
    const gTip = mk(new THREE.SphereGeometry(2.2, 12, 8), MG.carbide); gHead.add(gTip);
    {
      // V ブロック：本体（上）に、超硬のパッドを付けた左右の V あご（下）をボルトで留めた形。谷 = 原点
      // 大きさはワーク（φ25〜φ50）に合わせる：V の面は谷から 30 ほど（φ50 で谷から 25 の所が当たる）
      const T = 18;
      const ext = (pts, depth, m, edge) => {
        const sh = new THREE.Shape(); sh.moveTo(pts[0][0], pts[0][1]); for (const q of pts.slice(1)) sh.lineTo(q[0], q[1]); sh.closePath();
        const g = new THREE.ExtrudeGeometry(sh, { depth, bevelEnabled: true, bevelThickness: 0.5, bevelSize: 0.5, bevelSegments: 2 });
        g.applyMatrix4(new THREE.Matrix4().set(0, 0, 1, -depth / 2, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1));   // 形の (u, v) → (y, z)、押し出し → x
        const o = mk(g, m); if (edge) outline(o, edge); gHead.add(o); return o;
      };
      // 本体：谷の上の台形のブロック（真ん中に測定子の通る穴）
      ext([[-19, 30], [19, 30], [19, 15], [15, 10], [2.5, 10], [2.5, 3], [-2.5, 3], [-2.5, 10], [-15, 10], [-19, 15]], T, MG.block, 0x6a7076);
      // V あご（左右）：45° の面に超硬のパッド
      for (const sgn of [1, -1]) {
        const P = [[2, -2], [2, 9.5], [22, 9.5], [25, 6.5], [25, -18], [22.5, -22.5]].map(([u, v]) => [sgn * u, v]);
        if (sgn < 0) P.reverse();
        ext(P, T - 2, MG.jaw, 0x5a6066);
        const pad = mk(new THREE.BoxGeometry(T - 5, 22, 1.4), MG.carbide);
        pad.rotation.x = sgn > 0 ? -Math.PI / 4 : -3 * Math.PI / 4;
        const d = new THREE.Vector3(0, sgn * Math.SQRT1_2, -Math.SQRT1_2), n = new THREE.Vector3(0, sgn * Math.SQRT1_2, Math.SQRT1_2);
        pad.position.copy(d.clone().multiplyScalar(18)).addScaledVector(n, 0.4);
        gHead.add(pad);
        // あごを本体に留める六角穴付きボルト（上から 2 本）
        for (const x of [-4.5, 4.5]) {
          const b = mk(cylZ(2.4, 2, 12), MG.boltHead, [x, sgn * 13, 31]); b.castShadow = false; gHead.add(b);
          const h = mk(cylZ(1.1, 2.2, 6), M.black, [x, sgn * 13, 31.2]); h.castShadow = false; gHead.add(h);
        }
      }
      gHead.add(mk(new THREE.BoxGeometry(T + 1.4, 39.2, 2.5), M.orange, [0, 0, 22]));   // オレンジの帯（本体のまわり）
      // 変位計のハウジング（ステンレスの円筒）・調整ねじ・コネクタ
      gHead.add(mk(cylZ(9, 30, 20), MG.stain, [0, 0, 45]));
      gHead.add(mk(cylZ(6.5, 5, 20), MG.knurl, [0, 0, 62]));
      gHead.add(mk(cylY(4, 14, 10), MG.stain, [0, -14, 52]));
      gHead.add(mk(cylY(3, 12, 8), M.black, [0, -26, 52]));
      rbox(gHead, [-13, -8, 64], [13, 8, 76], M.paint2, 2);   // 腕の取付け金具
      // 測定子の根元の小さなじゃばら
      for (let k = 0; k < 3; k++) gHead.add(mk(new THREE.TorusGeometry(3, 0.8, 6, 12), M.black, [0, 0, 1.5 - k * 1.4]));
    }
    const gCable = mk(new THREE.CylinderGeometry(3.5, 3.5, 1, 8), M.black); gauge.add(gCable);
    // ================= カバー・扉 =================
    const X0 = -2000, X1 = 1350, Y0 = -760, Y1 = 1620, H = 2150;
    const DOOR = { x0: -1250, x1: 450, z0: 900, z1: 1850 };
    const covers = { front: new THREE.Group(), left: new THREE.Group(), right: new THREE.Group(), back: new THREE.Group(), roof: new THREE.Group() };
    for (const g of Object.values(covers)) scene.add(g);
    const F = covers.front;
    boxAt(F, [X0, Y0, 0], [DOOR.x0, Y0 + 40, H], M.body, 0x8a949e);
    boxAt(F, [DOOR.x1, Y0, 0], [X1, Y0 + 40, H], M.body, 0x8a949e);
    boxAt(F, [DOOR.x0, Y0, 0], [DOOR.x1, Y0 + 40, DOOR.z0], M.body, 0x8a949e);
    boxAt(F, [DOOR.x0, Y0, DOOR.z1], [DOOR.x1, Y0 + 40, H], M.body, 0x8a949e);
    boxAt(F, [X0, Y0 - 10, 0], [X1, Y0, 120], M.black);
    boxAt(F, [X0, Y0 - 6, 1930], [X1, Y0, 2060], M.accent);
    {
      const plate = textPlane(1000, 100, (g, W, Hh) => {
        g.fillStyle = '#2f7d5b'; g.fillRect(0, 0, W, Hh); g.fillStyle = '#fff'; g.font = `bold ${Hh * 0.42}px 'Yu Gothic UI', Meiryo, sans-serif`;
        g.textBaseline = 'middle'; g.fillText('CNC CYLINDRICAL GRINDER   CG-30', 18, Hh / 2);
      }, 1024);
      plate.position.set(-1350, Y0 - 7, 1995); plate.rotation.set(Math.PI / 2, 0, 0); F.add(plate);
    }
    const door = new THREE.Group(); F.add(door);
    {
      const w = DOOR.x1 - DOOR.x0 + 60, cx = (DOOR.x0 + DOOR.x1) / 2, cy = Y0 - 25, zc = (DOOR.z0 + DOOR.z1) / 2;
      door.add(outline(mk(box(w, 30, DOOR.z1 - DOOR.z0 + 40), M.body, [cx, cy, zc]), 0x8a949e));
      const gl = mk(box(w - 160, 34, DOOR.z1 - DOOR.z0 - 220), M.glass, [cx, cy, zc + 30]); gl.castShadow = false; door.add(gl);
      door.add(mk(box(30, 30, 360), M.dark, [DOOR.x1 - 40, cy - 30, zc - 40]));
    }
    for (const [xa, xb, g] of [[X0, X0 + 40, covers.left], [X1 - 40, X1, covers.right]]) boxAt(g, [xa, Y0 + 40, 0], [xb, Y1, H], M.body, 0x8a949e);
    boxAt(covers.back, [X0, Y1 - 40, 0], [X1, Y1, H], M.body, 0x8a949e);
    boxAt(covers.roof, [X0, Y0, H], [X1, Y1, H + 40], M.body, 0x8a949e);
    boxAt(covers.roof, [-1000, -300, H - 6], [400, 200, H], M.light);

    // ================= 工具経路（テーブルの上、ワークの奥＝砥石の当たる面に描く） =================
    const pathG = new THREE.Group(); table.add(pathG);
    let stockMesh = null, stockInfo = null;
    function setStock(mesh, info) {
      if (stockMesh && stockMesh.parent) stockMesh.parent.remove(stockMesh);
      stockMesh = mesh; spin.add(mesh); stockInfo = info;
      tailG.position.x = info.len;
      carrier.visible = true;
    }
    function clearGroup(g) { while (g.children.length) { const c = g.children.pop(); c.traverse((o) => { if (o.geometry) o.geometry.dispose(); }); } }
    // 経路：[h, r, 0, h, r, 0 …]（線分の組）
    function setPath(rap, fed) {
      clearGroup(pathG);
      const toW = (a) => { const o = new Float32Array(a.length); for (let i = 0; i < a.length; i += 3) { o[i] = a[i]; o[i + 1] = a[i + 1]; o[i + 2] = HC + 0.6; } return o; };
      if (rap.length) {
        const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(toW(rap), 3));
        const l = new THREE.LineSegments(g, new THREE.LineDashedMaterial({ color: 0xff9f43, dashSize: 3, gapSize: 2.5, transparent: true, opacity: 0.85 }));
        l.computeLineDistances(); pathG.add(l);
      }
      if (fed.length) {
        const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(toW(fed), 3));
        pathG.add(new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color: 0x3fd0ff, transparent: true, opacity: 0.95 })));
      }
    }

    // ================= 粒（クーラント・火花） =================
    const dotTex = (inner, outer) => {
      const c = document.createElement('canvas'); c.width = c.height = 64;
      const g = c.getContext('2d'), gr = g.createRadialGradient(32, 32, 0, 32, 32, 32);
      gr.addColorStop(0, inner); gr.addColorStop(0.4, outer); gr.addColorStop(1, 'rgba(0,0,0,0)');
      g.fillStyle = gr; g.fillRect(0, 0, 64, 64);
      return new THREE.CanvasTexture(c);
    };
    function particles(max, size, tex, color, additive) {
      const P = new Float32Array(max * 3), V = new Float32Array(max * 3), L = new Float32Array(max);
      const geo = new THREE.BufferGeometry(); geo.setAttribute('position', new THREE.BufferAttribute(P, 3)); geo.setDrawRange(0, 0);
      const pts = new THREE.Points(geo, new THREE.PointsMaterial({ size, map: tex, color, transparent: true, opacity: 0.9, depthWrite: false, blending: additive ? THREE.AdditiveBlending : THREE.NormalBlending }));
      pts.frustumCulled = false; scene.add(pts);
      return { P, V, L, geo, n: 0, max, pts };
    }
    const cool = particles(2400, 8, dotTex('rgba(255,255,255,1)', 'rgba(230,245,255,0.7)'), 0xf2f8ff, false);
    const spark = particles(5000, 9, dotTex('rgba(255,255,230,1)', 'rgba(255,160,30,0.95)'), 0xffd070, true);
    const rnd = (a, b) => a + Math.random() * (b - a);
    function stepParticles(p, dt, g, floorZ, hit) {
      let j = 0;
      for (let i = 0; i < p.n; i++) {
        let life = p.L[i] - dt;
        const k = i * 3;
        p.V[k + 2] -= g * dt;
        const x = p.P[k] + p.V[k] * dt, y = p.P[k + 1] + p.V[k + 1] * dt, z = p.P[k + 2] + p.V[k + 2] * dt;
        if (z < floorZ) life = 0;
        if (life <= 0) continue;
        if (hit) hit(p, k, x, y, z);
        const kj = j * 3;
        p.P[kj] = x; p.P[kj + 1] = y; p.P[kj + 2] = z; p.V[kj] = p.V[k]; p.V[kj + 1] = p.V[k + 1]; p.V[kj + 2] = p.V[k + 2]; p.L[j] = life; j++;
      }
      p.n = j; p.geo.setDrawRange(0, j); p.geo.attributes.position.needsUpdate = true;
    }
    function clearSparks() { spark.n = 0; cool.n = 0; }

    // ================= 文字の板（操作盤の画面） =================
    function textPlane(w, h, draw, cw = 512) {
      const c = document.createElement('canvas'); c.width = cw; c.height = Math.round((cw * h) / w);
      const tex = new THREE.CanvasTexture(c); tex.colorSpace = THREE.SRGBColorSpace;
      const o = new THREE.Mesh(new THREE.PlaneGeometry(w, h), new THREE.MeshBasicMaterial({ map: tex, toneMapped: false }));
      o.userData.redraw = (...a) => { draw(c.getContext('2d'), c.width, c.height, ...a); tex.needsUpdate = true; };
      o.userData.redraw();
      return o;
    }
    function drawPendant(g, W, Hh, st) {
      st = st || {};
      g.fillStyle = '#0b1622'; g.fillRect(0, 0, W, Hh);
      g.fillStyle = st.color || '#3a4a5c'; g.fillRect(0, 0, W, 56);
      g.fillStyle = '#fff'; g.font = "bold 34px 'Yu Gothic UI', Meiryo, sans-serif"; g.textBaseline = 'middle';
      g.fillText(st.title || 'POWER ON', 16, 30);
      g.font = '26px Consolas, monospace'; g.fillStyle = '#ffe680';
      g.fillText(st.o || '', 16, 84);
      g.fillStyle = '#fff'; g.font = "22px Consolas, 'Yu Gothic UI', monospace";
      g.fillText(String(st.block || '').slice(0, 30), 120, 84);
      g.fillStyle = '#9fe0ff'; g.font = '30px Consolas, monospace';
      const f = (v) => (v >= 0 ? ' ' : '-') + Math.abs(v || 0).toFixed(3).padStart(8);
      g.fillText(`X${f(st.x)}`, 16, 140); g.fillText(`Z${f(st.z)}`, 16, 184);
      g.font = '26px Consolas, monospace';
      g.fillText(`T${String(st.t || '0000')}`, 290, 130);
      g.fillText(`S${String(st.s || 0).padStart(5)}`, 290, 168);
      g.fillText(`F${String(st.f || 0).padStart(6)}`, 290, 206);
      if (st.gauge) { g.fillStyle = '#ffb347'; g.fillText(st.gauge, 16, 228); }
      g.fillStyle = '#9aa8b6'; g.font = '20px Consolas, monospace';
      g.fillText(st.status || '', 16, Hh - 22);
    }
    const pendant = new THREE.Group(); scene.add(pendant);
    boxAt(pendant, [X1 - 40, Y0 - 120, 1800], [X1 + 160, Y0, 1860], M.gray);
    boxAt(pendant, [X1 + 80, Y0 - 200, 1600], [X1 + 140, Y0 - 120, 1860], M.gray);
    boxAt(pendant, [X1 + 20, Y0 - 270, 980], [X1 + 540, Y0 - 180, 1760], M.dark, 0x111111);
    const screen = textPlane(440, 320, drawPendant);
    screen.position.set(X1 + 280, Y0 - 272, 1540); screen.rotation.set(Math.PI / 2, 0, 0); pendant.add(screen);
    for (let i = 0; i < 18; i++) boxAt(pendant, [X1 + 60 + (i % 6) * 72, Y0 - 276, 1030 + Math.floor(i / 6) * 70], [X1 + 104 + (i % 6) * 72, Y0 - 270, 1070 + Math.floor(i / 6) * 70], i === 0 ? std(0x3ccf7a) : i === 1 ? std(0xe8b923) : M.gray);
    pendant.add(mk(new THREE.CylinderGeometry(34, 34, 30, 30), std(0xe53935), [X1 + 470, Y0 - 290, 1060]));
    const lamps = [[0x33cc55, 2310], [0xf2c200, 2380], [0xe53935, 2450]].map(([c, z]) => {
      const off = std(c, { transparent: true, opacity: 0.35 }), on = std(c, { emissive: c, emissiveIntensity: 1.3 });
      const o = mk(cylZ(35, 64), off, [X1 - 120, Y0 + 140, z]); scene.add(o); return { o, off, on };
    });
    scene.add(mk(cylZ(10, 120), M.steel, [X1 - 120, Y0 + 140, 2230]));
    // クーラントタンク（ろ過装置）
    boxAt(scene, [X1 + 200, 200, 0], [X1 + 900, 900, 700], std(0x3d6a96), 0x1e3550);
    boxAt(scene, [X1 + 300, 300, 700], [X1 + 800, 800, 900], M.gray);

    // ================= カメラ =================
    const VIEWS = {
      all: { name: tl('全体'), t: [-300, 300, 1050], p: [1500, -4600, 2700] },
      inside: { name: tl('機内'), t: [-200, 120, 1060], p: [-200, -1250, 1500] },
      wheel: { name: tl('研削点アップ'), t: [20, 40, 1050], p: [-140, -330, 1160] },
      top: { name: tl('真上から'), t: [-250, 250, 1050], p: [-250, 249, 4600] },
      dresser: { name: tl('ドレッサ'), t: [20, 120, 1050], p: [260, -330, 1250] },
      head: { name: tl('主軸台・ケレ'), t: [-560, 0, 1050], p: [-380, -480, 1250] },
    };
    function setView(name) { const v = VIEWS[name]; if (!v) return; camera.position.set(...v.p); controls.target.set(...v.t); controls.update(); }
    function resize() {
      const w = host.clientWidth, h = host.clientHeight;
      if (!w || !h) return;
      renderer.setSize(w, h, false); camera.aspect = w / h; camera.updateProjectionMatrix();
    }
    new ResizeObserver(resize).observe(host);

    // ================= 状態に合わせて動かす =================
    let workAngle = 0, wheelAngle = 0, scrKey = '';
    const hideCam = { on: true };
    /**
     * st: { pos{x,z}(機械), wheelR(見た目の半径), wheelRpm, spin(工作主軸 -1/0/1), S, cool, door(0〜1), tail(0 後退〜1 前進),
     *       gauge(0 上〜1 測定位置), grind:{h(テーブル上), r, rate(mm³/s)}|null, lamp, screen }
     */
    function update(st, dt) {
      const P = st.pos;
      const hl = SPEC.zref + P.z, tx = -hl;
      table.position.x = tx;
      bellows[0].scale.x = Math.max(1, tx - 420 - BX0 - 60); bellows[0].position.x = (BX0 + 60 + tx - 420) / 2;
      bellows[1].scale.x = Math.max(1, BX1 - 60 - (tx + 980)); bellows[1].position.x = (BX1 - 60 + tx + 980) / 2;
      const C = SPEC.C0 + P.x / 2;
      wheelHead.position.y = C;
      if (Math.abs(st.wheelR - wheelR) > 0.25) buildWheel(st.wheelR);
      // 回転（見た目は遅くする）
      if (st.wheelRpm > 1) wheelAngle += Math.min(st.wheelRpm, 2000) / 2000 * 14 * dt;
      wheelSpin.rotation.x = wheelAngle;
      if (st.spin) workAngle -= st.spin * (1 + Math.min(st.S || 0, 500) / 250) * Math.PI * 2 * dt;
      spin.rotation.x = workAngle; plateG.rotation.x = workAngle;
      tailQ.position.x = (1 - (st.tail ?? 1)) * 45;
      door.position.x = st.door * 1100;
      // 定寸装置：揺動の軸から腕を振り下ろし、V の谷がワークの真上（V の面がワークに接する高さ）に来る。測定子は谷から下へ
      {
        const g = Math.max(0, Math.min(1, st.gauge || 0)), e = g * g * (3 - 2 * g), r = st.gaugeR || 30;
        const piv = GP.clone().add(wheelHead.position);
        const apex = new THREE.Vector3(Wc, 0, HC + r * Math.SQRT2);
        const v = apex.clone().sub(piv), L = Math.hypot(v.y, v.z), thM = Math.atan2(v.z, v.y), thP = thM - 1.9;
        const th = thP + (thM - thP) * e;
        const hp = new THREE.Vector3(Wc, piv.y + L * Math.cos(th), piv.z + L * Math.sin(th));
        gHead.position.copy(hp); gHead.rotation.x = th - thM;
        // 測定子：谷から下へ、ワークの上の面まで（上げているときは少し出たまま）
        const pr = g > 0.98 ? r * (Math.SQRT2 - 1) : 10;
        gProbe.scale.z = Math.max(1, pr + 6); gProbe.position.z = -(pr - 6) / 2; gTip.position.z = -pr + 2.2;
        // 腕：軸からヘッドの上まで
        const top = hp.clone().add(new THREE.Vector3(0, 0, 70).applyAxisAngle(new THREE.Vector3(1, 0, 0), th - thM));
        const d = top.clone().sub(piv);
        gArm.position.copy(piv).add(top).multiplyScalar(0.5);
        gArm.scale.set(1, 1, 1);
        for (const c of gArm.children) c.scale.y = d.length();
        gArm.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d.clone().normalize());
        const ca = hp.clone().add(new THREE.Vector3(0, -32, 52).applyAxisAngle(new THREE.Vector3(1, 0, 0), th - thM)), cb = piv.clone().add(new THREE.Vector3(0, -30, 20)), cd = cb.clone().sub(ca);
        gCable.scale.set(1, cd.length(), 1); gCable.position.copy(ca).add(cb).multiplyScalar(0.5); gCable.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), cd.normalize());
        gauge.visible = gBase.visible = st.hasGauge !== false;
      }
      backBellows.position.y = (C + 770 + 1440) / 2; backBellows.scale.y = Math.max(1, 1440 - (C + 770));
      // クーラント：ノズルから研削点へ
      const grindPt = new THREE.Vector3(Wc, C - wheelR, HC);
      if (st.cool && st.door < 0.5) {
        const src = new THREE.Vector3(Wc, C - (wheelR + 25) * 0.55, HC + (wheelR + 25) * 0.55);
        const d = grindPt.clone().add(new THREE.Vector3(0, -10, 8)).sub(src), Lc = d.length(); d.normalize();
        for (let k = 0; k < 30 && cool.n < cool.max; k++) {
          const i = cool.n++, j = rnd(0, dt), s0 = 2400, w = rnd(-WW / 2, WW / 2);
          cool.P[i * 3] = src.x + w + d.x * s0 * j; cool.P[i * 3 + 1] = src.y + d.y * s0 * j; cool.P[i * 3 + 2] = src.z + d.z * s0 * j;
          cool.V[i * 3] = d.x * s0 + rnd(-40, 40); cool.V[i * 3 + 1] = d.y * s0 + rnd(-60, 60); cool.V[i * 3 + 2] = d.z * s0 + rnd(-60, 60);
          cool.L[i] = Lc / s0 + rnd(0, 0.45);
        }
      }
      stepParticles(cool, dt, 9800, 800, (p, k, x, y, z) => {
        // ワークに当たったら下へ流れる
        if (stockInfo && Math.hypot(y, z - HC) < 40 && p.V[k + 2] < 0 && Math.random() < 0.4) { p.V[k] = rnd(-200, 200); p.V[k + 1] = rnd(-500, -100); p.V[k + 2] = rnd(-200, 200); }
      });
      // 火花：研削点から下・手前へ（砥石の回る向き）。量は削った体積に比べる
      if (st.grind && st.grind.rate > 0) {
        const n = Math.min(160, Math.ceil(Math.sqrt(st.grind.rate) * 26 * dt * 60));
        const gx = tx + st.grind.h;
        for (let k = 0; k < n && spark.n < spark.max; k++) {
          const i = spark.n++, s0 = rnd(1500, 4500);
          spark.P[i * 3] = gx + rnd(-st.grind.w / 2, st.grind.w / 2); spark.P[i * 3 + 1] = st.grind.r; spark.P[i * 3 + 2] = HC + rnd(-3, 3);
          spark.V[i * 3] = rnd(-500, 500); spark.V[i * 3 + 1] = rnd(-900, -150); spark.V[i * 3 + 2] = -s0;
          spark.L[i] = rnd(0.08, 0.35);
        }
      }
      stepParticles(spark, dt, 3000, 790);
      lamps.forEach((l, i) => { const on = (i === 0 && st.lamp === 'run') || (i === 1 && st.lamp === 'stop') || (i === 2 && st.lamp === 'alarm'); l.o.material = on ? l.on : l.off; });
      const key = JSON.stringify(st.screen || {});
      if (key !== scrKey) { scrKey = key; screen.userData.redraw(st.screen); }
      const cp = camera.position;
      if (hideCam.on) {
        covers.front.visible = !(cp.y < Y0 && cp.z < H + 600);
        covers.left.visible = !(cp.x < X0);
        covers.right.visible = !(cp.x > X1);
        covers.back.visible = !(cp.y > Y1);
        covers.roof.visible = !(cp.z > H);
      } else for (const g of Object.values(covers)) g.visible = true;
    }
    let shadowTrim = 0;
    function trimShadows() {
      scene.traverse((o) => {
        if (!o.isMesh || !o.castShadow || !o.geometry) return;
        if (!o.geometry.boundingSphere) o.geometry.computeBoundingSphere();
        if (o.geometry.boundingSphere.radius < 45) o.castShadow = false;
      });
    }
    function render() { if (shadowTrim++ % 60 === 0) trimShadows(); controls.update(); renderer.render(scene, camera); }

    return {
      SPEC, scene, camera, controls, renderer, setStock, setPath, setView, VIEWS, update, render, resize, clearChips: clearSparks, hideCam,
      setPathVisible(v) { pathG.visible = v; }, envMap: ENV,
    };
  }

  global.Grinder3D = { create, SPEC };
})(window);
