/* 円筒研削盤のワーク（回転体。CNC 旋盤シミュレータの素材と同じ作り）
   軸方向 h（世界の X、チャック面 = 0、単位 mm）を dz ごとに区切り、各区間の 外半径 ro・内半径 ri を持つ。
   ro <= ri の区間は材料なし。半径は連続値なので、テーパや R もなめらかに出る。
   工具の形は「h ごとの境界の半径」で表す：
     外径系（外側から削る）… r >= lower(h) の部分が刃 → ro = min(ro, lower)
     内径系（中から削る）  … r <= upper(h) の部分が刃 → ri = max(ri, upper)
   メッシュは輪郭の折れ線を回転させて作る（変わったときだけ作り直す）。 */
(function (global) {
  'use strict';
  const THREE = global.THREE;
  const SEG = 96;                     // 周方向の分割

  class Stock {
    /** d = 外径、len = 長さ、h0 = 左端（チャック側）の h、bore = 内径（パイプ材）、res = dz */
    constructor(d, len, h0, bore, res, prof) {
      this.d = d; this.len = len; this.h0 = h0; this.res = res;
      this.n = Math.max(2, Math.round(len / res));
      this.dz = len / this.n;
      this.ro = new Float32Array(this.n).fill(d / 2);
      // prof(h) = その位置の外径（段付き軸の前加工の形）。h はワークの左端からの距離
      if (prof) for (let i = 0; i < this.n; i++) this.ro[i] = prof((i + 0.5) * this.dz) / 2;
      this.ri = new Float32Array(this.n).fill(Math.max(0, bore / 2));
      this.mo = new Uint8Array(this.n);   // 外側を削ったか
      this.mi = new Uint8Array(this.n);   // 内側を削ったか
      this.face = new Uint8Array(this.n); // 右の端面を削ったか（その区間が端になったとき）
      this.dirty = true;
      this.removedTotal = 0;
      this.mat = new THREE.MeshStandardMaterial({ vertexColors: true, metalness: 0.75, roughness: 0.38 });
      this.geo = new THREE.BufferGeometry();
      this.mesh = new THREE.Mesh(this.geo, this.mat);
      this.mesh.castShadow = true; this.mesh.receiveShadow = true;
      this.lastBuild = 0;
      this.update(true);
    }
    hOf(i) { return this.h0 + (i + 0.5) * this.dz; }
    idx(h) { return Math.floor((h - this.h0) / this.dz); }
    solid(i) { return i >= 0 && i < this.n && this.ro[i] > this.ri[i] + 1e-4; }
    /** 右端（自由端）の h。材料が無ければ h0 */
    rightEnd() { for (let i = this.n - 1; i >= 0; i--) if (this.solid(i)) return this.h0 + (i + 1) * this.dz; return this.h0; }
    /** h での外半径（材料が無ければ 0） */
    outerAt(h) { const i = this.idx(h); return this.solid(i) ? this.ro[i] : 0; }

    /**
     * 外径系の刃で削る。shape(h) = その h での刃の下端の半径（範囲外は null）。[ha, hb] = 刃のある範囲
     * hold = { lim: 刃の高さ（これより上に材料があればホルダが当たる） } … ホルダ衝突は戻り値 hit で返す
     * 戻り値 { vol: 削った体積 mm³, hit: ホルダが当たった h（なければ null）, through: 突っ切った区間があるか }
     */
    cutOuter(ha, hb, shape, holdLim) {
      const i0 = Math.max(0, this.idx(ha)), i1 = Math.min(this.n - 1, this.idx(hb));
      let vol = 0, hit = null, through = false;
      for (let i = i0; i <= i1; i++) {
        if (!this.solid(i)) continue;
        const h = this.hOf(i), lo = shape(h);
        if (lo === null) continue;
        const ro = this.ro[i];
        if (ro <= lo) continue;
        if (holdLim !== undefined && holdLim(h) !== null && ro > holdLim(h) + 1e-6 && hit === null) hit = h;
        let nr = Math.max(lo, 0);
        if (nr <= this.ri[i] + 1e-4) { nr = this.ri[i]; through = true; }
        vol += Math.PI * (ro * ro - nr * nr) * this.dz;
        this.ro[i] = nr; this.mo[i] = 1;
        if (i + 1 >= this.n || !this.solid(i + 1)) this.face[i] = 1;
        this.dirty = true;
      }
      // 端面：右隣が空になった区間は端面を削った扱い
      this.removedTotal += vol;
      return { vol, hit, through };
    }
    /** 内径系の刃で削る。shape(h) = その h での刃の上端の半径（範囲外は null） */
    cutInner(ha, hb, shape) {
      const i0 = Math.max(0, this.idx(ha)), i1 = Math.min(this.n - 1, this.idx(hb));
      let vol = 0, through = false;
      for (let i = i0; i <= i1; i++) {
        if (!this.solid(i)) continue;
        const h = this.hOf(i), up = shape(h);
        if (up === null) continue;
        const ri = this.ri[i];
        if (ri >= up) continue;
        let nr = up;
        if (nr >= this.ro[i] - 1e-4) { nr = this.ro[i]; through = true; }
        vol += Math.PI * (nr * nr - ri * ri) * this.dz;
        this.ri[i] = nr; this.mi[i] = 1;
        if (i + 1 >= this.n || !this.solid(i + 1)) this.face[i] = 1;
        this.dirty = true;
      }
      this.removedTotal += vol;
      return { vol, through };
    }
    /** [ha, hb] の中で、材料が r の範囲 [ra, rb] にかかっているか（衝突の判定） */
    overlap(ha, hb, ra, rb) {
      const i0 = Math.max(0, this.idx(ha)), i1 = Math.min(this.n - 1, this.idx(hb));
      for (let i = i0; i <= i1; i++) {
        if (!this.solid(i)) continue;
        if (this.ro[i] > ra + 1e-3 && this.ri[i] < rb - 1e-3) return this.hOf(i);
      }
      return null;
    }
    /** [ha, hb] の中で、材料が「半径 > rf(h)」にあるか（外径系の工具の胴・ホルダ） */
    overlapAbove(ha, hb, rf) {
      const i0 = Math.max(0, this.idx(ha)), i1 = Math.min(this.n - 1, this.idx(hb));
      for (let i = i0; i <= i1; i++) {
        if (!this.solid(i)) continue;
        const h = this.hOf(i), r = rf(h);
        if (r !== null && this.ro[i] > r + 1e-3) return h;
      }
      return null;
    }
    /** 突っ切りで切り離された部分（チャック側とつながっていない右側）を外す。外した部分の {h0, h1, prof} を返す */
    separate() {
      let i = 0;
      while (i < this.n && !this.solid(i)) i++;          // チャック側の最初の材料
      while (i < this.n && this.solid(i)) i++;           // つながっている所
      const gap = i;
      let j = gap;
      while (j < this.n && !this.solid(j)) j++;
      if (j >= this.n) return null;                      // 右側に何もない
      const k0 = j;
      const prof = [];
      for (let k = k0; k < this.n; k++) prof.push([this.ro[k], this.ri[k], this.mo[k], this.mi[k]]);
      for (let k = k0; k < this.n; k++) { this.ro[k] = 0; this.ri[k] = 0; }
      if (gap > 0) this.face[gap - 1] = 1;
      this.dirty = true;
      return { h0: this.hOf(k0) - this.dz / 2, dz: this.dz, prof };
    }
    markAll() { this.dirty = true; }

    // ---------- メッシュ ----------
    /** 輪郭（材料のつながっている区間ごとの閉じた折れ線）を作って回転させる */
    update(force) {
      if (!this.dirty) return;
      const now = performance.now();
      if (!force && now - this.lastBuild < 70) return;
      this.lastBuild = now;
      this.dirty = false;
      // 毎回新しいジオメトリを作って差し替え、古いものは捨てる（同じものを使い回して中身を入れ替えると、
      // GPU 側の状態が食い違って描かれないことがあった。捨てないと GPU のバッファがたまる）
      const g = new THREE.BufferGeometry();
      buildRevolved(g, this.loops(), SEG);
      const old = this.geo;
      this.geo = g; this.mesh.geometry = g;
      old.dispose();
    }
    /** 閉じた輪郭のリスト。各点 [h, r, machined] */
    loops() {
      const out = [];
      let i = 0;
      const n = this.n, dz = this.dz;
      while (i < n) {
        while (i < n && !this.solid(i)) i++;
        if (i >= n) break;
        const a = i;
        while (i < n && this.solid(i)) i++;
        const b = i - 1;
        const loop = [];
        const H = (k) => this.h0 + k * dz;
        const leftRaw = a === 0;
        // 左端の面（下から上）
        loop.push([H(a), this.ri[a], leftRaw ? 0 : 1]);
        // 外側（左 → 右）
        pushRun(loop, a, b, H, this.ro, this.mo);
        // 右端の面（上から下）
        loop.push([H(b + 1), this.ro[b], this.face[b] || b < n - 1 ? 1 : 0]);
        loop.push([H(b + 1), this.ri[b], this.face[b] || b < n - 1 ? 1 : 0, 'end']);
        // 内側（右 → 左）
        const inner = [];
        pushRun(inner, a, b, H, this.ri, this.mi);
        for (let k = inner.length - 1; k >= 0; k--) loop.push(inner[k]);
        out.push(loop);
      }
      return out;
    }
  }
  // 区間 a..b の半径の列を、角（段差）を保ちながら間引いて点にする（左 → 右）
  // 0.3mm を超える変化だけを段差（垂直の面）にし、それ以外は区間の中央を通るなめらかな線にして、ほぼ一直線の点を間引く
  // （刃先の送りで残る 0.002mm ほどの細かい凸凹を段差にすると、点が区間の数だけ増えて重くなるため）
  function pushRun(loop, a, b, H, R, Mk) {
    const pts = [[H(a), R[a], Mk[a]]];
    for (let k = a + 1; k <= b; k++) {
      const r = R[k], m = Mk[k], r0 = R[k - 1];
      if (Math.abs(r - r0) > 0.3 || m !== Mk[k - 1]) { pts.push([H(k), r0, Mk[k - 1]]); pts.push([H(k), r, m]); }
      else pts.push([(H(k) + H(k + 1)) / 2, r, m]);
    }
    pts.push([H(b + 1), R[b], Mk[b]]);
    const simp = [pts[0]];
    for (let k = 1; k < pts.length - 1; k++) {
      const p = simp[simp.length - 1], q = pts[k], s = pts[k + 1];
      if (q[0] === p[0] || q[0] === s[0] || q[2] !== p[2] || q[2] !== s[2]) { simp.push(q); continue; }
      const t = (q[0] - p[0]) / (s[0] - p[0]);
      if (Math.abs(p[1] + (s[1] - p[1]) * t - q[1]) > 0.004) simp.push(q);
    }
    simp.push(pts[pts.length - 1]);
    for (const p of simp) loop.push(p);
  }
  const C_RAW = [0.55, 0.56, 0.58], C_CUT = [0.93, 0.94, 0.96], C_IN = [0.72, 0.73, 0.75];
  // 輪郭を軸（h 方向）まわりに回して、面ごとに頂点を分けた（角がはっきり出る）メッシュにする
  function buildRevolved(geo, loops, seg) {
    let nq = 0;
    for (const L of loops) nq += L.length;
    const P = new Float32Array(nq * (seg + 1) * 2 * 3), N = new Float32Array(P.length), C = new Float32Array(P.length);
    const idx = [];
    let v = 0;
    const cosT = [], sinT = [];
    for (let s = 0; s <= seg; s++) { const t = (s / seg) * Math.PI * 2; cosT.push(Math.cos(t)); sinT.push(Math.sin(t)); }
    for (const L of loops) {
      for (let k = 0; k < L.length; k++) {
        const p = L[k], q = L[(k + 1) % L.length];
        const dh = q[0] - p[0], dr = q[1] - p[1], len = Math.hypot(dh, dr);
        if (len < 1e-6) continue;
        if (p[1] < 1e-4 && q[1] < 1e-4) continue;          // 軸の上の線
        // 外向きの法線（輪郭は 下→外側を右へ→上から下→内側を左へ の向き。進む向きの右手側が外）
        const nh = -dr / len, nr = dh / len;
        const mk = Math.abs(dh) < 1e-6 ? (p[2] || q[2]) : dh > 0 ? p[2] : q[2];
        const inner = dh < -1e-6;
        const col = mk ? (inner ? C_IN : C_CUT) : C_RAW;
        const base = v;
        for (let s = 0; s <= seg; s++) {
          for (const pt of [p, q]) {
            const o = v * 3;
            P[o] = pt[0]; P[o + 1] = pt[1] * cosT[s]; P[o + 2] = pt[1] * sinT[s];
            N[o] = nh; N[o + 1] = nr * cosT[s]; N[o + 2] = nr * sinT[s];
            C[o] = col[0]; C[o + 1] = col[1]; C[o + 2] = col[2];
            v++;
          }
        }
        for (let s = 0; s < seg; s++) {
          const a = base + s * 2, b = a + 1, c = a + 2, d = a + 3;
          idx.push(a, c, b, b, c, d);
        }
      }
    }
    geo.setAttribute('position', new THREE.BufferAttribute(P.subarray(0, v * 3), 3));
    geo.setAttribute('normal', new THREE.BufferAttribute(N.subarray(0, v * 3), 3));
    geo.setAttribute('color', new THREE.BufferAttribute(C.subarray(0, v * 3), 3));
    geo.setIndex(v > 65535 ? new THREE.Uint32BufferAttribute(idx, 1) : new THREE.Uint16BufferAttribute(idx, 1));
    geo.computeBoundingSphere();
  }
  Stock.prototype.dispose = function () { this.geo.dispose(); this.mat.dispose(); };
  Stock.buildRevolved = buildRevolved;

  global.Stock = Stock;
})(window);
