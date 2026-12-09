/* ===== СӨЖ №3, 15-нұсқа: APF, VFH, Bug2 — симуляция ядросы (DOM-сыз) ===== */
const NAV = (() => {
  const TAU = Math.PI * 2, D2R = Math.PI / 180;
  const wrap = a => { a = (a + Math.PI) % TAU; if (a < 0) a += TAU; return a - Math.PI; };
  const clamp = (v, a, b) => v < a ? a : v > b ? b : v;
  const hyp = Math.hypot;

  function rng(seed) { // mulberry32
    let s = seed >>> 0;
    const u = () => { s = (s + 0x6D2B79F5) >>> 0; let t = s; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
    u.gauss = () => { let a = 0; while (a === 0) a = u(); return Math.sqrt(-2 * Math.log(a)) * Math.cos(TAU * u()); };
    return u;
  }

  /* ---------- Робот: 4WD, skid-steer, ESP32 + L298N + 2×HC-SR04 (бүйірде) + VL53L0X лазер SG90 радарда ---------- */
  const ROBOT = {
    R: 0.17,          // қоршаушы шеңбер радиусы, м (шасси 0.26 × 0.20 м)
    r: 0.0325,        // дөңгелек радиусы, м
    b: 0.17,          // сол/оң дөңгелек жұптары арасы, м
    vmax: 0.45, wmax: 2.6, amax: 0.9, alpha: 7.0,
    sonar: [-90, -45, 0, 45, 90].map(a => a * D2R),   // алгоритмдер көретін 5 «виртуал» бағыт
    side: [-90, 90].map(a => a * D2R),                // бекітілген HC-SR04 датчиктері (артқы датчик жоқ)
    radar: [-60, -45, -30, -15, 0, 15, 30, 45, 60].map(a => a * D2R),   // SG90 радар бағыттары
    slot: 0.04,       // HC-SR04 бір өлшеу уақыты, с: кезек оң → сол
    radStep: 0.075,   // радардың бір бағыты, с: серво бұрылуы 30 мс + VL53L0X өлшеуі 33 мс + күту
    tof: { range: 1.8, cone: 2.5 * D2R, rmin: 0.03 },   // VL53L0X: ұзақ режим ~1,8 м, тар сәуле
    stale: 1.5,       // радар секторы осыдан ескі болса — есепке алынбайды, с
    sonarOff: 0.11,   // сенсор центрден қашықтығы
    zones: [0.15, 0.35, 0.60],   // қорғау аймақтары роботтың шетінен: 1 — қауіп, 2 — сақтық, 3 — байқау
    clear: 0.15,      // кедергіні айналып өткенде шетінен қосымша саңылау, м
    range: 4.0, rmin: 0.02, cone: 15 * D2R
  };
  const W = 10, H = 7;

  /* ---------- Орталар ---------- */
  const rect = (x0, y0, x1, y1) => ({ t: 'r', x0, y0, x1, y1 });
  const circ = (x, y, r) => ({ t: 'c', x, y, r });
  const border = [rect(0, 0, W, 0.1), rect(0, H - 0.1, W, H), rect(0, 0, 0.1, H), rect(W - 0.1, 0, W, H)];

  function orchard() {
    const o = [];
    const rows = [1.6, 3.0, 4.4, 5.8];
    rows.forEach((y, ri) => {
      for (let i = 0; i < 6; i++) {
        if ((ri === 1 && i === 3) || (ri === 2 && i === 1) || (ri === 3 && i === 5)) continue; // бос орындар
        const x = 2.0 + i * 1.2 + (ri % 2) * 0.45;
        o.push(circ(x, y + ((i * 7 + ri * 3) % 5 - 2) * 0.04, 0.15 + ((i + ri) % 3) * 0.025));
      }
    });
    o.push(rect(4.6, 6.35, 5.8, 6.9)); // сарай
    o.push(rect(8.9, 2.2, 9.5, 2.8)); // жәшік
    return o;
  }

  const MAPS = {
    S1: {
      name: 'Өндірістік қойма', short: 'Қойма',
      desc: 'Сөрелер, өткелдер, статикалық жүк қораптары',
      start: { x: 0.8, y: 0.8, th: 0.3 }, goal: { x: 9.2, y: 6.2 },
      obs: [rect(2.0, 1.6, 5.5, 2.0), rect(4.5, 3.3, 8.4, 3.7), rect(1.5, 4.9, 5.5, 5.3),
            rect(7.6, 4.9, 8.0, 6.0), rect(8.4, 1.0, 9.1, 1.6), rect(0.5, 3.9, 1.1, 4.4), rect(6.3, 0.1, 6.9, 0.7)],
      movers: [
        { r: 0.22, a: { x: 2.5, y: 2.65 }, b: { x: 8.0, y: 2.65 }, v: 0.35 },
        { r: 0.22, a: { x: 6.6, y: 4.1 }, b: { x: 6.6, y: 6.5 }, v: 0.3 },
        { r: 0.2, a: { x: 1.6, y: 4.1 }, b: { x: 5.0, y: 4.1 }, v: 0.28 }
      ]
    },
    S2: {
      name: 'Ауыл шаруашылығы: бақ', short: 'Бақ',
      desc: 'Ағаш қатарлары, ашық кеңістік, құрылымдалмаған орта',
      start: { x: 0.7, y: 0.7, th: 0.5 }, goal: { x: 9.2, y: 6.2 },
      obs: orchard(),
      movers: [
        { r: 0.24, a: { x: 1.4, y: 2.3 }, b: { x: 8.8, y: 2.3 }, v: 0.4 },
        { r: 0.24, a: { x: 8.8, y: 3.7 }, b: { x: 1.4, y: 3.7 }, v: 0.35 },
        { r: 0.22, a: { x: 4.0, y: 5.1 }, b: { x: 9.0, y: 5.1 }, v: 0.3 }
      ]
    },
    S3: {
      name: 'U-тұзақ және тар өткел', short: 'Тар өткел',
      desc: 'Мақсатқа қараған U-тұзақ, 1,0 м өткел, күрделі қозғалыс',
      start: { x: 1.0, y: 3.5, th: 0 }, goal: { x: 9.0, y: 3.5 },
      obs: [rect(5.0, 2.4, 5.25, 4.6), rect(3.6, 4.35, 5.25, 4.6), rect(3.6, 2.4, 5.25, 2.65),
            rect(6.9, 0.1, 7.2, 3.0), rect(6.9, 4.0, 7.2, 6.9), rect(1.8, 0.6, 2.8, 1.1), rect(1.6, 5.9, 2.8, 6.4)],
      movers: [
        { r: 0.22, a: { x: 6.1, y: 0.8 }, b: { x: 6.1, y: 6.2 }, v: 0.4 },
        { r: 0.2, a: { x: 8.1, y: 1.2 }, b: { x: 8.1, y: 5.8 }, v: 0.3 },
        { r: 0.2, a: { x: 2.4, y: 2.0 }, b: { x: 2.4, y: 5.0 }, v: 0.25 }
      ]
    }
  };

  /* ---------- Геометрия ---------- */
  function rayRect(ox, oy, dx, dy, o) {
    let tmin = 0, tmax = 1e9;
    if (Math.abs(dx) < 1e-12) { if (ox < o.x0 || ox > o.x1) return Infinity; }
    else { let t1 = (o.x0 - ox) / dx, t2 = (o.x1 - ox) / dx; if (t1 > t2) [t1, t2] = [t2, t1]; tmin = Math.max(tmin, t1); tmax = Math.min(tmax, t2); }
    if (Math.abs(dy) < 1e-12) { if (oy < o.y0 || oy > o.y1) return Infinity; }
    else { let t1 = (o.y0 - oy) / dy, t2 = (o.y1 - oy) / dy; if (t1 > t2) [t1, t2] = [t2, t1]; tmin = Math.max(tmin, t1); tmax = Math.min(tmax, t2); }
    return tmax >= tmin ? tmin : Infinity;
  }
  function rayCirc(ox, oy, dx, dy, c) {
    const fx = ox - c.x, fy = oy - c.y, b = fx * dx + fy * dy, cc = fx * fx + fy * fy - c.r * c.r;
    const disc = b * b - cc; if (disc < 0) return Infinity;
    const s = Math.sqrt(disc), t = -b - s; if (t >= 0) return t; return -b + s >= 0 ? 0 : Infinity;
  }
  function distRect(x, y, o) { const dx = Math.max(o.x0 - x, 0, x - o.x1), dy = Math.max(o.y0 - y, 0, y - o.y1); return hyp(dx, dy); }
  const distObs = (x, y, o) => o.t === 'r' ? distRect(x, y, o) : hyp(x - o.x, y - o.y) - o.r;

  /* ---------- Эталондық тор карта (IoU үшін) ---------- */
  const REF = {};
  function refGrid(key, obs, gs, gw, gh) {
    if (REF[key]) return REF[key];
    const g = new Uint8Array(gw * gh);
    for (let cy = 0; cy < gh; cy++) for (let cx = 0; cx < gw; cx++) {
      const x = (cx + 0.5) * gs, y = (cy + 0.5) * gs;
      for (const o of obs) if (distObs(x, y, o) <= gs * 0.5) { g[cy * gw + cx] = 1; break; }
    }
    return (REF[key] = g);
  }

  /* ---------- Симуляция ---------- */
  const DEFAULTS = {
    apf: { katt: 1.0, krep: 0.15, d0: 0.4, escape: false },
    vfh: { tau: 3.0, win: 1.4, smax: 16, safety: 0.08 },
    bug: { dw: 0.25, dhit: 0.4, tangent: true },   // tangent: TangentBug (Kamon, Rimon, Rivlin, 1998) — жақсартылған нұсқа
    common: { vmax: 0.4, noise: 0.015, moverSpeed: 1.0 }
  };

  class Sim {
    constructor(cfg) {
      this.cfg = cfg;
      const m = MAPS[cfg.map];
      this.map = m;
      this.dt = 0.05; this.t = 0; this.tmax = cfg.explore ? cfg.explore : (cfg.tmax || 150);
      this.ex = cfg.explore ? { g: null, t0: -1e9, spin: -1, n: 0, last: [] } : null;
      this.rand = rng(cfg.seed || 1);
      this.p = Object.assign({}, DEFAULTS[cfg.algo], (cfg.params || {})[cfg.algo]);
      this.c = Object.assign({}, DEFAULTS.common, (cfg.params || {}).common);
      this.goal = Object.assign({}, cfg.goal || m.goal);
      const s = cfg.start || m.start;
      this.rb = { x: s.x, y: s.y, th: s.th ?? Math.atan2(this.goal.y - s.y, this.goal.x - s.x), v: 0, w: 0, wl: 0, wr: 0 };
      this.static = border.concat(m.obs);
      this.movers = cfg.dynamic ? m.movers.map((mv, i) => {
        const len = hyp(mv.b.x - mv.a.x, mv.b.y - mv.a.y);
        return { t: 'c', r: mv.r, a: mv.a, b: mv.b, len, v: mv.v * this.c.moverSpeed, s: this.rand() * len * 2, x: 0, y: 0 };
      }) : [];
      this.updMovers(0);
      this.read = new Array(5).fill(ROBOT.range);
      // физикалық өлшеулер: оң, сол, артқы; радар секторлары
      this.side = [ROBOT.range, ROBOT.range]; this.rear = ROBOT.range; this.rclk = 0;   // rear — артқы датчик жоқ, әрқашан «бос»
      this.radD = new Array(9).fill(ROBOT.range); this.radT = new Array(9).fill(-1e9); this.radI = 4; this.radLast = 4; this.radDir = 1; this.slotI = 0; this.sclk = 0;
      this.prevRad = new Array(9).fill(-1); this.radP = new Array(9).fill(null); this.prevPhys = [-1, -1, -1]; this.pend = [];
      this.safe = { side: 0, until: -1, back: -1 };
      this.objs = []; this.objN = 0; this.objT = -1; this.zone = 0; this.sub = null; this.byp = null;
      this.trail = [[this.rb.x, this.rb.y]];
      this.events = [];
      this.M = { L: 0, T: 0, tp: 0, tpMax: 0, steps: 0, dmin: Infinity, Nc: 0, eg: 0, E: 0, smooth: 0 };
      this.colliding = false; this.done = false; this.success = false; this.reason = '';
      this.hist = []; // уақыттық қатар мониторинг үшін
      this.win = []; // тұрып қалуды анықтау
      this.viz = {};
      this.bestDg = Infinity; this.bestT = 0;
      this.Ldirect = hyp(this.goal.x - this.rb.x, this.goal.y - this.rb.y);
      this.algoInit();
      this.sense(true);
    }
    log(k, a = {}, kind = 'info') { this.events.push({ t: this.t, k, a, kind }); }

    obstacles() { return this.movers.length ? this.static.concat(this.movers) : this.static; }
    updMovers(dt) {
      for (const m of this.movers) {
        m.s = (m.s + m.v * dt) % (2 * m.len);
        const u = m.s <= m.len ? m.s / m.len : 2 - m.s / m.len;
        m.x = m.a.x + (m.b.x - m.a.x) * u; m.y = m.a.y + (m.b.y - m.a.y) * u;
      }
    }
    clearance(x, y) { let d = Infinity; for (const o of this.obstacles()) d = Math.min(d, distObs(x, y, o)); return d - ROBOT.R; }
    cast(ox, oy, a) {
      const dx = Math.cos(a), dy = Math.sin(a); let best = Infinity;
      for (const o of this.obstacles()) { const t = o.t === 'r' ? rayRect(ox, oy, dx, dy, o) : rayCirc(ox, oy, dx, dy, o); if (t < best) best = t; }
      return best;
    }
    sensorPose(i) {
      const a = this.rb.th + ROBOT.sonar[i];
      return { x: this.rb.x + ROBOT.sonarOff * Math.cos(a), y: this.rb.y + ROBOT.sonarOff * Math.sin(a), a };
    }
    beamPose(rel) {
      const a = this.rb.th + rel;
      return { x: this.rb.x + ROBOT.sonarOff * Math.cos(a), y: this.rb.y + ROBOT.sonarOff * Math.sin(a), a };
    }
    measure(rel) { // HC-SR04: конус ішіндегі ең жақын шағылу + шу
      const s = this.beamPose(rel); let d = Infinity;
      for (const k of [-1, -0.5, 0, 0.5, 1]) d = Math.min(d, this.cast(s.x, s.y, s.a + k * ROBOT.cone));
      if (d > ROBOT.range) d = ROBOT.range;
      else d = clamp(d + this.rand.gauss() * this.c.noise * (1 + d), ROBOT.rmin, ROBOT.range);
      // картаға жазу: робот тез бұрылмаса ғана; кедергі — сол бағытта екі рет қатар бірдей өлшенсе (прошивкадағыдай)
      return { s, d };
    }
    measureTof(rel) { // VL53L0X: тар сәуле, шу ~2 %; 1,8 м-ден алыс — шағылу жоқ
      const s = this.beamPose(rel), T = ROBOT.tof; let d = Infinity;
      for (const k of [-1, 0, 1]) d = Math.min(d, this.cast(s.x, s.y, s.a + k * T.cone));
      if (d > T.range) return { s, d: ROBOT.range, none: true };
      return { s, d: clamp(d + this.rand.gauss() * (0.004 + 0.02 * d), T.rmin, T.range) };
    }
    radarAng() { return ROBOT.radar[this.radI]; }
    slotRun() { // прошивкадағы кезек: HC-SR04 оң → сол (кедергі — сол бағытта екі рет қатар бірдей өлшенсе)
      const g = this.slotI, calm = Math.abs(this.rb.w) < 60 * D2R;
      const mi = this.measure(ROBOT.side[g]), prev = this.prevPhys[g];
      const hit = mi.d < ROBOT.range - 0.05 && prev > 0 && prev < ROBOT.range && Math.abs(mi.d - prev) < 0.10;
      if (calm) this.pend.push({ x: mi.s.x, y: mi.s.y, a: mi.s.a, d: mi.d, hit });
      this.prevPhys[g] = mi.d; this.side[g] = mi.d;
      this.slotI = (this.slotI + 1) % 2;
      this.virtual();
    }
    radarRun() { // VL53L0X радар: бір бағытта бір өлшеу (лазер дәл — бірден картаға), сосын серво 15° бұрылады
      const k = this.radI, mk = this.measureTof(ROBOT.radar[k]), calm = Math.abs(this.rb.w) < 60 * D2R; this.radLast = k;
      if (calm) this.pend.push({ x: mk.s.x, y: mk.s.y, a: mk.s.a, d: mk.none ? ROBOT.tof.range : mk.d, hit: !mk.none });
      this.radD[k] = mk.d; this.radT[k] = this.t;
      this.radP[k] = mk.none ? null : { x: mk.s.x + mk.d * Math.cos(mk.s.a), y: mk.s.y + mk.d * Math.sin(mk.s.a) };
      this.radI += this.radDir; if (this.radI >= 8 || this.radI <= 0) this.radDir = -this.radDir;
      this.virtual();
    }
    virtual() { // радар секторлары → −45°, 0°, +45° виртуал датчиктер (прошивкадағы zoneMin)
      // Радар нүктелері әлемдік координатта сақталады да, роботтың ағымдағы орнына қайта есептеледі:
      // робот бұрылса немесе жылжыса, ескі өлшеу басқа бағытқа «көшеді» — бағыт қатесі болмайды
      const r = this.rb, cone = 7.5;
      const z = (a0, a1) => {
        let m = ROBOT.range;
        for (let k = 0; k < 9; k++) {
          const P = this.radP[k]; if (!P || this.t - this.radT[k] > ROBOT.stale) continue;
          const dx = P.x - r.x, dy = P.y - r.y, rel = wrap(Math.atan2(dy, dx) - r.th) / D2R;
          if (rel >= a0 - cone && rel <= a1 + cone) m = Math.min(m, Math.max(ROBOT.rmin, hyp(dx, dy) - ROBOT.sonarOff));
        }
        return m;
      };
      this.read[0] = this.side[0]; this.read[4] = this.side[1];
      this.read[1] = z(-60, -30); this.read[2] = z(-15, 15); this.read[3] = z(30, 60);
    }
    sense(init) {
      if (init) { for (let k = 0; k < 20; k++) { this.slotRun(); this.radarRun(); } this.pend = []; return; }   // іске қосылғанда толық сканер (робот тұрып тұр)
      this.sclk += this.dt; this.rclk += this.dt;
      while (this.sclk >= ROBOT.slot - 1e-9) { this.sclk -= ROBOT.slot; this.slotRun(); }
      while (this.rclk >= ROBOT.radStep - 1e-9) { this.rclk -= ROBOT.radStep; this.radarRun(); }
    }
    hitPoint(i) { const s = this.sensorPose(i), d = this.read[i]; return { x: s.x + d * Math.cos(s.a), y: s.y + d * Math.sin(s.a), d }; }

    /* ===== Алгоритмдер ===== */
    algoInit() {
      const a = this.cfg.algo;
      // барлық әдіске ортақ: HIMM сенімділік торы (сенсорлық жергілікті карта), ұяшық 0,1 м
      this.gs = 0.1; this.gw = Math.round(W / this.gs); this.gh = Math.round(H / this.gs);
      this.grid = new Uint8Array(this.gw * this.gh); this.seen = new Uint8Array(this.gw * this.gh); this.prevK = null;
      this.ref = refGrid(this.cfg.map, this.static, this.gs, this.gw, this.gh);
      if (a === 'bug') {
        this.bs = { mode: 'GOAL', m0: { x: this.rb.x, y: this.rb.y }, hit: null, dHit: 0, travelled: 0, retries: 0, hits: [], leaves: [], lostT: 0, hMin: Infinity, hT: 0 };
      }
      if (a === 'apf') this.esc = { until: -1, sign: 1, n: 0 };
    }

    ctrlAPF() {
      const r = this.rb, p = this.p, g = this.goal;
      const dx = g.x - r.x, dy = g.y - r.y, dg = hyp(dx, dy);
      const sat = Math.min(dg, 1.5);
      const Fa = { x: p.katt * sat * dx / (dg || 1), y: p.katt * sat * dy / (dg || 1) };
      // Тебілу күші: HIMM торындағы кедергі ұяшықтарынан (d0 радиусы ішінде), Хатиб формуласы
      const Fr = { x: 0, y: 0 }; const reps = [];
      // Ge & Cui (2000) түзетуі (GNRON): тебілу ρ̂_g^n көбейткішімен әлсірейді, ал екінші құраушы роботты мақсатқа тартады.
      // ρ̂_g = min(d_g / R_g, 1), R_g = 1 м: мақсаттан алыста тебілу өзгермейді, ал мақсатқа жақын кедергі оны «бітемейді».
      const RG = 1.0, NG = 2, rg = Math.min(dg / RG, 1), fg = Math.pow(rg, NG), fg2 = dg < RG ? NG / 2 * Math.pow(rg, NG - 1) / RG : 0;
      const gux = dx / (dg || 1), guy = dy / (dg || 1);
      const D0 = this.sitD0 ?? p.d0;   // тар өткелде әсер радиусы кішірейеді (жағдайға бейімделу)
      const gs = this.gs, gw = this.gw, G = this.grid, rad = D0 + ROBOT.R;
      const cx0 = Math.max(0, Math.floor((r.x - rad) / gs)), cx1 = Math.min(gw - 1, Math.floor((r.x + rad) / gs));
      const cy0 = Math.max(0, Math.floor((r.y - rad) / gs)), cy1 = Math.min(this.gh - 1, Math.floor((r.y + rad) / gs));
      for (let cy = cy0; cy <= cy1; cy++) for (let cx = cx0; cx <= cx1; cx++) {
        const c = G[cy * gw + cx]; if (c < 3) continue;
        const ox = (cx + 0.5) * gs, oy = (cy + 0.5) * gs, dc = hyp(r.x - ox, r.y - oy);
        const d = Math.max(dc - ROBOT.R, 0.04); if (d >= D0) continue;
        const q = p.krep * (c / 15) * gs, mag = q * (1 / d - 1 / D0) / (d * d) * fg, mag2 = q * Math.pow(1 / d - 1 / D0, 2) * fg2;
        const fx = mag * (r.x - ox) / dc + mag2 * gux, fy = mag * (r.y - oy) / dc + mag2 * guy;
        Fr.x += fx; Fr.y += fy; reps.push({ x: ox, y: oy, fx, fy });
      }
      let F = { x: Fa.x + Fr.x, y: Fa.y + Fr.y };
      if (this.Ff) { F = { x: 0.7 * this.Ff.x + 0.3 * F.x, y: 0.7 * this.Ff.y + 0.3 * F.y }; } // тербелісті азайту (төмен жиілікті сүзгі)
      this.Ff = F;
      // жергілікті минимум белгісі: соңғы 4 с ішінде орын ауыстыру аз
      const wn = this.win, old = wn.length > 80 ? wn[wn.length - 80] : null;
      const trapped = old && hyp(r.x - old[0], r.y - old[1]) < 0.3 && dg > 0.3;
      if (trapped && !this.lmFlag) { this.lmFlag = true; this.log('apf_lm', {}, 'warn'); }
      if (!trapped && this.lmFlag && (!old || hyp(r.x - old[0], r.y - old[1]) > 0.6)) this.lmFlag = false;
      // Жақсартылған APF: тұзақта кедергі шекарасы бойымен тангенстік қозғалыс (APF + wall following)
      const E = this.esc, frm = hyp(Fr.x, Fr.y);
      if ((p.escape || this.sit === 'trap') && trapped && !E.on) {   // U-тұзақ анықталса — қашу режимі әрқашан
        E.on = true; E.dTrap = dg; E.t0 = this.t; E.n++;
        E.sign = (Fr.x * dy - Fr.y * dx) >= 0 ? 1 : -1;
        this.log('apf_esc', { n: E.n }, 'info');
      }
      if (E.on) {
        const nx = frm > 1e-3 ? Fr.x / frm : -dx / dg, ny = frm > 1e-3 ? Fr.y / frm : -dy / dg;
        const k = clamp((frm - 0.5) * 1.5, -0.7, 0.7);
        F = { x: E.sign * -ny + nx * k, y: E.sign * nx + ny * k };
        const free = (Fa.x * nx + Fa.y * ny) > -0.1 * hyp(Fa.x, Fa.y);
        if ((dg < E.dTrap - 0.5 && free) || this.t - E.t0 > 40) { E.on = false; this.Ff = null; this.log('apf_esc_end', {}, 'ok'); }
      }
      const psi = Math.atan2(F.y, F.x), e = wrap(psi - r.th), Fm = hyp(F.x, F.y);
      const front = Math.min(this.read[1], this.read[2], this.read[3]);
      let v = this.c.vmax * Math.max(0, Math.cos(e)) * clamp(Fm / 0.8, 0.2, 1) * clamp((front - 0.1) / 0.5, 0, 1);
      if (Math.abs(e) > 1.2) v = 0;
      // кері бағыттағы күш: бұрылу бағытын сақтау (гистерезис), әйтпесе ±180° маңында тербеледі
      let w;
      if (Math.abs(e) > 2.3) { if (!this.turnSign) this.turnSign = e >= 0 ? 1 : -1; w = 1.6 * this.turnSign; }
      else { this.turnSign = 0; w = 3.0 * e; }
      this.viz = { Fa, Fr, F, reps, trapped: !!trapped, escape: this.esc.on };
      return { v, w, note: { k: 'n_apf', a: { F: Fm, psi: psi / D2R } } };
    }

    himm() {
      const gs = this.gs, gw = this.gw, gh = this.gh, G = this.grid;
      // HIMM: сәуле бойымен −1, шағылу ұяшығы +3 (тек екі рет расталған өлшеу)
      for (const b of this.pend) {
        const ca = Math.cos(b.a), sa = Math.sin(b.a), d = b.d;
        const lim = Math.min(b.hit ? d : Math.max(0, d - 0.15), 2.5);
        for (let t = 0.05; t < lim - 0.06; t += gs * 0.9) {
          const cx = Math.floor((b.x + t * ca) / gs), cy = Math.floor((b.y + t * sa) / gs);
          if (cx < 0 || cy < 0 || cx >= gw || cy >= gh) break;
          const k = cy * gw + cx; if (G[k] > 0) G[k]--; this.seen[k] = 1;
        }
        if (b.hit && d < 2.5) {
          const cx = Math.floor((b.x + d * ca) / gs), cy = Math.floor((b.y + d * sa) / gs);
          if (cx >= 0 && cy >= 0 && cx < gw && cy < gh) { const k = cy * gw + cx; G[k] = Math.min(15, G[k] + 3); this.seen[k] = 1; }
        }
      }
      this.pend = [];
    }

    // Датчик нүктелері робот жүйесінде: x — алға, y — солға (радар нүктелері + бүйір)
    localPts() {
      const r = this.rb, c = Math.cos(r.th), sn = Math.sin(r.th), out = [];
      const add = (wx, wy) => { const dx = wx - r.x, dy = wy - r.y; out.push({ x: dx * c + dy * sn, y: -dx * sn + dy * c }); };
      for (let k = 0; k < 9; k++) { const P = this.radP[k]; if (P && this.t - this.radT[k] <= ROBOT.stale) add(P.x, P.y); }
      const own = (rel, d) => { if (d < ROBOT.range - 0.05) { const o = ROBOT.sonarOff + d; out.push({ x: o * Math.cos(rel), y: o * Math.sin(rel) }); } };
      own(ROBOT.side[0], this.side[0]); own(ROBOT.side[1], this.side[1]);
      return out;
    }
    /* ---------- 3 қорғау аймағы: роботтың шетінен ең жақын нүктеге дейін ---------- */
    zoneOf() {
      let m = Infinity;
      for (const p of this.localPts()) if (p.x > -0.05 || this.rb.v < 0) m = Math.min(m, Math.hypot(p.x, p.y) - ROBOT.R);
      this.zoneD = m;
      return m < ROBOT.zones[0] ? 1 : m < ROBOT.zones[1] ? 2 : m < ROBOT.zones[2] ? 3 : 0;
    }
    /* ---------- Кедергілерді анықтау: картадағы ұяшықтарды объектілерге біріктіру (0,2 м радиуста) ---------- */
    detectObjects() {
      const r = this.rb, gs = this.gs, gw = this.gw, gh = this.gh, G = this.grid, RAD = 25;
      const cx0 = Math.max(0, Math.floor(r.x / gs) - RAD), cx1 = Math.min(gw - 1, Math.floor(r.x / gs) + RAD);
      const cy0 = Math.max(0, Math.floor(r.y / gs) - RAD), cy1 = Math.min(gh - 1, Math.floor(r.y / gs) + RAD);
      const lab = new Map(), out = [];
      for (let cy = cy0; cy <= cy1; cy++) for (let cx = cx0; cx <= cx1; cx++) {
        const k0 = cy * gw + cx; if (G[k0] < 3 || lab.has(k0)) continue;
        const cells = [], st = [k0]; lab.set(k0, 1);
        while (st.length) {
          const k = st.pop(), x = k % gw, y = (k / gw) | 0; cells.push([x, y]);
          for (let dy = -2; dy <= 2; dy++) for (let dx = -2; dx <= 2; dx++) {   // 0,2 м-ден жақын бөліктер — бір кедергі (робот ол саңылаудан өтпейді)
            const nx = x + dx, ny = y + dy; if (nx < cx0 || ny < cy0 || nx > cx1 || ny > cy1) continue;
            const nk = ny * gw + nx; if (G[nk] >= 3 && !lab.has(nk)) { lab.set(nk, 1); st.push(nk); }
          }
        }
        if (cells.length < 3) continue;                               // жалғыз ұяшық — шу, кедергі деп санамаймыз
        let sx = 0, sy = 0, dmin = Infinity;
        for (const [x, y] of cells) { const wx = (x + 0.5) * gs, wy = (y + 0.5) * gs; sx += wx; sy += wy; dmin = Math.min(dmin, hyp(wx - r.x, wy - r.y)); }
        const mx = sx / cells.length, my = sy / cells.length, ux = (mx - r.x) / (hyp(mx - r.x, my - r.y) || 1), uy = (my - r.y) / (hyp(mx - r.x, my - r.y) || 1);
        let a0 = Infinity, a1 = -Infinity, b0 = Infinity, b1 = -Infinity;   // ені (роботқа көлденең) және ұзындығы (бойлай)
        for (const [x, y] of cells) { const wx = (x + 0.5) * gs - mx, wy = (y + 0.5) * gs - my, a = -wx * uy + wy * ux, b = wx * ux + wy * uy; a0 = Math.min(a0, a); a1 = Math.max(a1, a); b0 = Math.min(b0, b); b1 = Math.max(b1, b); }
        // нақты пішіні: бас осьтер әдісі (PCA) — ұзындығы бас ось бойымен, ені оған перпендикуляр
        let cxx = 0, cyy = 0, cxy = 0;
        for (const [x, y] of cells) { const dx = (x + 0.5) * gs - mx, dy = (y + 0.5) * gs - my; cxx += dx * dx; cyy += dy * dy; cxy += dx * dy; }
        const pa = 0.5 * Math.atan2(2 * cxy, cxx - cyy), pc = Math.cos(pa), ps = Math.sin(pa);
        let l0 = Infinity, l1 = -Infinity, q0 = Infinity, q1 = -Infinity;
        for (const [x, y] of cells) { const dx = (x + 0.5) * gs - mx, dy = (y + 0.5) * gs - my, l = dx * pc + dy * ps, q = -dx * ps + dy * pc; l0 = Math.min(l0, l); l1 = Math.max(l1, l); q0 = Math.min(q0, q); q1 = Math.max(q1, q); }
        out.push({ x: mx + (l0 + l1) / 2 * pc - (q0 + q1) / 2 * ps, y: my + (l0 + l1) / 2 * ps + (q0 + q1) / 2 * pc, ang: pa,
          len: l1 - l0 + gs, wid: q1 - q0 + gs, w: a1 - a0 + gs, h: b1 - b0 + gs, d: Math.max(0, dmin - ROBOT.R - gs / 2), n: cells.length, cells });
      }
      // есте сақтау: бұрын көрген кедергінің нөмірін сақтау (центрі 0,35 м ішінде болса — сол кедергі)
      for (const o of out) {
        const prev = this.objs.find(q => !q.used && hyp(q.x - o.x, q.y - o.y) < 0.35);
        if (prev) { prev.used = true; o.id = prev.id; o.side = prev.side; } else { o.id = ++this.objN; this.log('obj_new', { i: o.id, w: o.wid, h: o.len }, 'info'); }
      }
      this.objs = out;
    }
    /* ---------- Жағдайды тану: кедергіні қалай көретініне қарай (кіші, қабырға, тар өткел, тұзақ, қозғалатын) ---------- */
    situation() {
      const r = this.rb, H = this.objHist || (this.objHist = new Map()), ahead = [];
      let sit = 'free', gap = null;
      for (const o of this.objs) {
        const pv = H.get(o.id); let sp = 0;
        if (pv && this.t > pv.t) { sp = hyp(o.x - pv.x, o.y - pv.y) / (this.t - pv.t); o.sp = 0.6 * (pv.sp || 0) + 0.4 * sp; } else o.sp = 0;
        H.set(o.id, { x: o.x, y: o.y, t: this.t, sp: o.sp });
        // кедергінің роботқа ең жақын нүктесі және бағыты
        let best = Infinity, bx = 0, by = 0;
        for (const [x, y] of o.cells) { const wx = (x + 0.5) * this.gs, wy = (y + 0.5) * this.gs, d = hyp(wx - r.x, wy - r.y); if (d < best) { best = d; bx = wx; by = wy; } }
        const b = wrap(Math.atan2(by - r.y, bx - r.x) - r.th);
        o.bear = b; o.near = best - ROBOT.R;
        if (o.near < 0.9 && Math.abs(b) < 1.05) ahead.push(o);
      }
      if (ahead.some(o => o.sp > 0.12 && o.n < 40)) sit = 'move';
      else {
        const occ = (a0, a1, dm) => this.localPts().some(q => { const a = Math.atan2(q.y, q.x), d = hyp(q.x, q.y) - ROBOT.R; return a >= a0 && a <= a1 && d < dm; });
        if (occ(-0.5, 0.5, 0.35) && occ(0.5, 1.75, 0.35) && occ(-1.75, -0.5, 0.35)) sit = 'trap';
        else if (ahead.length) {
          const L = ahead.filter(o => o.bear > 0), Rr = ahead.filter(o => o.bear <= 0);
          if (L.length && Rr.length) {                       // екі жақта кедергі: арасындағы саңылау
            let g = Infinity;
            for (const a of L) for (const b of Rr) for (const [x1, y1] of a.cells) for (const [x2, y2] of b.cells) g = Math.min(g, hyp(x1 - x2, y1 - y2) * this.gs - this.gs);
            gap = g; sit = g < 2 * ROBOT.R + 0.10 ? 'gapX' : g < 0.8 ? 'gap' : 'free';
          }
          if (sit === 'free') { const o = ahead.reduce((p, q) => q.near < p.near ? q : p); if (Math.abs(o.bear) < 0.6) sit = o.len > 0.8 ? 'wall' : 'small'; }
        }
      }
      if (sit !== this.sit) { if (sit !== 'free') this.log('sit_' + sit, { g: gap ?? 0 }, 'info'); this.sit = sit; }
      this.sitGap = gap;
      // әдіс параметрлерін жағдайға бейімдеу
      const c = gap != null ? (gap - 2 * ROBOT.R) / 2 : 0;
      this.sitD0 = sit === 'gap' ? Math.max(0.12, Math.min(this.p.d0 ?? 0.4, c + 0.04)) : null;
      this.sitSafety = sit === 'gap' ? Math.max(0.01, Math.min(this.p.safety ?? 0.08, c - 0.02)) : null;
    }
    /* ---------- Енін ескеріп айналып өту: жолды жапқан кедергінің шетіне аралық мақсат қою ---------- */
    bypass(g, heur) {   // heur: TangentBug эвристикасы — шет нүктесі O бойынша d(x,O) + d(O,g) ең аз жақ
      const r = this.rb, dg = hyp(g.x - r.x, g.y - r.y), ag = Math.atan2(g.y - r.y, g.x - r.x), L = Math.min(dg, 1.6), inf = ROBOT.R + ROBOT.clear;
      let best = null;
      for (const o of this.objs) {
        if (o.d > L) continue;
        let block = false, lo = Infinity, hi = -Infinity, rLo = 0, rHi = 0;
        for (const [x, y] of o.cells) {
          const wx = (x + 0.5) * this.gs, wy = (y + 0.5) * this.gs, dx = wx - r.x, dy = wy - r.y, rr = hyp(dx, dy);
          const along = dx * Math.cos(ag) + dy * Math.sin(ag), across = -dx * Math.sin(ag) + dy * Math.cos(ag);
          if (along > 0 && along < L + 0.2 && Math.abs(across) < inf) block = true;
          const phi = wrap(Math.atan2(dy, dx) - ag), del = Math.asin(Math.min(1, inf / Math.max(rr, inf)));
          if (phi + del > hi) { hi = phi + del; rHi = rr; } if (phi - del < lo) { lo = phi - del; rLo = rr; }
        }
        if (block && (!best || o.d < best.o.d)) best = { o, lo, hi, rLo, rHi };
      }
      if (!best) { this.byp = null; return null; }
      const { o, lo, hi, rLo, rHi } = best;
      let side = o.side || 0;
      const ptOf = sd => { const a = ag + (sd > 0 ? hi : lo) + sd * 0.08, d = Math.min(Math.max(sd > 0 ? rHi : rLo, 0.4) + 0.1, 1.6, dg); return { x: r.x + d * Math.cos(a), y: r.y + d * Math.sin(a), d }; };
      const hOf = q => q.d + hyp(g.x - q.x, g.y - q.y);
      const cL = heur ? hOf(ptOf(1)) : Math.abs(hi), cR = heur ? hOf(ptOf(-1)) : Math.abs(lo);
      if (!side) side = cL <= cR ? 1 : -1;
      else if ((side > 0 ? cL : cR) > (heur ? 1.15 : 1.6) * (side > 0 ? cR : cL)) side = -side;   // гистерезис: тек айқын тиімді болса ауыстыру
      o.side = side;
      const prevO = this.objs.find(q => q.id === o.id); if (prevO) prevO.side = side;
      const ang = ag + (side > 0 ? hi : lo) + side * 0.08, dist = Math.min(Math.max(side > 0 ? rHi : rLo, 0.4) + 0.1, 1.6, dg);
      this.byp = { id: o.id, side, w: o.w };
      const P = { x: r.x + dist * Math.cos(ang), y: r.y + dist * Math.sin(ang) };
      P.h = dist + hyp(g.x - P.x, g.y - P.y);
      return P;
    }
    frontClear() {   // алдыңғы «дәліздегі» (ені 2 × 0,18 м) ең жақын нүктеге дейін, датчиктен есептегенде
      let m = ROBOT.range;
      for (const p of this.localPts()) if (p.x > 0 && Math.abs(p.y) < 0.18) m = Math.min(m, p.x - ROBOT.sonarOff);
      return Math.max(0, m);
    }
    // Соқтығысудан қорғау қабаты (прошивкадағы safetyLayer). Роботтың алдындағы «дәлізге» (ені 2 × 0,18 м)
    // түскен нүктелерді ғана кедергі деп санайды, сондықтан бүйірдегі бұрыштар бекер тоқтатпайды.
    safety(u) {
      const S = this.safe, t = this.t, P = this.localPts(), HW = 0.18, FR = 0.13;
      let gap = Infinity, gapB = Infinity, lOpen = ROBOT.range, rOpen = ROBOT.range, sideL = Infinity, sideR = Infinity;
      for (const p of P) {
        if (p.x > 0 && Math.abs(p.y) < HW) gap = Math.min(gap, p.x - FR);
        if (p.x < 0 && Math.abs(p.y) < HW) gapB = Math.min(gapB, -p.x - FR);
        if (p.x > -0.05) { const d = Math.hypot(p.x, p.y); if (p.y > 0) lOpen = Math.min(lOpen, d); else rOpen = Math.min(rOpen, d); }
        if (Math.abs(p.x) < 0.16) { if (p.y > 0) sideL = Math.min(sideL, p.y); else sideR = Math.min(sideR, -p.y); }
      }
      this.safeGap = gap;
      this.zone = this.zoneOf();
      const rearBlocked = gapB < 0.06, open = lOpen >= rOpen ? 1 : -1;
      let v = u.v, w = u.w;
      if (t < S.back) { if (rearBlocked) { v = 0; w = S.side * 1.2; } else { v = -0.08; w = S.side * 0.6; } return { v, w, safe: 'back' }; }
      if (gap < 0.05) {                                   // өте жақын: кері шегіну
        S.back = t + 0.3; S.side = S.side || open;      // артқы датчик жоқ: тек қысқа (≈ 2 см) шегіну
        if (!this.lastAvoid || t - this.lastAvoid > 1.5) { this.lastAvoid = t; this.log('avoid', { d: gap }, 'warn'); }
        return { v: rearBlocked ? 0 : -0.08, w: rearBlocked ? S.side * 1.2 : 0, safe: 'back' };
      }
      const stopD = 0.12 + Math.max(0, this.rb.v) * 0.4;
      let st = '';
      if (gap < stopD) {                                  // алдыңғы дәліз бос емес: алға жүрмей, бұрылу
        if (v > 0) v = 0;
        if (!S.side || t > S.until) S.side = open;
        S.until = t + 0.8;
        if (Math.abs(w) < 0.6) w = 1.3 * S.side;
        st = 'turn';
      } else {
        if (t > S.until) S.side = 0;
        if (gap < 0.40 && v > 0) v *= clamp((gap - stopD) / (0.40 - stopD), 0.3, 1);   // жақындағанда баяулау
      }
      if (sideL < 0.24) w -= 0.6; if (sideR < 0.24) w += 0.6;   // бүйірден тым жақын
      return { v, w, safe: st };
    }

    ctrlVFH() {
      const r = this.rb, p = this.p, gs = this.gs, gw = this.gw, gh = this.gh, G = this.grid;
      // Полярлық гистограмма: n = 72 сектор, α = 5°
      const n = 72, al = TAU / n, h = new Float32Array(n);
      const dgoal = hyp(this.goal.x - r.x, this.goal.y - r.y);
      const ws = p.win, c0x = Math.floor((r.x - ws) / gs), c1x = Math.floor((r.x + ws) / gs), c0y = Math.floor((r.y - ws) / gs), c1y = Math.floor((r.y + ws) / gs);
      for (let cy = Math.max(0, c0y); cy <= Math.min(gh - 1, c1y); cy++) for (let cx = Math.max(0, c0x); cx <= Math.min(gw - 1, c1x); cx++) {
        const c = G[cy * gw + cx]; if (!c) continue;
        const x = (cx + 0.5) * gs - r.x, y = (cy + 0.5) * gs - r.y, d = hyp(x, y);
        if (d > ws || d < 0.05 || d > dgoal + 0.25) continue; // мақсаттан арғы ұяшықтар есепке алынбайды
        const m = (c / 15) * (c / 15) * (1 - d / ws); // m = c*²·(a − b·d), нормаланған
        const beta = Math.atan2(y, x), gam = Math.asin(Math.min(1, (ROBOT.R + (this.sitSafety ?? p.safety)) / d));   // тар өткелде қор азаяды
        const k0 = Math.floor((beta - gam) / al), k1 = Math.floor((beta + gam) / al);
        for (let k = k0; k <= k1; k++) h[((k % n) + n) % n] += m;
      }
      const l = 2, hs = new Float32Array(n);
      for (let k = 0; k < n; k++) { let s = 0; for (let i = -l; i <= l; i++) s += (l + 1 - Math.abs(i)) * h[(k + i + n) % n]; hs[k] = s / (2 * l + 1); }
      const sec = a => (((Math.round(a / al)) % n) + n) % n;
      const kt = sec(Math.atan2(this.goal.y - r.y, this.goal.x - r.x)), kh = sec(r.th);
      // VFH+ (Ulrich, Borenstein 1998): екі шекті бинарлық гистограмма (гистерезис) τ_low = 0,6·τ, τ_high = τ
      const tl = 0.6 * p.tau, pf = this.vfhPrev;
      const bin = Array.from(hs, (x, k) => x > p.tau ? false : x < tl ? true : (pf ? pf[k] : x < p.tau));
      this.vfhPrev = bin;
      // Маскаланған гистограмма: бұрылу радиусы r = |v| / ω_max; сол/оң бұрылу шеңберін кедергі жапса, сол жақтағы бағыттар жабылады
      const rr = Math.abs(r.v) / ROBOT.wmax, Rs = ROBOT.R + p.safety, ct = Math.cos(r.th), stt = Math.sin(r.th);
      let eR = -Math.PI, eL = Math.PI;                       // рұқсат етілген салыстырмалы бұрыштар: [eR, eL]
      const xr = rr * stt, yr = -rr * ct, xl = -rr * stt, yl = rr * ct;
      for (let cy = Math.max(0, c0y); cy <= Math.min(gh - 1, c1y); cy++) for (let cx = Math.max(0, c0x); cx <= Math.min(gw - 1, c1x); cx++) {
        if (G[cy * gw + cx] < 3) continue;
        const x = (cx + 0.5) * gs - r.x, y = (cy + 0.5) * gs - r.y; if (hyp(x, y) > ws) continue;
        const e = wrap(Math.atan2(y, x) - r.th);
        if (e < 0 && e > eR && hyp(xr - x, yr - y) < rr + Rs) eR = e;      // оң бұрылу шеңбері жабық
        if (e > 0 && e < eL && hyp(xl - x, yl - y) < rr + Rs) eL = e;      // сол бұрылу шеңбері жабық
      }
      const inMask = a => { const e = wrap(a - r.th); return e >= eR && e <= eL; };
      const free = bin.map((f, k) => f && inMask(k * al));
      const cands = [];
      if (free.every(Boolean)) cands.push(kt);
      else if (free.some(Boolean)) {
        let st = free.findIndex(f => !f); // бос аңғарларды (valley) табу
        for (let i = 1; i <= n; i++) {
          const k = (st + i) % n;
          if (free[k] && !free[(k - 1 + n) % n]) {
            let len = 0; while (free[(k + len) % n] && len < n) len++;
            const kl = k, kr = (k + len - 1) % n;
            if (len >= p.smax) {
              cands.push((kl + Math.floor(p.smax / 2)) % n, (kr - Math.floor(p.smax / 2) + n) % n);
              const off = (kt - kl + n) % n; if (off >= p.smax / 2 && off <= len - 1 - p.smax / 2) cands.push(kt);
            } else cands.push((kl + Math.floor(len / 2)) % n);
          }
        }
      }
      const dk = (a, b) => { const d = Math.abs(a - b) % n; return Math.min(d, n - d); };
      let best = null, bc = Infinity;
      for (const c of cands) {
        const cost = 5 * dk(c, kt) + 2 * dk(c, kh) + 2 * (this.prevK == null ? 0 : dk(c, this.prevK));
        if (cost < bc) { bc = cost; best = c; }
      }
      this.viz = { h: hs, tau: p.tau, kt, ks: best, n };
      if (best == null) { this.prevK = null; return { v: 0, w: 1.6, note: { k: 'n_vfh_none', a: {} } }; }
      this.prevK = best;
      const e = wrap(best * al - r.th);
      const hc = Math.min(hs[kh], p.tau * 2);
      let v = this.c.vmax * (1 - hc / (p.tau * 2.2)) * Math.max(0, Math.cos(e));
      if (Math.abs(e) > 1.0) v = 0;
      const front = Math.min(this.read[1], this.read[2], this.read[3]);
      v *= clamp((front - 0.08) / 0.4, 0, 1);
      return { v, w: 3.0 * e, note: { k: 'n_vfh', a: { kt, ks: best, nv: cands.length } } };
    }

    // Робот құрған картада a бағыты бойынша L қашықтыққа дейін кедергі жоқ па (ені ±0,15 м)
    gridClear(a, L) {
      const r = this.rb, gs = this.gs, gw = this.gw, gh = this.gh, G = this.grid, ca = Math.cos(a), sa = Math.sin(a);
      for (let t = ROBOT.R; t <= L; t += gs * 0.5) for (const o of [-0.15, 0, 0.15]) {
        const x = r.x + t * ca - o * sa, y = r.y + t * sa + o * ca, cx = Math.floor(x / gs), cy = Math.floor(y / gs);
        if (cx < 0 || cy < 0 || cx >= gw || cy >= gh || G[cy * gw + cx] >= 3) return false;
      }
      return true;
    }
    ctrlBug() {
      const r = this.rb, b = this.bs, p = this.p, g = this.goal, R = this.read;
      const dg = hyp(g.x - r.x, g.y - r.y), ag = Math.atan2(g.y - r.y, g.x - r.x);
      const front = Math.min(R[2], R[1] * 1.1, R[3] * 1.1);
      const ahead = Math.min(R[2], R[1] * 1.45, R[3] * 1.45); // мақсат бағытындағы кедергі
      if (!p.tangent || b.mode !== 'GOAL') this.sub = null;
      // ---------- TangentBug (жақсартылған): радар көрген кедергінің шетіне қысқа жол, тұзақта шекара бойымен ----------
      if (p.tangent && b.mode === 'GOAL') {
        const O = this.bypass(g, true); this.sub = O;
        if (!O) b.hMin = Infinity;
        else if (O.h < b.hMin - 0.03) { b.hMin = O.h; b.hT = this.t; }
        else if (this.t - b.hT > 1.5) {   // эвристика азаймайды немесе U-тұзақ — шекара бойымен жүру
          b.mode = 'FOLLOW'; b.hit = { x: r.x, y: r.y }; b.dHit = dg; b.dFol = Math.min(b.dFol ?? Infinity, dg); b.travelled = 0; b.sPrev = null; b.hits.push(b.hit); this.sub = null;
          this.log('bug_hit', { i: b.hits.length, x: r.x, y: r.y }, 'info');
        }
        if (b.mode === 'GOAL') {
          const T = O || g, e = wrap(Math.atan2(T.y - r.y, T.x - r.x) - r.th);
          let v = this.c.vmax * Math.max(0, Math.cos(e)) * clamp((front - 0.1) / 0.5, 0.15, 1);
          if (Math.abs(e) > 1.0) v = 0;
          return { v, w: 3.0 * e, note: { k: 'n_bug_goal', a: {} } };
        }
      }
      if (b.mode === 'GOAL') {
        // мақсат бағытындағы кедергіні тексеру
        const e = wrap(ag - r.th);
        if (ahead < p.dhit && Math.abs(e) < 0.6) {
          b.mode = 'FOLLOW'; b.hit = { x: r.x, y: r.y }; b.dHit = dg; b.travelled = 0; b.sPrev = null; b.hits.push(b.hit);
          this.log('bug_hit', { i: b.hits.length, x: r.x, y: r.y }, 'info');
        } else {
          let v = this.c.vmax * Math.max(0, Math.cos(e)) * clamp((front - 0.1) / 0.5, 0.15, 1);
          if (Math.abs(e) > 1.0) v = 0;
          return { v, w: 3.0 * e, note: { k: 'n_bug_goal', a: {} } };
        }
      }
      // FOLLOW: кедергі оң жақта, қашықтық d_w
      const m0 = b.m0, mx = g.x - m0.x, my = g.y - m0.y, ml = hyp(mx, my) || 1e-3;
      const sLine = ((r.x - m0.x) * my - (r.y - m0.y) * mx) / ml, dLine = Math.abs(sLine);
      const crossed = b.sPrev != null && Math.sign(sLine) !== Math.sign(b.sPrev);   // m-сызықты кесіп өтті
      b.sPrev = sLine;
      b.travelled += Math.abs(r.v) * this.dt;
      if (p.tangent) {                                    // TangentBug шығу шарты: d_reach < d_followed
        b.dFol = Math.min(b.dFol ?? dg, dg);              // d_followed: шекара бойымен мақсатқа ең жақын болған қашықтық (есте сақталады)
        let Lf = 0; for (let L = 0.3; L <= Math.min(dg, 1.5) + 1e-6; L += 0.1) { if (this.gridClear(ag, L)) Lf = L; else break; }
        if (b.travelled > 0.3 && Lf >= Math.min(dg, 0.6) && dg - Lf < b.dFol - 0.1) {   // d_reach = d_g − бос қашықтық
          b.mode = 'GOAL'; b.hMin = Infinity; b.leaves.push({ x: r.x, y: r.y });
          this.log('bug_leave', { i: b.leaves.length }, 'ok');
          return { v: 0, w: 3 * wrap(ag - r.th), note: { k: 'n_bug_leave', a: {} } };
        }
      } else if (b.travelled > 0.4 && (dLine < 0.12 || crossed) && dg < b.dHit - 0.15) {
        // m-сызыққа жетті, мақсатқа жақынырақ: мақсат бағыты бос па? (робот құрған карта бойынша)
        if (this.gridClear(ag, Math.min(dg, p.dhit + 0.4))) {
          b.mode = 'GOAL'; b.leaves.push({ x: r.x, y: r.y });
          this.log('bug_leave', { i: b.leaves.length }, 'ok');
          return { v: 0, w: 3 * wrap(ag - r.th), note: { k: 'n_bug_leave', a: {} } };
        }
      }
      if (b.travelled > 1.5 && hyp(r.x - b.hit.x, r.y - b.hit.y) < 0.3) {
        if (this.ex) { this.ex.t0 = -1e9; return { v: 0, w: 0 }; }
        if (!this.movers.length || b.retries >= 2) { this.finish(false, 'r_nopath', {}); return { v: 0, w: 0 }; }
        b.retries++; b.mode = 'GOAL'; b.m0 = { x: r.x, y: r.y };
        this.log('bug_retH', {}, 'warn');
        return { v: 0, w: 0, note: { k: 'n_bug_restart', a: {} } };
      }
      const right = Math.min(R[0], R[1] * Math.SQRT1_2);
      const corner = R[2] < p.dw + 0.15 || R[3] < p.dw * 0.85 || R[1] < p.dw * 0.75;
      let v, w, st;
      if (!(right > p.dw * 1.7)) b.lostT = 0;
      if (corner) { v = 0; w = 1.7; st = 'corner'; }
      else if (right > p.dw * 1.7) {
        v = this.c.vmax * 0.45; w = -1.25; st = 'lost';
        b.lostT += this.dt;
        if (b.lostT > 3.5) { // толық айналым жасап кедергіні таппады: ол қозғалып кеткен
          b.mode = 'GOAL'; b.m0 = { x: r.x, y: r.y }; b.lostT = 0;
          this.log('bug_lost', {}, 'warn');
          return { v: 0, w: 3 * wrap(ag - r.th), note: { k: 'n_bug_newm', a: {} } };
        }
      }
      else {
        const e = p.dw - right;
        w = clamp(4.5 * e, -1.5, 1.5);
        v = this.c.vmax * clamp((R[2] - p.dw) / 0.6, 0.35, 0.85);
        st = 'wall';
      }
      this.viz = { mode: b.mode };
      return { v, w, note: { k: 'n_bug_follow', a: { st, d: right } } };
    }

    finish(ok, reason, args = {}) {
      if (this.done) return;
      this.done = true; this.success = ok; this.reason = reason; this.reasonArgs = args;
      this.M.eg = hyp(this.goal.x - this.rb.x, this.goal.y - this.rb.y);
      this.log(reason, args, ok ? 'ok' : 'err');
    }

    step() {
      if (this.done) return;
      const r = this.rb, dt = this.dt;
      const t0 = (typeof performance !== 'undefined' ? performance : Date).now();
      let u;
      this.himm();
      if (this.t - this.objT >= 0.25) { this.objT = this.t; this.detectObjects(); this.situation(); }
      if (this.ex) u = this.exploreStep();
      if (u) { /* бос бағыт жоқ: орнында бұрылу */ }
      else if (this.cfg.algo === 'bug') u = this.ctrlBug();   // Bug2 кедергі шекарасымен өзі жүреді
      else if (this.cfg.algo === 'apf') { this.sub = null; this.byp = null; u = this.ctrlAPF(); }   // APF: таза әдіс (аралық мақсат APF-ті нашарлатты: 16 → 11 / 30)
      else {
        const G0 = this.goal, sg = this.bypass(G0);
        this.sub = sg;
        if (sg) this.goal = sg;
        u = this.ctrlVFH();
        this.goal = G0;
      }
      const tp = (typeof performance !== 'undefined' ? performance : Date).now() - t0;
      this.M.tp += tp; this.M.tpMax = Math.max(this.M.tpMax, tp); this.M.steps++;
      this.note = u.note || null;
      if (this.done) return;
      // Қозғалатын кедергі: тоқтап күту мен баяулау симуляцияда соқтығысуды көбейтті (кедергі жол бермейді),
      // сондықтан жағдай тек тіркеледі, ал қорғау қабаты мен әдіс оны кәдімгі кедергідей айналып өтеді.
      // басқару шектеулері → дөңгелек жылдамдықтары
      const us = this.safety(u); this.safeSt = us.safe;
      let v = clamp(us.v, -0.1, this.c.vmax), w = clamp(us.w, -ROBOT.wmax, ROBOT.wmax);
      v = clamp(v, r.v - ROBOT.amax * dt, r.v + ROBOT.amax * dt);
      w = clamp(w, r.w - ROBOT.alpha * dt, r.w + ROBOT.alpha * dt);
      let wr = (v + w * ROBOT.b / 2) / ROBOT.r, wl = (v - w * ROBOT.b / 2) / ROBOT.r;
      const wmaxWheel = ROBOT.vmax / ROBOT.r * 1.15, sc = Math.max(1, Math.abs(wr) / wmaxWheel, Math.abs(wl) / wmaxWheel);
      wr /= sc; wl /= sc;
      v = ROBOT.r / 2 * (wr + wl); w = ROBOT.r / ROBOT.b * (wr - wl); // (4), (5)
      this.M.smooth += Math.abs(w - r.w);
      const ox = r.x, oy = r.y, oth = r.th;
      r.x += v * Math.cos(r.th) * dt; r.y += v * Math.sin(r.th) * dt; r.th = wrap(r.th + w * dt); // (1)–(3)
      this.updMovers(dt);
      let cl = this.clearance(r.x, r.y);
      if (cl < 0) {
        const clOld = this.clearance(ox, oy);
        if (clOld >= cl - 1e-9 || clOld < 0) { r.x = ox; r.y = oy; r.th = oth; v = 0; }
        cl = this.clearance(r.x, r.y);
        if (!this.colliding) { this.M.Nc++; this.log('collision', { n: this.M.Nc }, 'err'); }
        this.colliding = true;
      } else this.colliding = false;
      r.v = v; r.w = w; r.wl = wl; r.wr = wr;
      this.M.dmin = Math.min(this.M.dmin, Math.max(0, cl));
      const step = hyp(r.x - ox, r.y - oy);
      this.M.L += step;
      this.M.E += (0.9 + 2 * 0.011 * (wl * wl + wr * wr)) * dt; // 4 мотор + ESP32 + сенсорлар
      this.t += dt; this.M.T = this.t;
      const dg = hyp(this.goal.x - r.x, this.goal.y - r.y);
      if (this.trail.length === 0 || hyp(r.x - this.trail[this.trail.length - 1][0], r.y - this.trail[this.trail.length - 1][1]) > 0.03) this.trail.push([r.x, r.y]);
      this.win.push([r.x, r.y]); if (this.win.length > 400) this.win.shift();
      if (this.M.steps % 4 === 0) this.hist.push({ t: this.t, dg, dmin: Math.max(0, cl), v, w, sonar: Math.min(...this.read) });
      this.sense();
      if (this.ex) {
        if (this.t >= this.tmax) { const m = this.mapIoU(); this.finish(true, 'r_map', { A: m.cover / 100 * W * H, I: m.iou }); }
      }
      else if (dg < 0.15) this.finish(true, 'r_ok', { T: this.t, L: this.M.L });
      else if (!this.ex && this.t >= this.tmax) this.finish(false, 'r_timeout', { T: this.tmax });
      else if (this.win.length >= 300 && !this.ex) {
        // тұрып қалу: 15 с ішінде бастапқы нүктеден 0,3 м-ден алыс кетпеген; немесе 45 с бойы мақсатқа жақындамаған
        const o = this.win[this.win.length - 300]; let mx = 0;
        for (let i = this.win.length - 300; i < this.win.length; i += 10) mx = Math.max(mx, hyp(this.win[i][0] - o[0], this.win[i][1] - o[1]));
        if (dg < this.bestDg - 0.2) { this.bestDg = dg; this.bestT = this.t; }
        if (mx < 0.3) this.finish(false, this.cfg.algo === 'apf' ? 'r_stuck_apf' : 'r_stuck', {});
        else if (this.t - this.bestT > 45) this.finish(false, 'r_loop', {});
      }
    }
    // Карта құру режимі: зерттелмеген аймаққа қарай бос бағытты таңдап, таңдалған әдіспен сонда жүру
    exploreChoose() {
      const r = this.rb, gs = this.gs, gw = this.gw, gh = this.gh, G = this.grid, Sn = this.seen;
      const cell = (x, y) => { const cx = Math.floor(x / gs), cy = Math.floor(y / gs); return cx < 0 || cy < 0 || cx >= gw || cy >= gh ? -1 : cy * gw + cx; };
      let best = -1e9, bx = 0, by = 0;
      for (let k = 0; k < 16; k++) {
        const a = k * Math.PI / 8, ca = Math.cos(a), sa = Math.sin(a); let rFree = 0, unseen = 0;
        for (let d = 0.2; d <= 1.8; d += gs) { const c = cell(r.x + d * ca, r.y + d * sa); if (c < 0 || G[c] >= 3) break; rFree = d; if (!Sn[c]) unseen++; }
        if (rFree < 0.6) continue;
        for (let dx = -2; dx <= 2; dx++) for (let dy = -2; dy <= 2; dy++) { const c = cell(r.x + rFree * ca + dx * gs, r.y + rFree * sa + dy * gs); if (c >= 0 && !Sn[c]) unseen++; }
        const sc = unseen + 4 * rFree - 3 * Math.abs(wrap(a - r.th)) + this.rand();
        if (sc > best) { best = sc; const d = Math.min(rFree - 0.3, 1.4); bx = r.x + d * ca; by = r.y + d * sa; }
      }
      if (best < -1e8) return false;
      const e = this.ex; e.g = { x: bx, y: by }; e.t0 = this.t; e.n++;
      this.goal = { x: bx, y: by }; this.Ff = null; this.prevK = null; this.lmFlag = false; if (this.esc) this.esc.on = false;
      if (this.bs) Object.assign(this.bs, { mode: 'GOAL', m0: { x: r.x, y: r.y }, hit: null, dHit: 0, travelled: 0, retries: 0, lostT: 0, hMin: Infinity, hT: this.t });
      e.last = [];
      return true;
    }
    exploreStep() {
      const e = this.ex, r = this.rb;
      if (this.t < e.spin) return { v: 0, w: 1.3, note: null };
      e.last.push([r.x, r.y]); if (e.last.length > 160) e.last.shift();
      let stuck = false;
      if (e.last.length >= 160) { const o = e.last[0]; let mx = 0; for (const p of e.last) mx = Math.max(mx, hyp(p[0] - o[0], p[1] - o[1])); stuck = mx < 0.15; }
      if (!e.g || hyp(e.g.x - r.x, e.g.y - r.y) < 0.25 || this.t - e.t0 > 12 || stuck) {
        if (!this.exploreChoose()) { e.spin = this.t + 1.2; return { v: 0, w: 1.3, note: null }; }
      }
      return null;
    }
    mapIoU() { // (12): сенсор көрген ұяшықтар ішінде, ±1 ұяшық төзімділікпен
      const gw = this.gw, gh = this.gh, G = this.grid, Rf = this.ref, Sn = this.seen;
      const near = k => { const cx = k % gw, cy = (k / gw) | 0; for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { const x = cx + dx, y = cy + dy; if (x >= 0 && y >= 0 && x < gw && y < gh && Rf[y * gw + x]) return true; } return false; };
      let est = 0, hit = 0, ref = 0, seen = 0;
      for (let k = 0; k < G.length; k++) {
        if (!Sn[k]) continue; seen++;
        if (Rf[k]) ref++;
        if (G[k] >= 3) { est++; if (near(k)) hit++; }
      }
      const uni = est + ref - Math.min(hit, ref);
      return { iou: uni ? Math.min(hit, ref) / uni * 100 : 0, cover: seen / G.length * 100 };
    }
    metrics() {
      const M = this.M;
      return {
        success: this.success, reason: this.reason, L: M.L, T: M.T, tp: M.steps ? M.tp / M.steps : 0, tpMax: M.tpMax,
        dmin: isFinite(M.dmin) ? M.dmin : 0, Nc: M.Nc, eg: this.done ? M.eg : hyp(this.goal.x - this.rb.x, this.goal.y - this.rb.y),
        eta: M.L > 0 ? Math.min(100, this.Ldirect / M.L * 100) : 0, E: M.E, smooth: M.smooth, iou: this.mapIoU().iou
      };
    }
  }

  function runHeadless(cfg) { const s = new Sim(cfg); while (!s.done) s.step(); return Object.assign(s.metrics(), { trail: s.trail }); }

  return { Sim, MAPS, ROBOT, DEFAULTS, W, H, runHeadless, wrap, D2R };
})();
if (typeof module !== 'undefined') module.exports = NAV;
