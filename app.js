/* СӨЖ №3, 15-нұсқа — интерфейс: алаң, камера, датчиктер, карта, мониторинг, салыстыру, тіл */
{
const $ = id => document.getElementById(id);
const ALG = { apf: { name: 'APF', c: '--apf' }, vfh: { name: 'VFH', c: '--vfh' }, bug: { name: 'Bug2', c: '--bug' } };
const PARAMS = {
  apf: [['katt', 0.3, 2, 0.05], ['krep', 0.03, 0.6, 0.01], ['d0', 0.2, 1.0, 0.05], ['escape']],
  vfh: [['tau', 1, 8, 0.1], ['win', 0.8, 2.5, 0.1], ['smax', 6, 24, 1], ['safety', 0, 0.2, 0.01]],
  bug: [['dw', 0.18, 0.45, 0.01], ['dhit', 0.25, 0.7, 0.01], ['tangent']]
};
let lang = 'kk';
try { const l = localStorage.getItem('v15lang'); if (l === 'ru' || l === 'kk') lang = l; } catch (e) {}
const fmt = (v, d = 2) => (isFinite(v) ? v : 0).toFixed(d).replace('.', ',');
const esc = s => String(s).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
function fill(str, a = {}) { return str.replace(/\{(\w+)\}/g, (_, k) => { const v = a[k]; return typeof v === 'number' ? (Number.isInteger(v) ? String(v) : fmt(v, k === 'psi' ? 0 : k === 'T' ? 1 : 2)) : v ?? ''; }); }
const t = (k, a) => fill(I18N[lang][k] ?? k, a);
const tev = (k, a = {}) => { const E = I18N[lang].ev; const a2 = Object.assign({}, a); if (a2.st) a2.st = E[a2.st] || a2.st; return fill(E[k] || k, a2); };

const st = { sm: 'goal', dur: 90, algo: 'apf', map: 'S1', dyn: false, pick: 'goal', cam: 'full', speed: 1, running: false, p: JSON.parse(JSON.stringify(NAV.DEFAULTS)), seed: 1, pts: {}, sim: null, camX: 5, camY: 3.5, mv: [] };
let col = {};
function readColors() {
  for (const k of ['--bg', '--ink', '--mut', '--line', '--floor', '--grid', '--sig', '--apf', '--vfh', '--bug', '--bad', '--ok', '--obs', '--tree', '--mov', '--pan']) {
    const el = document.createElement('i'); el.style.color = `var(${k})`; document.body.appendChild(el); col[k] = getComputedStyle(el).color; el.remove();
  }
  hatch = null;
}
const ac = () => col[ALG[st.algo].c];
const alpha = (c, a) => c.replace('rgb(', 'rgba(').replace(')', `, ${a})`);

/* ===== тіл ===== */
function applyLang() {
  const D = I18N[lang];
  document.documentElement.lang = lang === 'kk' ? 'kk' : 'ru';
  document.title = D.title;
  for (const el of document.querySelectorAll('[data-t]')) { const v = D[el.dataset.t]; if (typeof v === 'string') el.innerHTML = v; }
  for (const b of $('langSeg').children) b.setAttribute('aria-pressed', b.dataset.l === lang);
  $('metTable').innerHTML = '<thead><tr>' + D.met[0].map((h, i) => `<th${i === 3 ? ' style="text-align:left"' : ''}>${h}</th>`).join('') + '</tr></thead><tbody>' + D.met.slice(1).map(r => '<tr>' + r.map((c, i) => `<td${i === 3 ? ' style="text-align:left"' : ''}>${c}</td>`).join('') + '</tr>').join('') + '</tbody>';
  $('hwTable').innerHTML = '<tbody>' + D.hw.map(r => `<tr><td>${r[0]}</td><td>${r[1]}</td></tr>`).join('') + '</tbody>';
  $('mapDesc').textContent = D[st.map + 'd'];
  buildParams(); buildSensorRows(); setPlay(); logN = -1;
  if (!C.res) { $('cTitle').innerHTML = t('res_h'); $('progTxt').textContent = t('ready'); }
  renderCmp(); renderAll();
  if (st.sim) { mon(true); bannerUpd(); }
}
$('langSeg').addEventListener('click', e => {
  const b = e.target.closest('button'); if (!b) return; lang = b.dataset.l;
  try { localStorage.setItem('v15lang', lang); } catch (er) {}
  applyLang();
});

/* ===== параметрлер ===== */
function buildParams() {
  const box = $('params'), a = st.algo, P = st.p[a];
  box.innerHTML = `<h3 style="margin:0">${t('params_h', { a: ALG[a].name })}</h3>` + PARAMS[a].map(([k, mn, mx, s]) => (k === 'escape' || k === 'tangent')
    ? `<label class="chk"><input type="checkbox" id="q_${k}" ${P[k] ? 'checked' : ''}>${t(a + '_' + k)}</label>`
    : `<label class="rng"><span>${t(a + '_' + k)}</span><output id="qo_${k}">${P[k]}</output><input type="range" id="q_${k}" min="${mn}" max="${mx}" step="${s}" value="${P[k]}"></label>`).join('');
  for (const [k] of PARAMS[a]) {
    const el = $('q_' + k);
    el.addEventListener('input', () => { P[k] = el.type === 'checkbox' ? el.checked : +el.value; if ($('qo_' + k)) $('qo_' + k).textContent = el.value; reset(); });
  }
}
const COMMON = [['vmax', 'vmax'], ['noise', 'noise'], ['ms', 'moverSpeed']];
function syncCommon() {
  for (const [id, k] of COMMON) { $('p_' + id).value = st.p.common[k]; $('o_' + id).textContent = st.p.common[k]; }
  $('p_seed').value = st.seed; $('o_seed').textContent = st.seed;
}
for (const [id, k] of COMMON) $('p_' + id).addEventListener('input', e => { st.p.common[k] = +e.target.value; $('o_' + id).textContent = e.target.value; reset(); });
$('p_seed').addEventListener('input', e => { st.seed = +e.target.value; $('o_seed').textContent = st.seed; reset(); });
$('defaults').addEventListener('click', () => { st.p = JSON.parse(JSON.stringify(NAV.DEFAULTS)); st.seed = 1; st.pts = {}; syncCommon(); buildParams(); reset(); });

function segBind(id, attr, fn) {
  const seg = $(id);
  seg.addEventListener('click', e => { const b = e.target.closest('button'); if (!b || !(attr in b.dataset)) return; for (const x of seg.children) x.setAttribute('aria-pressed', x === b); fn(b.dataset[attr]); });
}
segBind('modeSeg', 'dyn', v => { st.dyn = v === '1'; reset(); });
segBind('mapSeg', 'map', v => { st.map = v; $('mapDesc').textContent = t(v + 'd'); reset(); });
segBind('pickSeg', 'pick', v => { st.pick = v; });
segBind('smSeg', 'sm', v => { st.sm = v; $('smDurW').hidden = v !== 'map'; $('pickSeg').parentElement.style.display = v === 'map' ? 'none' : ''; reset(); });
$('smDur').addEventListener('input', e => { st.dur = +e.target.value; $('smDurO').textContent = st.dur + ' с'; reset(); });
segBind('camSeg', 'cam', v => { st.cam = v; if (st.sim) { st.camX = st.sim.rb.x; st.camY = st.sim.rb.y; } draw(); });
segBind('spdSeg', 's', v => { st.speed = +v; });
document.querySelector('.tabs').addEventListener('click', e => {
  const b = e.target.closest('.tab'); if (!b) return;
  for (const x of b.parentElement.querySelectorAll('.tab')) x.setAttribute('aria-pressed', x === b);
  st.algo = b.dataset.algo; $('mlOcc').style.background = `var(${ALG[st.algo].c})`; buildParams(); reset();
});

/* ===== симуляция ===== */
function cfg(over = {}) {
  const pt = st.pts[st.map] || {};
  return Object.assign({ map: st.map, dynamic: st.dyn, algo: st.algo, seed: st.seed, params: st.p, goal: pt.goal, start: pt.start, explore: st.sm === 'map' ? st.dur : 0 }, over);
}
function reset() {
  st.sim = new NAV.Sim(cfg()); st.running = false; logN = -1; st.mv = st.sim.movers.map(() => []);
  st.camX = st.sim.rb.x; st.camY = st.sim.rb.y;
  setPlay(); bannerUpd(); draw(); mon(true); drawMapPanel();
}
function setPlay() {
  $('playTxt').textContent = st.running ? t('pause') : (st.sim && st.sim.done ? t('again') : t('play'));
  $('playIco').innerHTML = st.running ? '<path d="M7 4v16M17 4v16"/>' : '<path d="M7 4l13 8-13 8z"/>';
}
function bannerUpd() {
  const b = $('banner'), s = st.sim;
  if (s && s.done) { b.textContent = tev(s.reason, s.reasonArgs); b.className = 'banner on fade ' + (s.success ? 'ok' : 'bad'); }
  else b.className = 'banner';
}
$('play').addEventListener('click', () => { if (st.sim.done) { reset(); st.running = true; } else st.running = !st.running; setPlay(); });
$('step').addEventListener('click', () => { st.running = false; setPlay(); if (!st.sim.done) { st.sim.step(); trackMovers(); } mon(true); drawMapPanel(); });
$('reset').addEventListener('click', reset);

/* ===== сурет салу көмекшілері ===== */
function fit(c, g) {
  const r = c.getBoundingClientRect(), d = devicePixelRatio || 1;
  const W = Math.max(1, Math.round(r.width * d)), H = Math.max(1, Math.round(r.height * d));
  if (c.width !== W || c.height !== H) { c.width = W; c.height = H; }
  g.setTransform(d, 0, 0, d, 0, 0); return { w: r.width, h: r.height };
}
let S = 1, OX = 0, OY = 0, RK = 1;
const X = x => OX + x * S, Y = y => OY + (NAV.H - y) * S;
function setFull(w, h) { S = Math.min(w / NAV.W, h / NAV.H); OX = (w - NAV.W * S) / 2; OY = (h - NAV.H * S) / 2; }
function arrow(g, x, y, dx, dy, c, wd) {
  const L = Math.hypot(dx, dy); if (L < 2) return;
  const ux = dx / L, uy = dy / L, hd = Math.min(11, L * .4);
  g.strokeStyle = g.fillStyle = c; g.lineWidth = wd; g.lineCap = 'round';
  g.beginPath(); g.moveTo(x, y); g.lineTo(x + dx - ux * hd * .6, y + dy - uy * hd * .6); g.stroke();
  g.beginPath(); g.moveTo(x + dx, y + dy); g.lineTo(x + dx - ux * hd - uy * hd * .5, y + dy - uy * hd + ux * hd * .5); g.lineTo(x + dx - ux * hd + uy * hd * .5, y + dy - uy * hd - ux * hd * .5); g.closePath(); g.fill();
}
/* Робот: үстінен көрініс. px, py — экрандағы центр, ang — экрандағы бұрыш (сағат тіліне қарсы оң), s — пиксель/метр */
function paintRobot(g, px, py, ang, s, led, fire = -1, glow = 0, ra = 0) {
  g.save(); g.translate(px, py); g.rotate(-ang);
  g.fillStyle = 'rgba(0,0,0,.22)'; g.beginPath(); g.ellipse(0.012 * s, 0.018 * s, 0.155 * s, 0.135 * s, 0, 0, 7); g.fill();
  for (const [wx, wy] of [[-0.075, 0.118], [0.075, 0.118], [-0.075, -0.118], [0.075, -0.118]]) {
    g.fillStyle = '#17191c'; g.beginPath(); g.roundRect((wx - 0.034) * s, (wy - 0.017) * s, 0.068 * s, 0.034 * s, 0.008 * s); g.fill();
    if (s > 120) { g.strokeStyle = '#3a3e44'; g.lineWidth = Math.max(1, s * 0.004); g.beginPath(); for (let i = -3; i <= 3; i++) { g.moveTo((wx + i * 0.009) * s, (wy - 0.017) * s); g.lineTo((wx + i * 0.009) * s, (wy + 0.017) * s); } g.stroke(); }
  }
  g.fillStyle = col['--obs']; g.beginPath(); g.roundRect(-0.13 * s, -0.1 * s, 0.26 * s, 0.2 * s, 0.03 * s); g.fill();
  g.fillStyle = col['--pan']; g.beginPath(); g.roundRect(-0.118 * s, -0.087 * s, 0.236 * s, 0.174 * s, 0.022 * s); g.fill();
  if (s > 70) {
    g.fillStyle = '#1b1b1b'; g.fillRect(-0.085 * s, -0.035 * s, 0.06 * s, 0.045 * s);
    g.fillStyle = '#b5121b'; g.fillRect(-0.005 * s, -0.055 * s, 0.045 * s, 0.035 * s);
    g.fillStyle = '#2f3237'; g.fillRect(-0.095 * s, 0.03 * s, 0.075 * s, 0.03 * s);
  }
  // HC-SR04: оң және сол (бекітілген); алдыңғы SG90 радарда — VL53L0X лазер модулі
  const sonarBox = (hl) => {
    g.fillStyle = '#2a6fb0'; g.beginPath(); g.roundRect(-0.009 * s, -0.024 * s, 0.018 * s, 0.048 * s, 0.004 * s); g.fill();
    if (s > 60) { g.fillStyle = '#d7dde4'; for (const e of [-0.012, 0.012]) { g.beginPath(); g.arc(0.003 * s, e * s, 0.0075 * s, 0, 7); g.fill(); } }
    if (hl) { g.strokeStyle = col['--sig']; g.lineWidth = Math.max(2, s * 0.006); g.beginPath(); g.roundRect(-0.013 * s, -0.028 * s, 0.026 * s, 0.056 * s, 0.006 * s); g.stroke(); }
  };
  const tofBox = (hl) => {                                   // VL53L0X (GY-530): күлгін плата, ортасында лазер терезесі
    g.fillStyle = '#5b2a86'; g.beginPath(); g.roundRect(-0.008 * s, -0.013 * s, 0.016 * s, 0.026 * s, 0.003 * s); g.fill();
    if (s > 60) { g.fillStyle = '#111'; g.beginPath(); g.roundRect(0.001 * s, -0.005 * s, 0.006 * s, 0.01 * s, 0.001 * s); g.fill(); g.fillStyle = '#f0c419'; for (const e of [-0.009, 0.009]) { g.beginPath(); g.arc(-0.004 * s, e * s, 0.0022 * s, 0, 7); g.fill(); } }
    if (hl) { g.strokeStyle = col['--sig']; g.lineWidth = Math.max(2, s * 0.006); g.beginPath(); g.roundRect(-0.012 * s, -0.017 * s, 0.024 * s, 0.034 * s, 0.005 * s); g.stroke(); }
  };
  [NAV.ROBOT.side[0], NAV.ROBOT.side[1]].forEach(a => { g.save(); g.rotate(-a); g.translate(0.106 * s, 0); sonarBox(false); g.restore(); });
  g.save(); g.translate(0.075 * s, 0);
  g.fillStyle = '#26292e'; g.beginPath(); g.roundRect(-0.022 * s, -0.016 * s, 0.03 * s, 0.032 * s, 0.004 * s); g.fill();   // SG90 корпусы
  g.fillStyle = '#e8e8e8'; g.beginPath(); g.arc(0, 0, 0.012 * s, 0, 7); g.fill();
  g.rotate(-ra); g.translate(0.022 * s, 0); tofBox(fire >= 0); g.restore();
  const lr = Math.max(3.5, 0.026 * s);
  if (glow) { g.fillStyle = alpha(led, 0.25 + 0.2 * glow); g.beginPath(); g.arc(0.02 * s, 0.045 * s, lr * 2.2, 0, 7); g.fill(); }
  g.fillStyle = led; g.strokeStyle = '#fff'; g.lineWidth = 1.5; g.beginPath(); g.arc(0.02 * s, 0.045 * s, lr, 0, 7); g.fill(); g.stroke();
  g.strokeStyle = 'rgba(255,255,255,.85)'; g.lineWidth = Math.max(1.5, s * 0.006); g.beginPath(); g.moveTo(-0.04 * s, -0.045 * s); g.lineTo(0.05 * s, -0.045 * s); g.stroke();
  g.fillStyle = 'rgba(255,255,255,.85)'; g.beginPath(); g.moveTo(0.07 * s, -0.045 * s); g.lineTo(0.045 * s, -0.058 * s); g.lineTo(0.045 * s, -0.032 * s); g.closePath(); g.fill();
  g.restore();
}
/* Датчиктің атылу фазасы: анимация 1,5 с циклмен, әр датчикке 0,3 с */
const PING = 1.5;
function pingPhase(now) { const ph = (now / 1000 % PING) / PING * 5; const i = Math.floor(ph); return { i, p: ph - i }; }   // 0–4 виртуал бағыттар
function ripple(g, x, y, a, d, p, s, c) { // a — экрандағы бағыт
  const cone = NAV.ROBOT.cone, out = p < 0.5, far = d >= NAV.ROBOT.range - 1e-3;
  const R = out ? (p / 0.5) * d : far ? -1 : d * (1 - (p - 0.5) / 0.5);
  if (R <= 0) return;
  g.strokeStyle = c; g.lineCap = 'round';
  for (let k = 0; k < 3; k++) {
    const rr = R - k * 0.045; if (rr <= 0.02) continue;
    g.globalAlpha = (out ? 0.9 : 0.75) * (1 - k * 0.3); g.lineWidth = out ? 2.2 : 1.6;
    if (!out) g.setLineDash([5, 4]);
    g.beginPath(); g.arc(x, y, rr * s, -a - cone, -a + cone); g.stroke(); g.setLineDash([]);
  }
  g.globalAlpha = 1;
}
const sonarColor = d => d < 0.35 ? col['--bad'] : d < 0.8 ? col['--sig'] : d >= NAV.ROBOT.range ? col['--mut'] : col['--ink'];

/* ===== негізгі алаң ===== */
const cv = $('cv'), ctx = cv.getContext('2d');
function drawFloor(g, sim, w, h, rich) {
  g.fillStyle = col['--floor']; g.fillRect(0, 0, w, h);
  g.strokeStyle = col['--grid']; g.lineWidth = 1; g.beginPath();
  const step = S > 160 ? 0.5 : 1;
  for (let x = step; x < NAV.W; x += step) { g.moveTo(X(x), Y(0)); g.lineTo(X(x), Y(NAV.H)); }
  for (let y = step; y < NAV.H; y += step) { g.moveTo(X(0), Y(y)); g.lineTo(X(NAV.W), Y(y)); }
  g.stroke();
  sim.static.forEach((o, i) => {
    if (o.t === 'r') {
      const x = X(o.x0), y = Y(o.y1), ww = (o.x1 - o.x0) * S, hh = (o.y1 - o.y0) * S;
      if (i < 4) { g.fillStyle = col['--obs']; g.fillRect(x, y, ww, hh); return; }
      g.fillStyle = 'rgba(0,0,0,.18)'; g.fillRect(x + 0.05 * S, y + 0.06 * S, ww, hh);
      g.fillStyle = col['--obs']; g.beginPath(); g.roundRect(x, y, ww, hh, Math.min(4, 0.03 * S)); g.fill();
      if (rich) {
        g.fillStyle = 'rgba(255,255,255,.12)'; g.fillRect(x + 0.04 * S, y + 0.04 * S, ww - 0.08 * S, hh - 0.08 * S);
        g.strokeStyle = 'rgba(0,0,0,.28)'; g.lineWidth = 1; g.beginPath();
        const horiz = ww >= hh, len = horiz ? o.x1 - o.x0 : o.y1 - o.y0, n = Math.max(1, Math.round(len / 0.5));
        for (let k = 1; k < n; k++) { if (horiz) { const xx = x + ww * k / n; g.moveTo(xx, y + 2); g.lineTo(xx, y + hh - 2); } else { const yy = y + hh * k / n; g.moveTo(x + 2, yy); g.lineTo(x + ww - 2, yy); } }
        if (n === 1) { g.moveTo(x + 3, y + 3); g.lineTo(x + ww - 3, y + hh - 3); g.moveTo(x + ww - 3, y + 3); g.lineTo(x + 3, y + hh - 3); }
        g.stroke();
      }
    } else {
      const x = X(o.x), y = Y(o.y), r = o.r * S;
      g.fillStyle = 'rgba(0,0,0,.18)'; g.beginPath(); g.ellipse(x + r * .3, y + r * .35, r, r * .9, 0, 0, 7); g.fill();
      g.fillStyle = col['--tree']; g.beginPath(); g.arc(x, y, r, 0, 7); g.fill();
      if (rich) {
        g.fillStyle = 'rgba(255,255,255,.16)'; g.beginPath(); g.arc(x - r * .25, y - r * .25, r * .55, 0, 7); g.fill();
        g.fillStyle = 'rgba(0,0,0,.18)'; g.beginPath(); g.arc(x + r * .3, y + r * .2, r * .35, 0, 7); g.fill();
      }
    }
  });
}
function drawMarks(g, sim, now) {
  const s0 = sim.trail[0], gl = sim.goal;
  g.strokeStyle = col['--ink']; g.lineWidth = 2; g.setLineDash([5, 4]);
  g.strokeRect(X(s0[0]) - 0.2 * S, Y(s0[1]) - 0.2 * S, 0.4 * S, 0.4 * S); g.setLineDash([]);
  const pulse = 0.5 + 0.5 * Math.sin(now / 260);
  g.fillStyle = alpha(col['--sig'], 0.12 + 0.1 * pulse); g.beginPath(); g.arc(X(gl.x), Y(gl.y), (0.26 + 0.05 * pulse) * S, 0, 7); g.fill();
  g.strokeStyle = col['--sig']; g.lineWidth = 3;
  for (const r of [0.2, 0.11]) { g.beginPath(); g.arc(X(gl.x), Y(gl.y), r * S, 0, 7); g.stroke(); }
  g.fillStyle = col['--sig']; g.beginPath(); g.arc(X(gl.x), Y(gl.y), Math.max(3, 0.035 * S), 0, 7); g.fill();
}
function trackMovers() {
  const sim = st.sim; sim.movers.forEach((m, i) => { const a = st.mv[i]; if (!a) return; const l = a[a.length - 1]; if (!l || Math.hypot(l[0] - m.x, l[1] - m.y) > 0.06) { a.push([m.x, m.y]); if (a.length > 14) a.shift(); } });
}
function drawMovers(g, sim) {
  sim.movers.forEach((m, i) => {
    const tr = st.mv[i] || [];
    tr.forEach(([x, y], k) => { g.fillStyle = alpha(col['--mov'], 0.08 + 0.25 * k / tr.length); g.beginPath(); g.arc(X(x), Y(y), m.r * S * (0.35 + 0.4 * k / tr.length), 0, 7); g.fill(); });
    const fwd = m.s <= m.len, ang = Math.atan2((m.b.y - m.a.y) * (fwd ? 1 : -1), (m.b.x - m.a.x) * (fwd ? 1 : -1));
    g.save(); g.translate(X(m.x), Y(m.y)); g.rotate(-ang);
    const L = m.r * S, Wd = m.r * S * 0.82;
    g.fillStyle = 'rgba(0,0,0,.2)'; g.beginPath(); g.roundRect(-L + 3, -Wd + 4, 2 * L, 2 * Wd, L * 0.3); g.fill();
    g.fillStyle = col['--mov']; g.beginPath(); g.roundRect(-L, -Wd, 2 * L, 2 * Wd, L * 0.3); g.fill();
    g.fillStyle = '#1a1206'; g.fillRect(L * 0.62, -Wd, L * 0.38, 2 * Wd);
    g.fillStyle = 'rgba(255,255,255,.35)'; g.fillRect(-L * 0.7, -Wd * 0.18, L * 1.1, Wd * 0.36);
    g.restore();
  });
}
function draw(now = performance.now()) {
  const sim = st.sim; if (!sim) return;
  const { w, h } = fit(cv, ctx), g = ctx;
  if (st.cam === 'follow') {
    const s0 = Math.min(w / NAV.W, h / NAV.H), z = 3.0; S = s0 * z;
    st.camX += (sim.rb.x - st.camX) * 0.12; st.camY += (sim.rb.y - st.camY) * 0.12;
    OX = w / 2 - st.camX * S; OY = h / 2 - (NAV.H - st.camY) * S;
    OX = Math.min(0, Math.max(w - NAV.W * S, OX)); OY = Math.min(0, Math.max(h - NAV.H * S, OY));
  } else setFull(w, h);
  drawFloor(g, sim, w, h, true);
  if ($('L_grid').checked) {
    const gs = sim.gs; g.fillStyle = ac();
    for (let cy = 0; cy < sim.gh; cy++) for (let cx = 0; cx < sim.gw; cx++) {
      const c = sim.grid[cy * sim.gw + cx]; if (!c) continue;
      g.globalAlpha = 0.12 + 0.55 * c / 15; g.fillRect(X(cx * gs), Y((cy + 1) * gs), gs * S + .5, gs * S + .5);
    }
    g.globalAlpha = 1;
  }
  drawMarks(g, sim, now);
  RK = Math.min(2, Math.max(1, 32 / (0.26 * S))); // роботты сәл үлкейту: ең көбі 2 есе (тек сурет)
  const r = sim.rb, algo = sim.cfg.algo, V = sim.viz || {}, showA = $('L_algo').checked;
  if (algo === 'bug' && showA) {
    const b = sim.bs;
    g.strokeStyle = ac(); g.lineWidth = 2.5; g.setLineDash([9, 7]); g.beginPath(); g.moveTo(X(b.m0.x), Y(b.m0.y)); g.lineTo(X(sim.goal.x), Y(sim.goal.y)); g.stroke(); g.setLineDash([]);
    g.font = '700 12px Archivo, system-ui, sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle';
    const mark = (p, tx, c) => { g.fillStyle = c; g.beginPath(); g.arc(X(p.x), Y(p.y), 10, 0, 7); g.fill(); g.fillStyle = '#fff'; g.fillText(tx, X(p.x), Y(p.y) + .5); };
    b.hits.forEach((p, i) => mark(p, 'H' + (i + 1), col['--bad']));
    b.leaves.forEach((p, i) => mark(p, 'L' + (i + 1), col['--ok']));
  }
  if ($('L_trail').checked && sim.trail.length > 1) {
    const T = sim.trail, cut = Math.max(0, T.length - 140);
    g.lineJoin = 'round'; g.lineCap = 'round';
    g.strokeStyle = alpha(ac(), 0.4); g.lineWidth = 3; g.beginPath(); for (let i = 0; i <= cut; i++) i ? g.lineTo(X(T[i][0]), Y(T[i][1])) : g.moveTo(X(T[i][0]), Y(T[i][1])); g.stroke();
    g.strokeStyle = ac(); g.lineWidth = 3.5; g.beginPath(); for (let i = cut; i < T.length; i++) i > cut ? g.lineTo(X(T[i][0]), Y(T[i][1])) : g.moveTo(X(T[i][0]), Y(T[i][1])); g.lineTo(X(r.x), Y(r.y)); g.stroke();
  }
  drawMovers(g, sim);
  const ph = pingPhase(now);
  if ($('L_sonar').checked) {
    const off = NAV.ROBOT.sonarOff * (RK - 1), R = NAV.ROBOT;
    const fan = (rel, d, cw, a0, label, rip) => {
      const p0 = sim.beamPose(rel), p = { x: p0.x + Math.cos(p0.a) * off, y: p0.y + Math.sin(p0.a) * off, a: p0.a }, c = sonarColor(d);
      const gr = g.createRadialGradient(X(p.x), Y(p.y), 0, X(p.x), Y(p.y), Math.max(1, d * S));
      gr.addColorStop(0, alpha(c, (d >= R.range ? 0.1 : 0.22) * a0)); gr.addColorStop(1, alpha(c, 0.03 * a0));
      g.fillStyle = gr; g.beginPath(); g.moveTo(X(p.x), Y(p.y)); g.arc(X(p.x), Y(p.y), d * S, -(p.a + cw), -(p.a - cw)); g.closePath(); g.fill();
      if (d < R.range) { g.globalAlpha = a0; g.strokeStyle = c; g.lineWidth = 2.5; g.beginPath(); g.arc(X(p.x), Y(p.y), d * S, -(p.a + cw), -(p.a - cw)); g.stroke(); g.globalAlpha = 1; }
      if (rip) ripple(g, X(p.x), Y(p.y), p.a, d, ph.p, S, col['--sig']);
      if (label && st.cam === 'follow') {
        const lx = X(p.x) + Math.cos(p.a) * Math.min(d, 1.1) * S, ly = Y(p.y) - Math.sin(p.a) * Math.min(d, 1.1) * S;
        g.font = '700 13px Archivo, system-ui, sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle';
        g.lineWidth = 4; g.strokeStyle = col['--floor']; const tx = d >= R.range ? '> 4 м' : fmt(d) + ' м';
        g.strokeText(tx, lx, ly); g.fillStyle = c; g.fillText(tx, lx, ly);
      }
    };
    fan(R.side[0], sim.side[0], R.cone, 1, true, ph.i === 0); fan(R.side[1], sim.side[1], R.cone, 1, true, ph.i === 4);
    R.radar.forEach((a, k) => { const age = sim.t - sim.radT[k]; if (age <= R.stale) fan(a, Math.min(sim.radD[k], R.tof.range), 4 * NAV.D2R, 1 - age / R.stale * 0.7, false, false); });
    // радардың ағымдағы сәулесі
    const k = sim.radLast, p0 = sim.beamPose(R.radar[k]), d = Math.min(sim.radD[k], R.tof.range);
    g.strokeStyle = col['--sig']; g.lineWidth = 2; g.setLineDash([6, 5]); g.beginPath(); g.moveTo(X(p0.x), Y(p0.y)); g.lineTo(X(p0.x + Math.cos(p0.a) * d), Y(p0.y + Math.sin(p0.a) * d)); g.stroke(); g.setLineDash([]);
    if (st.cam === 'follow') fan(R.radar[k], sim.radD[k], 4 * NAV.D2R, 0, true, false);
  }
  // 3 қорғау аймағы: роботтың шетінен 15 / 35 / 60 см
  if ($('L_sonar').checked) {
    const Z = NAV.ROBOT.zones, zc = [col['--bad'], col['--sig'], col['--ok']];
    Z.forEach((z, i) => {
      const on = sim.zone === i + 1;
      g.strokeStyle = alpha(zc[i], on ? 0.95 : 0.35); g.lineWidth = on ? 2.5 : 1.2; g.setLineDash(i === 0 ? [] : [6, 5]);
      g.beginPath(); g.arc(X(r.x), Y(r.y), (NAV.ROBOT.R * RK + z) * S, 0, 7); g.stroke(); g.setLineDash([]);
      if (on) { g.fillStyle = alpha(zc[i], 0.07); g.fill(); }
    });
  }
  // анықталған кедергілер: нөмірі, ені × ұзындығы; айналып өтетін аралық мақсат
  if (showA && sim.objs) {
    g.font = '700 12px Archivo, system-ui, sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle';
    const near = sim.objs.filter(o => o.d < 1.5).sort((p, q) => p.d - q.d).slice(0, 4);
    for (const o of near) {
      const by = sim.byp && sim.byp.id === o.id;
      g.save(); g.translate(X(o.x), Y(o.y)); g.rotate(-o.ang);
      g.strokeStyle = by ? col['--sig'] : alpha(col['--ink'], 0.55); g.lineWidth = by ? 2.5 : 1.5; g.setLineDash(by ? [] : [4, 4]);
      g.strokeRect(-o.len / 2 * S, -o.wid / 2 * S, o.len * S, o.wid * S); g.setLineDash([]); g.restore();
      const tx = `K${o.id} · ${fmt(o.len, 1)}×${fmt(o.wid, 1)} м`, ly = Y(o.y) - (Math.max(o.wid, 0.2) / 2 * S + 14);
      g.lineWidth = 4; g.strokeStyle = col['--floor']; g.strokeText(tx, X(o.x), ly); g.fillStyle = by ? col['--sig'] : col['--ink']; g.fillText(tx, X(o.x), ly);
    }
    if (sim.sub) {
      g.strokeStyle = col['--sig']; g.lineWidth = 2; g.setLineDash([3, 4]); g.beginPath(); g.moveTo(X(r.x), Y(r.y)); g.lineTo(X(sim.sub.x), Y(sim.sub.y)); g.lineTo(X(sim.goal.x), Y(sim.goal.y)); g.stroke(); g.setLineDash([]);
      g.fillStyle = col['--sig']; g.save(); g.translate(X(sim.sub.x), Y(sim.sub.y)); g.rotate(Math.PI / 4); g.fillRect(-6, -6, 12, 12); g.restore();
    }
    g.textBaseline = 'alphabetic';
  }
  if (showA) {
    if (algo === 'apf' && V.F) {
      const k = S * 0.55 / (st.cam === 'follow' ? 2 : 1), cx = X(r.x), cy = Y(r.y);
      arrow(g, cx, cy, V.Fa.x * k, -V.Fa.y * k, col['--apf'], 2.5);
      arrow(g, cx, cy, V.Fr.x * k, -V.Fr.y * k, col['--bad'], 2.5);
      arrow(g, cx, cy, V.F.x * k, -V.F.y * k, col['--ink'], 3.5);
    }
    if (algo === 'vfh' && V.h) {
      const n = V.n, al = Math.PI * 2 / n, R0 = Math.max(0.24 * S, 0.19 * S * RK), R1 = R0 + 0.5 * S;
      g.lineCap = 'butt';
      for (let k = 0; k < n; k++) {
        const v = Math.min(1, V.h[k] / (V.tau * 2)), a = k * al, free = V.h[k] < V.tau;
        g.strokeStyle = free ? col['--vfh'] : col['--bad']; g.globalAlpha = free ? 0.35 : 0.8; g.lineWidth = Math.max(1.5, al * R0 * 0.8);
        g.beginPath(); g.moveTo(X(r.x) + Math.cos(a) * R0, Y(r.y) - Math.sin(a) * R0); g.lineTo(X(r.x) + Math.cos(a) * (R0 + 2 + v * (R1 - R0)), Y(r.y) - Math.sin(a) * (R0 + 2 + v * (R1 - R0))); g.stroke();
      }
      g.globalAlpha = 1;
      if (V.ks != null) arrow(g, X(r.x), Y(r.y), Math.cos(V.ks * al) * R1 * 1.2, -Math.sin(V.ks * al) * R1 * 1.2, col['--ink'], 3);
    }
  }
  if (sim.sit && showA) {                                   // робот анықтаған жағдай
    const D = I18N[lang], tx = D.sit_lbl + ': ' + (D.sit[sim.sit] || sim.sit) + (sim.sitGap != null && (sim.sit === 'gap' || sim.sit === 'gapX') ? ' ' + fmt(sim.sitGap, 2) + ' м' : '');
    g.font = '700 13px Archivo, system-ui, sans-serif'; g.textAlign = 'left'; g.textBaseline = 'top';
    const tw = g.measureText(tx).width; g.fillStyle = alpha(col['--floor'], 0.9); g.fillRect(8, 8, tw + 16, 24);
    g.fillStyle = sim.sit === 'free' ? col['--mut'] : col['--sig']; g.fillText(tx, 16, 13); g.textBaseline = 'alphabetic';
  }
  if (sim.colliding) { g.strokeStyle = col['--bad']; g.lineWidth = 3; g.beginPath(); g.arc(X(r.x), Y(r.y), (NAV.ROBOT.R * RK + 0.05) * S, 0, 7); g.stroke(); }
  const danger = Math.min(...sim.read) < 0.3;
  paintRobot(g, X(r.x), Y(r.y), r.th, S * RK, danger || sim.colliding ? col['--bad'] : ac(), $('L_sonar').checked && ph.i >= 1 && ph.i <= 3 ? 1 : -1, 0.5 + 0.5 * Math.sin(now / 200), NAV.ROBOT.radar[sim.radLast]);
}
cv.addEventListener('click', e => {
  const b = cv.getBoundingClientRect(), x = (e.clientX - b.left - OX) / S, y = NAV.H - (e.clientY - b.top - OY) / S;
  if (x < 0.3 || y < 0.3 || x > NAV.W - 0.3 || y > NAV.H - 0.3) return;
  const pt = st.pts[st.map] = st.pts[st.map] || {};
  if (st.pick === 'goal') pt.goal = { x, y }; else pt.start = { x, y, th: null };
  reset();
});

/* ===== датчиктер панелі ===== */
const scv = $('scv'), sctx = scv.getContext('2d'), tgcv = $('tgcv'), tgctx = tgcv.getContext('2d');
const SDEG = ['−90°', '−45°', '0°', '+45°', '+90°'];
const sRead = (sim, i) => sim.read[i];
const isTof = i => i >= 1 && i <= 3;   // алдыңғы 3 бағыт — VL53L0X радар
function buildSensorRows() {
  const D = I18N[lang];
  $('srows').innerHTML = `<div class="srow" style="padding-top:0"><span class="nm" style="color:var(--mut);font-size:13px">${lang === 'kk' ? 'Датчик' : 'Датчик'}</span><span class="v" style="color:var(--mut);font-size:13px">d, м</span><span class="v" style="color:var(--mut);font-size:13px">t<sub>echo</sub>, мкс</span></div>` +
    [4, 3, 2, 1, 0].map(i => `<div class="srow" id="sr${i}"><span class="nm">${D.s_dir[i]}<small id="ss${i}">${SDEG[i]}</small></span><span class="v" id="sd${i}">0</span><span class="v" id="st${i}">0</span><span class="meter"><i id="sm${i}"></i></span></div>`).join('');
}
function sensorState(d) { return d >= NAV.ROBOT.range ? t('s_free') : d < 0.35 ? t('s_danger') : d < 0.8 ? t('s_near') : t('s_far'); }
function drawSensors(now) {
  const sim = st.sim; if (!sim) return;
  const { w, h } = fit(scv, sctx), g = sctx, ph = pingPhase(now);
  g.fillStyle = col['--floor']; g.fillRect(0, 0, w, h);
  const cx = w / 2, cy = h * 0.68, Rmax = Math.min(w * 0.46, h * 0.62), dmax = 2.0, s = Rmax / dmax;
  g.strokeStyle = col['--grid']; g.lineWidth = 1; g.font = '13px Archivo, system-ui, sans-serif'; g.fillStyle = col['--mut']; g.textAlign = 'left'; g.textBaseline = 'middle';
  for (const rr of [0.5, 1, 1.5, 2]) { g.beginPath(); g.arc(cx, cy, rr * s, Math.PI, 0); g.stroke(); }
  g.lineWidth = 3; g.strokeStyle = col['--floor'];
  for (const rr of [0.5, 1, 1.5, 2]) { const a = Math.PI * 0.62, lx = cx + Math.cos(a) * rr * s, ly = cy - Math.sin(a) * rr * s; g.textAlign = 'center'; g.strokeText(fmt(rr, 1) + ' м', lx, ly); g.fillStyle = col['--mut']; g.fillText(fmt(rr, 1) + ' м', lx, ly); }
  const R = NAV.ROBOT, k0 = sim.radLast;
  const pfan = (rel, d, cw, a0, label, rip) => {
    const a = Math.PI / 2 + rel, dd = Math.min(d, dmax), c = sonarColor(d);
    const ox = cx + Math.cos(a) * 0.106 * s * 2.2, oy = cy - Math.sin(a) * 0.106 * s * 2.2;
    const gr = g.createRadialGradient(ox, oy, 0, ox, oy, Math.max(1, dd * s)); gr.addColorStop(0, alpha(c, 0.24 * a0)); gr.addColorStop(1, alpha(c, 0.04 * a0));
    g.fillStyle = gr; g.beginPath(); g.moveTo(ox, oy); g.arc(ox, oy, dd * s, -a - cw, -a + cw); g.closePath(); g.fill();
    if (d < dmax) { g.globalAlpha = a0; g.strokeStyle = c; g.lineWidth = 4; g.beginPath(); g.arc(ox, oy, dd * s, -a - cw, -a + cw); g.stroke(); g.globalAlpha = 1; }
    if (rip) ripple(g, ox, oy, a, dd, ph.p, s, col['--sig']);
    if (label) {
      const lx = ox + Math.cos(a) * (dd * s + 18), ly = oy - Math.sin(a) * (dd * s + 18);
      g.font = '700 13px Archivo, system-ui, sans-serif'; g.textAlign = 'center'; g.lineWidth = 4; g.strokeStyle = col['--floor'];
      const tx = d >= R.range ? '> 4 м' : fmt(d) + ' м', px = Math.max(26, Math.min(w - 26, lx)), py = Math.max(10, Math.min(h - 10, ly));
      g.strokeText(tx, px, py); g.fillStyle = c; g.fillText(tx, px, py);
    }
  };
  R.radar.forEach((a, k) => { const age = sim.t - sim.radT[k]; if (age <= R.stale) pfan(a, sim.radD[k], 4 * NAV.D2R, 1 - age / R.stale * 0.7, k === k0, k === k0); });
  pfan(R.side[0], sim.side[0], R.cone, 1, true, ph.i === 0); pfan(R.side[1], sim.side[1], R.cone, 1, true, ph.i === 4);
  paintRobot(g, cx, cy, Math.PI / 2, s * 2.2, col[ALG[st.algo].c], 1, 0.5 + 0.5 * Math.sin(now / 200), R.radar[k0]);
  for (let i = 0; i < 5; i++) {
    const d = sRead(sim, i), te = 2 * Math.min(d, NAV.ROBOT.range) / 343 * 1e6;
    $('sd' + i).textContent = d >= NAV.ROBOT.range ? (isTof(i) ? '> 1,8' : '> 4') : fmt(d);
    $('st' + i).textContent = isTof(i) ? (lang === 'kk' ? 'лазер' : 'лазер') : d >= NAV.ROBOT.range ? '> 23 300' : Math.round(te).toLocaleString('ru-RU');
    $('ss' + i).textContent = SDEG[i] + (i >= 1 && i <= 3 ? ' · ' + I18N[lang].lv_radar_t : '') + ' · ' + sensorState(d);
    const m = $('sm' + i); m.style.width = (Math.min(d, 4) / 4 * 100) + '%'; m.style.background = sonarColor(d);
    $('sr' + i).classList.toggle('fire', i === ph.i);
  }
  // TRIG / ECHO уақыт диаграммасы
  const tw = fit(tgcv, tgctx), G = tgctx, W2 = tw.w, H2 = tw.h; G.clearRect(0, 0, W2, H2);
  const pi = isTof(ph.i) ? (sim.slotI === 0 ? 4 : 0) : ph.i;   // TRIG/ECHO диаграммасы тек HC-SR04 үшін
  const d = sRead(sim, pi), far = d >= NAV.ROBOT.range, te = 2 * Math.min(d, NAV.ROBOT.range) / 343 * 1e6;
  const L = 58, Rr = W2 - 12, Tmax = 25000, xs = v => L + v / Tmax * (Rr - L), prog = ph.p;
  G.font = '600 13px Archivo, system-ui, sans-serif'; G.textBaseline = 'middle';
  const rowT = 42, rowE = 74, hi = 14, cur = prog * Tmax;
  G.fillStyle = col['--ink']; G.textAlign = 'left';
  G.fillText(far ? `${I18N[lang].s_dir[pi]}: > 4 м` : t('tg_cap', { s: I18N[lang].s_dir[pi], t: Math.round(te).toLocaleString('ru-RU'), d: fmt(d) }), 10, 13);
  G.fillStyle = col['--mut']; G.fillText(t('tg_trig'), 10, rowT - 6); G.fillText(t('tg_echo'), 10, rowE - 6);
  const wave = (y, x0, x1, c) => {
    G.strokeStyle = c; G.lineWidth = 2.5; G.lineJoin = 'round'; G.beginPath(); G.moveTo(L, y);
    const e = xs(Math.min(cur, Tmax));
    if (x0 !== null && cur > x0) {
      const a = xs(x0), b = xs(Math.min(x1, cur));
      G.lineTo(a, y); G.lineTo(a, y - hi); G.lineTo(b, y - hi);
      if (cur >= x1) { G.lineTo(b, y); G.lineTo(e, y); }
    } else G.lineTo(e, y);
    G.stroke();
  };
  wave(rowT, 0, 700, col['--ink']);
  wave(rowE, far ? null : 700, 700 + te, col['--sig']);
  G.strokeStyle = col['--line']; G.lineWidth = 1; G.beginPath(); G.moveTo(L, H2 - 16); G.lineTo(Rr, H2 - 16); G.stroke();
  G.fillStyle = col['--mut']; G.textAlign = 'left'; G.fillText('0', L, H2 - 7); G.textAlign = 'center'; G.fillText('12,5 мс', (L + Rr) / 2, H2 - 7); G.textAlign = 'right'; G.fillText('25 мс', Rr, H2 - 7);
}

/* ===== робот құрған карта ===== */
const mcv = $('mcv'), mctx = mcv.getContext('2d');
let hatch = null;
function drawMapPanel() {
  const sim = st.sim; if (!sim) return;
  const { w, h } = fit(mcv, mctx), g = mctx, keep = [S, OX, OY];
  setFull(w, h);
  if (!hatch) { const p = document.createElement('canvas'); p.width = p.height = 8; const q = p.getContext('2d'); q.fillStyle = col['--floor']; q.fillRect(0, 0, 8, 8); q.strokeStyle = col['--grid']; q.lineWidth = 2; q.beginPath(); q.moveTo(-2, 10); q.lineTo(10, -2); q.stroke(); hatch = g.createPattern(p, 'repeat'); }
  g.fillStyle = hatch; g.fillRect(0, 0, w, h);
  const gs = sim.gs, cw = gs * S + .6;
  for (let cy = 0; cy < sim.gh; cy++) for (let cx = 0; cx < sim.gw; cx++) {
    const k = cy * sim.gw + cx; if (!sim.seen[k]) continue;
    const c = sim.grid[k];
    g.fillStyle = c >= 3 ? ac() : col['--bg']; g.globalAlpha = c >= 3 ? 0.45 + 0.55 * c / 15 : 1;
    g.fillRect(X(cx * gs), Y((cy + 1) * gs), cw, cw);
  }
  g.globalAlpha = 1;
  g.strokeStyle = col['--ink']; g.lineWidth = 1.5;
  sim.static.forEach((o, i) => { if (i < 4) return; g.beginPath(); if (o.t === 'r') g.rect(X(o.x0), Y(o.y1), (o.x1 - o.x0) * S, (o.y1 - o.y0) * S); else g.arc(X(o.x), Y(o.y), o.r * S, 0, 7); g.stroke(); });
  g.strokeRect(X(0.1), Y(NAV.H - 0.1), (NAV.W - 0.2) * S, (NAV.H - 0.2) * S);
  if (sim.trail.length > 1) { g.strokeStyle = alpha(col['--ink'], 0.5); g.lineWidth = 1.5; g.setLineDash([3, 3]); g.beginPath(); sim.trail.forEach(([x, y], i) => i ? g.lineTo(X(x), Y(y)) : g.moveTo(X(x), Y(y))); g.stroke(); g.setLineDash([]); }
  paintRobot(g, X(sim.rb.x), Y(sim.rb.y), sim.rb.th, S * 1.6, ac());
  const m = sim.mapIoU(); let occ = 0; for (const c of sim.grid) if (c >= 3) occ++;
  $('m_iou').innerHTML = fmt(m.iou, 1) + '<em>%</em>'; $('m_cov').innerHTML = fmt(m.cover, 1) + '<em>%</em>'; $('m_occ').textContent = occ;
  [S, OX, OY] = keep;
}

/* ===== мониторинг ===== */
const acv = $('acv'), actx = acv.getContext('2d'), tcv = $('tcv'), tctx = tcv.getContext('2d');
let logN = -1;
function mon() {
  const sim = st.sim, r = sim.rb, M = sim.metrics(), dg = Math.hypot(sim.goal.x - r.x, sim.goal.y - r.y), cl = Math.max(0, sim.clearance(r.x, r.y));
  $('hAlgo').textContent = ALG[st.algo].name + ' · ' + (st.dyn ? t('m_dynamic') : t('m_static')) + ' · ' + t(st.map + 'n');
  $('hAlgo').style.setProperty('--c', `var(${ALG[st.algo].c})`);
  $('hT').textContent = 't = ' + fmt(sim.t, 1) + ' с'; $('hD').textContent = 'L = ' + fmt(M.L) + ' м';
  const set = (id, v, u) => { $(id).innerHTML = v + (u ? `<em>${u}</em>` : ''); };
  set('k_dg', fmt(dg), 'м'); set('k_cl', fmt(cl), 'м'); $('kc').classList.toggle('warn', cl < 0.12);
  set('k_v', fmt(r.v), 'м/с'); set('k_w', fmt(r.w), 'рад/с'); set('k_L', fmt(M.L), 'м'); set('k_nc', M.Nc, '');
  set('k_tp', fmt(M.tp, 3), 'мс'); set('k_E', fmt(M.E, 0), 'Дж');
  $('k_wl').textContent = fmt(r.wl, 1); $('k_wr').textContent = fmt(r.wr, 1); $('k_dmin').textContent = fmt(M.dmin);
  $('aNote').textContent = sim.note ? tev(sim.note.k, sim.note.a) : '';
  if (sim.events.length !== logN) {
    logN = sim.events.length;
    $('log').innerHTML = sim.events.slice(-30).reverse().map(e => `<li><time>${fmt(e.t, 1)}</time><span class="${e.kind}">${esc(tev(e.k, e.a))}</span></li>`).join('') || `<li><time>0,0</time><span>${t('log_empty')}</span></li>`;
  }
  if (sim.done && st.running) { st.running = false; setPlay(); bannerUpd(); drawMapPanel(); }
  drawAlgo(); drawTime();
}
function drawAlgo() {
  const { w, h } = fit(acv, actx), g = actx, sim = st.sim, V = sim.viz || {}, a = st.algo;
  g.clearRect(0, 0, w, h); g.font = '600 13px Archivo, system-ui, sans-serif'; g.textBaseline = 'middle';
  $('aTitle').innerHTML = t('a_' + a);
  if (a === 'apf') {
    const cx = w * 0.3, cy = h / 2, R = Math.max(4, Math.min(cx, cy) - 12);
    g.strokeStyle = col['--line']; g.lineWidth = 1; for (const k of [0.5, 1]) { g.beginPath(); g.arc(cx, cy, R * k, 0, 7); g.stroke(); }
    g.beginPath(); g.moveTo(cx - R, cy); g.lineTo(cx + R, cy); g.moveTo(cx, cy - R); g.lineTo(cx, cy + R); g.stroke();
    if (V.F) {
      const m = Math.max(1.6, Math.hypot(V.Fa.x, V.Fa.y), Math.hypot(V.Fr.x, V.Fr.y), Math.hypot(V.F.x, V.F.y)), k = R / m;
      arrow(g, cx, cy, V.Fa.x * k, -V.Fa.y * k, col['--apf'], 3); arrow(g, cx, cy, V.Fr.x * k, -V.Fr.y * k, col['--bad'], 3); arrow(g, cx, cy, V.F.x * k, -V.F.y * k, col['--ink'], 4);
      [['F_att', Math.hypot(V.Fa.x, V.Fa.y), col['--apf']], ['F_rep', Math.hypot(V.Fr.x, V.Fr.y), col['--bad']], ['F', Math.hypot(V.F.x, V.F.y), col['--ink']]].forEach(([tx, v, c], i) => {
        const y = 24 + i * 26, x = w * 0.6; g.fillStyle = c; g.fillRect(x, y - 6, 14, 12); g.fillStyle = col['--ink']; g.textAlign = 'left'; g.fillText(`|${tx}| = ${fmt(v)}`, x + 20, y);
      });
      g.fillStyle = V.trapped ? col['--bad'] : col['--mut']; g.textAlign = 'left'; g.fillText(V.escape ? t('apf_escm') : V.trapped ? t('apf_lmin') : t('apf_field'), w * 0.6, 24 + 3 * 26);
    }
  } else if (a === 'vfh') {
    const L = 8, B = h - 20, T = 10, n = 72, bw = (w - L * 2) / n;
    if (V.h) {
      const top = V.tau * 2.5;
      for (let k = 0; k < n; k++) {
        const v = Math.min(V.h[k], top) / top * (B - T), free = V.h[k] < V.tau;
        g.fillStyle = free ? col['--vfh'] : col['--bad']; g.globalAlpha = free ? 0.6 : 0.9;
        g.fillRect(L + k * bw + .5, B - v, Math.max(1, bw - 1), v);
      }
      g.globalAlpha = 1;
      const ty = B - V.tau / top * (B - T); g.strokeStyle = col['--ink']; g.setLineDash([5, 4]); g.lineWidth = 1.5; g.beginPath(); g.moveTo(L, ty); g.lineTo(w - L, ty); g.stroke(); g.setLineDash([]);
      g.fillStyle = col['--ink']; g.textAlign = 'right'; g.fillText('τ', w - L, ty - 9);
      const mk = (k, c, tx) => { if (k == null) return; const x = L + (k + .5) * bw; g.strokeStyle = c; g.lineWidth = 2; g.beginPath(); g.moveTo(x, T); g.lineTo(x, B); g.stroke(); g.fillStyle = c; g.textAlign = k > n / 2 ? 'right' : 'left'; g.fillText(tx, x + (k > n / 2 ? -4 : 4), T + 6); };
      mk(V.kt, col['--sig'], 'k_t'); mk(V.ks, col['--ink'], 'k_s');
    }
    g.fillStyle = col['--mut']; g.textAlign = 'left'; g.fillText('0°', L, h - 8); g.textAlign = 'center'; g.fillText('180°', w / 2, h - 8); g.textAlign = 'right'; g.fillText('355°', w - L, h - 8);
  } else {
    const b = sim.bs, mode = b.mode, bw = Math.min(150, w * 0.34), x2 = w - bw - 4, bx = (x, tx, on) => {
      g.fillStyle = on ? col['--bug'] : col['--bg']; g.strokeStyle = on ? col['--bug'] : col['--line']; g.lineWidth = 2;
      g.beginPath(); g.roundRect(x, 28, bw, 46, 10); g.fill(); g.stroke();
      g.fillStyle = on ? '#1a1206' : col['--ink']; g.textAlign = 'center'; g.fillText(tx[0], x + bw / 2, 43); g.fillText(tx[1], x + bw / 2, 61);
    };
    bx(4, ['GOAL', t('bug_b1')], mode === 'GOAL'); bx(x2, ['FOLLOW', t('bug_b2')], mode === 'FOLLOW');
    arrow(g, bw + 10, 42, x2 - bw - 16, 0, col['--mut'], 2); arrow(g, x2 - 6, 62, -(x2 - bw - 16), 0, col['--mut'], 2);
    g.fillStyle = col['--mut']; g.textAlign = 'center'; g.fillText(t('bug_a1'), w / 2, 12); g.fillText(t('bug_a2'), w / 2, 90);
    g.fillStyle = col['--ink']; g.textAlign = 'left';
    g.fillText(t('bug_cnt', { h: b.hits.length, l: b.leaves.length }), 4, 116);
    g.fillText(b.hit ? t('bug_dh', { d: b.dHit }) : t('bug_none'), 4, 138);
  }
}
function drawTime() {
  const { w, h } = fit(tcv, tctx), g = tctx, Hs = st.sim.hist; g.clearRect(0, 0, w, h);
  const L = 30, B = h - 18, T = 6, tm = Math.max(10, Hs.length ? Hs[Hs.length - 1].t : 0), ym = Math.max(1, st.sim.Ldirect);
  g.strokeStyle = col['--line']; g.lineWidth = 1; g.fillStyle = col['--mut']; g.font = '13px Archivo, system-ui, sans-serif'; g.textAlign = 'right'; g.textBaseline = 'middle';
  for (const v of [0, ym / 2, ym]) { const y = B - v / ym * (B - T); g.beginPath(); g.moveTo(L, y); g.lineTo(w, y); g.stroke(); g.fillText(fmt(v, 0), L - 4, y); }
  g.textAlign = 'left'; g.fillText('0 с', L, h - 6); g.textAlign = 'right'; g.fillText(fmt(tm, 0) + ' с', w - 2, h - 6);
  const line = (k, c, wd) => { g.strokeStyle = c; g.lineWidth = wd; g.beginPath(); Hs.forEach((p, i) => { const x = L + p.t / tm * (w - L - 4), y = B - Math.min(p[k], ym) / ym * (B - T); i ? g.lineTo(x, y) : g.moveTo(x, y); }); g.stroke(); };
  if (Hs.length > 1) { line('dg', col['--ink'], 2); line('dmin', col['--bad'], 1.5); }
}

/* ===== цикл ===== */
let last = performance.now(), frame = 0, acc = 0;
function loop(now) {
  const dt = Math.min(0.1, (now - last) / 1000); last = now; frame++;
  if (st.running && !st.sim.done) {
    acc += dt * st.speed;
    while (acc >= st.sim.dt && !st.sim.done) { st.sim.step(); acc -= st.sim.dt; }
    trackMovers();
    if (frame % 3 === 0 || st.sim.done) mon();
    if (frame % 12 === 0) drawMapPanel();
  } else acc = 0;
  draw(now); drawSensors(now);
  requestAnimationFrame(loop);
}

/* ===== салыстыру ===== */
const C = { map: 'S1', dyn: false, res: null, all: null };
segBind('cMap', 'map', v => { C.map = v; });
segBind('cMode', 'dyn', v => { C.dyn = v === '1'; });
$('p_runs').addEventListener('input', e => { $('o_runs').textContent = e.target.value; });
$('o_runs').textContent = $('p_runs').value;
const MET = [['Rs', 'R<sub>s</sub>, %', 0, 1], ['T', 'T, с', 1, -1], ['L', 'L, м', 2, -1], ['eta', 'η<sub>L</sub>, %', 0, 1], ['dmin', 'd<sub>min</sub>, м', 2, 1], ['Nc', 'N<sub>c</sub>', 1, -1], ['eg', 'e<sub>g</sub>, м', 2, -1], ['iou', 'IoU, %', 1, 1], ['tp', 't<sub>p</sub>, мс', 3, -1], ['E', 'E, Дж', 0, -1]];
function runBatch(jobs, onDone) {
  const out = []; let i = 0; const btns = [$('runCmp'), $('runAll')]; btns.forEach(b => b.disabled = true);
  const tick = () => {
    const t0 = performance.now();
    while (i < jobs.length && performance.now() - t0 < 40) { const j = jobs[i++]; out.push(Object.assign({}, j, NAV.runHeadless(Object.assign({ params: st.p }, j)))); }
    $('prog').style.width = (i / jobs.length * 100) + '%'; $('progTxt').textContent = t('prog', { i, n: jobs.length });
    if (i < jobs.length) setTimeout(tick, 0); else { btns.forEach(b => b.disabled = false); $('progTxt').textContent = t('done', { n: jobs.length }); onDone(out); }
  };
  tick();
}
function agg(rows) {
  const ok = rows.filter(r => r.success), src = ok.length ? ok : rows, mean = (k, a = src) => a.reduce((s, r) => s + r[k], 0) / a.length;
  return { Rs: ok.length / rows.length * 100, T: mean('T'), L: mean('L'), eta: mean('eta'), dmin: mean('dmin', rows), Nc: mean('Nc', rows), eg: mean('eg', rows), iou: mean('iou', rows), tp: mean('tp', rows), E: mean('E'), n: rows.length, nok: ok.length };
}
function toCsv(rows) {
  const head = 'scenario,mode,algorithm,run,success,T_s,L_m,eta_pct,dmin_m,Nc,eg_m,IoU_pct,tp_ms,E_J,reason';
  return head + '\n' + rows.map(r => [r.map, r.dynamic ? 'dynamic' : 'static', ALG[r.algo].name, r.seed, r.success ? 1 : 0, r.T.toFixed(2), r.L.toFixed(3), r.eta.toFixed(1), r.dmin.toFixed(3), r.Nc, r.eg.toFixed(3), r.iou.toFixed(1), r.tp.toFixed(4), r.E.toFixed(1), '"' + tev(r.reason, r.reasonArgs).replace(/"/g, "'") + '"'].join(',')).join('\n');
}
$('runCmp').addEventListener('click', () => {
  const N = +$('p_runs').value, jobs = [];
  for (const algo of ['apf', 'vfh', 'bug']) for (let s = 1; s <= N; s++) jobs.push({ map: C.map, dynamic: C.dyn, algo, seed: s });
  runBatch(jobs, out => { C.res = { map: C.map, dyn: C.dyn, rows: out }; $('copyCsv').disabled = false; renderCmp(); drawTraj(); });
});
$('runAll').addEventListener('click', () => {
  const N = +$('p_runs').value, jobs = [];
  for (const map of ['S1', 'S2', 'S3']) for (const dynamic of [false, true]) for (const algo of ['apf', 'vfh', 'bug']) for (let s = 1; s <= N; s++) jobs.push({ map, dynamic, algo, seed: s });
  runBatch(jobs, out => { C.all = out; $('copyCsv').disabled = false; renderAll(); C.res = { map: C.map, dyn: C.dyn, rows: out.filter(r => r.map === C.map && r.dynamic === C.dyn) }; renderCmp(); drawTraj(); });
});
$('copyCsv').addEventListener('click', async () => {
  const csv = toCsv(C.all || (C.res ? C.res.rows : []));
  try { await navigator.clipboard.writeText(csv); $('progTxt').textContent = t('copied'); }
  catch (e) { const ta = $('csvBox'); ta.hidden = false; ta.value = csv; ta.select(); $('progTxt').textContent = t('copyfail'); }
});
function renderCmp() {
  const R = C.res; if (!R) return;
  $('cTitle').innerHTML = t('res_title', { m: t(R.map + 'n'), mode: R.dyn ? t('m_dynamic') : t('m_static'), n: R.rows.length / 3 });
  const A = {}; for (const a of ['apf', 'vfh', 'bug']) A[a] = agg(R.rows.filter(r => r.algo === a));
  $('cTable').tHead.innerHTML = `<tr><th>${t('metric')}</th>` + ['apf', 'vfh', 'bug'].map(a => `<th><span class="dot" style="background:var(${ALG[a].c})"></span>${ALG[a].name}</th>`).join('') + '</tr>';
  $('cTable').tBodies[0].innerHTML = MET.map(([k, lab, d, dir]) => {
    const vals = ['apf', 'vfh', 'bug'].map(a => A[a][k]), best = dir > 0 ? Math.max(...vals) : Math.min(...vals);
    return `<tr><td>${lab}</td>` + vals.map(v => `<td class="${Math.abs(v - best) < 1e-9 ? 'best' : ''}">${fmt(v, d)}</td>`).join('') + '</tr>';
  }).join('');
  $('cBars').innerHTML = [['Rs', 'b_rs', 0], ['T', 'b_t', 1], ['L', 'b_l', 1], ['dmin', 'b_d', 2]].map(([k, lab, d]) => {
    const mx = Math.max(...['apf', 'vfh', 'bug'].map(a => A[a][k]), 1e-9);
    return `<div><b style="font-size:14px">${t(lab)}</b>` + ['apf', 'vfh', 'bug'].map(a => `<div class="bar" style="--c:var(${ALG[a].c})"><span>${ALG[a].name}</span><span><i style="width:${A[a][k] / mx * 100}%"></i></span><span>${fmt(A[a][k], d)}</span></div>`).join('') + '</div>';
  }).join('');
}
function renderAll() {
  if (!C.all) return;
  $('allPanel').hidden = false;
  $('allTable').tHead.innerHTML = `<tr><th>${t('all_s')}</th><th style="text-align:left">${t('all_e')}</th>` + ['apf', 'vfh', 'bug'].map(a => `<th>${ALG[a].name} R<sub>s</sub></th><th>${ALG[a].name} T</th>`).join('') + '</tr>';
  const rows = [];
  for (const map of ['S1', 'S2', 'S3']) for (const dyn of [false, true]) {
    const cells = ['apf', 'vfh', 'bug'].map(a => { const g = agg(C.all.filter(r => r.map === map && r.dynamic === dyn && r.algo === a)); return `<td>${fmt(g.Rs, 0)} %</td><td>${g.nok ? fmt(g.T, 1) + ' с' : '–'}</td>`; }).join('');
    rows.push(`<tr><td>${t(map + 'n')}</td><td style="text-align:left">${dyn ? t('m_dynamic') : t('m_static')}</td>${cells}</tr>`);
  }
  $('allTable').tBodies[0].innerHTML = rows.join('');
}
const trcv = $('trcv'), trctx = trcv.getContext('2d');
function drawTraj() {
  const { w, h } = fit(trcv, trctx), g = trctx, keep = [S, OX, OY];
  setFull(w, h);
  const R = C.res, ref = new NAV.Sim({ map: R ? R.map : C.map, dynamic: R ? R.dyn : false, algo: 'apf', seed: 1 });
  drawFloor(g, ref, w, h, true); drawMarks(g, ref, 0);
  if (ref.movers.length) { g.setLineDash([3, 4]); g.strokeStyle = col['--mov']; g.lineWidth = 2; for (const m of ref.movers) { g.beginPath(); g.moveTo(X(m.a.x), Y(m.a.y)); g.lineTo(X(m.b.x), Y(m.b.y)); g.stroke(); } g.setLineDash([]); }
  if (R) for (const a of ['apf', 'vfh', 'bug']) {
    const r = R.rows.find(x => x.algo === a && x.seed === 1) || R.rows.find(x => x.algo === a); if (!r) continue;
    g.strokeStyle = col[ALG[a].c]; g.lineWidth = 3; g.lineJoin = 'round'; g.beginPath(); r.trail.forEach(([x, y], i) => i ? g.lineTo(X(x), Y(y)) : g.moveTo(X(x), Y(y))); g.stroke();
    if (!r.success) { const [x, y] = r.trail[r.trail.length - 1]; g.beginPath(); g.arc(X(x), Y(y), 9, 0, 7); g.stroke(); }
  }
  [S, OX, OY] = keep;
}

/* ===== іске қосу ===== */
const ro = new ResizeObserver(() => { if (st.sim) { mon(); drawMapPanel(); drawTraj(); } });
ro.observe($('world')); ro.observe(acv); ro.observe(mcv); ro.observe(trcv);
function boot() {
  readColors(); syncCommon(); reset(); applyLang(); drawTraj(); requestAnimationFrame(loop);
  const re = () => { readColors(); mon(); drawMapPanel(); drawTraj(); };
  matchMedia('(prefers-color-scheme: dark)').addEventListener('change', re);
  new MutationObserver(re).observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });
}
let booted = false; const once = () => { if (!booted) { booted = true; boot(); } };
if (document.fonts && document.fonts.ready) { document.fonts.ready.then(once); setTimeout(once, 1500); } else once();
}
