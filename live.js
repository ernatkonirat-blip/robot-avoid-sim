/* Нақты роботты басқару: MQTT (wss) немесе Web Serial арқылы. Протокол — JSON жолдары (robot_v15.ino) */
{
const $ = id => document.getElementById(id);
const L = () => (document.documentElement.lang === 'ru' ? 'ru' : 'kk');
const D = () => I18N[L()];
const fmt = (v, d = 2) => (isFinite(v) ? Number(v) : 0).toFixed(d).replace('.', ',');
const fill = (s, a = {}) => String(s).replace(/\{(\w+)\}/g, (_, k) => { const v = a[k]; return typeof v === 'number' ? (Number.isInteger(v) ? String(v) : fmt(v, Math.abs(v) >= 100 ? 0 : k === 'c' ? 1 : 2)) : (v ?? ''); });
const t = (k, a) => fill(D()[k] ?? k, a);
const esc = s => String(s).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' })[c]);
const SA = [-90, -45, 0, 45, 90];
const RA = [-60, -45, -30, -15, 0, 15, 30, 45, 60];   // радар бағыттары
const hasRadar = d => Array.isArray(d.rb);
// Физикалық сәулелер: [бұрыш, қашықтық]. Радары бар прошивкада — бүйірлер, артқы және радардың ағымдағы сәулесі.
function beams(d) {
  if (!hasRadar(d)) return d.s.map((v, i) => [SA[i], v]);
  const b = [[-90, d.s[0]], [90, d.s[4]], [180, d.rr]], k = RA.indexOf(d.ra);
  if (d.cfg && d.cfg.radar === 0) b.push([0, d.s[2]]); else if (k >= 0) b.push([d.ra, d.rb[k]]);
  return b;
}
const ALGC = { apf: '--apf', vfh: '--vfh', bug: '--bug' };
const LEDC = { o: '#3a3d42', b: '#3b82f6', g: '#22c55e', y: '#facc15', r: '#ef4444', w: '#ffffff', c: '#22d3ee', m: '#d946ef' };
const PAR = {
  apf: [['katt', 0.3, 2, 0.05], ['krep', 0.03, 0.6, 0.01], ['d0', 0.2, 1.0, 0.05], ['escape']],
  vfh: [['tau', 1, 8, 0.1], ['win', 0.8, 2.5, 0.1], ['smax', 6, 24, 1], ['safety', 0, 0.2, 0.01]],
  bug: [['dw', 0.18, 0.45, 0.01], ['dhit', 0.25, 0.7, 0.01], ['tangent']]
};

const S = { tr: 'ble', conn: false, robot: false, tel: null, lastTel: 0, algo: 'apf', pick: 'goal', wps: [], trail: [], pts: [], evN: -1, tstN: -1, log: [], view: { cx: 1, cy: 0, half: 3 }, autoFit: true, spd: 50, md: 'goal', map: null, obs: [] };
try { const id = localStorage.getItem('v15rid'); if (id) $('lvId').value = id; const b = localStorage.getItem('v15broker'); if (b) $('lvBroker').value = b; } catch (e) {}

/* ===== транспорт ===== */
let mq = null, port = null, reader = null, writer = null, pingT = null;
/* ---- Bluetooth LE (Nordic UART) ---- */
const NUS = { svc: '6e400001-b5a3-f393-e0a9-e50e24dcca9e', rx: '6e400002-b5a3-f393-e0a9-e50e24dcca9e', tx: '6e400003-b5a3-f393-e0a9-e50e24dcca9e' };
let bleDev = null, bleRx = null, bleTx = null, bleBuf = '', bleWant = false, bleRetry = null, bleDelay = 700, bleQ = Promise.resolve(), bleQn = 0, bleWasOn = false;
function bleWrite(str) {
  if (!bleRx) return;
  const isDrive = str.startsWith('{"c":"drive"');
  if (isDrive && bleQn > 2) return;                       // баяу болса, ескі қозғалыс командасын тастау
  bleQn++;
  bleQ = bleQ.then(() => bleRx.writeValueWithResponse(new TextEncoder().encode(str))).catch(() => {}).then(() => { bleQn--; });
}
function onBleData(e) {
  bleBuf += new TextDecoder().decode(e.target.value);
  let i; while ((i = bleBuf.indexOf('\n')) >= 0) {
    const line = bleBuf.slice(0, i).trim(); bleBuf = bleBuf.slice(i + 1);
    if (line[0] === '{') { try { route(JSON.parse(line)); } catch (er) {} }
  }
  if (bleBuf.length > 8000) bleBuf = '';
}
async function bleOpen(dev) {
  const srv = await dev.gatt.connect();
  const svc = await srv.getPrimaryService(NUS.svc);
  bleRx = await svc.getCharacteristic(NUS.rx); bleTx = await svc.getCharacteristic(NUS.tx);
  bleTx.addEventListener('characteristicvaluechanged', onBleData);
  await bleTx.startNotifications();
  bleBuf = ''; bleDelay = 700; S.conn = true; connBtn(); status('lv_st_wait', 'wait');
  if (bleWasOn) addLog('reconn'); bleWasOn = true;
}
function bleScheduleRetry() {
  clearTimeout(bleRetry); if (!bleWant || !bleDev) return;
  status('lv_st_re', 'wait');
  bleRetry = setTimeout(async () => {
    try { await bleOpen(bleDev); } catch (e) { bleDelay = Math.min(bleDelay * 1.5, 4000); bleScheduleRetry(); }
  }, bleDelay);
}
function onBleDisc() {
  bleRx = bleTx = null; S.robot = false;
  if (bleWant) { addLog('disc'); bleScheduleRetry(); } else { S.conn = false; connBtn(); status('lv_st_off', ''); }
}
async function bleConnect() {
  if (!navigator.bluetooth) { status('lv_ble_no', 'bad'); return; }
  try {
    const dev = await navigator.bluetooth.requestDevice({ filters: [{ namePrefix: 'ROBOT-V15' }], optionalServices: [NUS.svc] });
    bleDev = dev; bleWant = true; bleWasOn = false;
    dev.addEventListener('gattserverdisconnected', onBleDisc);
    status('lv_st_wait', 'wait');
    try { localStorage.setItem('v15ble', dev.id); } catch (e) {}
    await bleOpen(dev);
  } catch (e) { if (bleDev && bleWant) bleScheduleRetry(); else status(e && e.name === 'NotFoundError' ? 'lv_st_off' : 'lv_st_err', e && e.name === 'NotFoundError' ? '' : 'bad'); }
}
async function bleAuto() {                                   // бет қайта ашылса: бұрын рұқсат берілген роботқа өзі қосылу
  if (!navigator.bluetooth || !navigator.bluetooth.getDevices) return;
  let id = null; try { id = localStorage.getItem('v15ble'); } catch (e) {}
  if (!id) return;
  try {
    const ds = await navigator.bluetooth.getDevices(), dev = ds.find(d => d.id === id); if (!dev) return;
    bleDev = dev; bleWant = true; bleWasOn = false; dev.addEventListener('gattserverdisconnected', onBleDisc);
    S.tr = 'ble'; status('lv_st_re', 'wait');
    try { await bleOpen(dev); } catch (e) {
      if (dev.watchAdvertisements) { dev.addEventListener('advertisementreceived', async () => { if (!S.conn) { try { await bleOpen(dev); } catch (er) { bleScheduleRetry(); } } }); try { await dev.watchAdvertisements(); } catch (er) {} }
      bleScheduleRetry();
    }
  } catch (e) {}
}

function send(o) {
  const s = JSON.stringify(o);
  if (S.tr === 'ble' && bleRx) bleWrite(s);
  else if (S.tr === 'mqtt' && mq && mq.connected) mq.publish(topic('cmd'), s);
  else if (S.tr === 'usb' && writer) writer.write(new TextEncoder().encode(s + '\n')).catch(() => {});
}
const rid = () => $('lvId').value.trim().toUpperCase();
const topic = k => `atu-v15/${rid()}/${k}`;
function loadMqtt() {
  return new Promise((ok, bad) => {
    if (window.mqtt) return ok();
    const sc = document.createElement('script'); sc.src = 'https://unpkg.com/mqtt@5.10.1/dist/mqtt.min.js';
    sc.onload = () => ok(); sc.onerror = () => bad(new Error('mqtt.js')); document.head.appendChild(sc);
  });
}
async function connect() {
  if (S.conn || bleWant) return disconnect();
  if (S.tr === 'ble') return bleConnect();
  if (S.tr === 'mqtt') {
    if (!/^V15-[0-9A-F]{6}$/.test(rid())) { status('lv_st_need', 'bad'); return; }
    try { localStorage.setItem('v15rid', rid()); localStorage.setItem('v15broker', $('lvBroker').value); } catch (e) {}
    status('lv_st_wait', 'wait');
    try { await loadMqtt(); } catch (e) { status('lv_st_err', 'bad'); return; }
    mq = window.mqtt.connect($('lvBroker').value, { clientId: 'web-' + Math.random().toString(16).slice(2, 10), clean: true, connectTimeout: 8000, reconnectPeriod: 3000 });
    mq.on('connect', () => { S.conn = true; mq.subscribe([topic('tel'), topic('st'), topic('map')]); status('lv_st_nor', 'wait'); connBtn(); });
    mq.on('message', (tp, msg) => {
      const s = msg.toString();
      if (tp.endsWith('/st')) { if (s === 'off') { S.robot = false; status('lv_st_nor', 'wait'); } return; }
      try { route(JSON.parse(s)); } catch (e) {}
    });
    mq.on('error', () => status('lv_st_err', 'bad'));
    mq.on('close', () => { if (S.conn) status('lv_st_wait', 'wait'); });
  } else {
    if (!('serial' in navigator)) { status('lv_usb_no', 'bad'); return; }
    try {
      port = await navigator.serial.requestPort();
      await port.open({ baudRate: 115200 });
      try { await port.setSignals({ dataTerminalReady: false, requestToSend: false }); } catch (e) {}
      writer = port.writable.getWriter(); S.conn = true; status('lv_st_wait', 'wait'); connBtn();
      pingT = setInterval(() => send({ c: 'ping' }), 2000); send({ c: 'ping' });
      readLoop();
    } catch (e) { status('lv_st_err', 'bad'); }
  }
}
async function readLoop() {
  const dec = new TextDecoder(); let buf = '';
  try {
    reader = port.readable.getReader();
    while (true) {
      const { value, done } = await reader.read(); if (done) break;
      buf += dec.decode(value, { stream: true });
      let i; while ((i = buf.indexOf('\n')) >= 0) {
        const line = buf.slice(0, i).trim(); buf = buf.slice(i + 1);
        if (line[0] === '@') { try { route(JSON.parse(line.slice(1))); } catch (e) {} }
      }
      if (buf.length > 8000) buf = '';
    }
  } catch (e) {}
  if (S.conn) disconnect();
}
async function disconnect() {
  S.conn = false; S.robot = false; clearInterval(pingT);
  bleWant = false; clearTimeout(bleRetry);
  if (bleDev) { try { bleDev.gatt.disconnect(); } catch (e) {} bleDev = null; bleRx = bleTx = null; }
  try { localStorage.removeItem('v15ble'); } catch (e) {}
  if (mq) { try { mq.end(true); } catch (e) {} mq = null; }
  if (reader) { try { await reader.cancel(); reader.releaseLock(); } catch (e) {} reader = null; }
  if (writer) { try { writer.releaseLock(); } catch (e) {} writer = null; }
  if (port) { try { await port.close(); } catch (e) {} port = null; }
  status('lv_st_off', ''); connBtn(); addLog('disc');
}
let stKey = 'lv_st_off', stCls = '', stArg = {};
function status(k, cls, a = {}) { stKey = k; stCls = cls; stArg = a; const el = $('lvSt'); el.textContent = t(k, a); el.style.borderColor = cls === 'ok' ? 'var(--ok)' : cls === 'bad' ? 'var(--bad)' : cls === 'wait' ? 'var(--sig)' : 'var(--line)'; }
function connBtn() { const on = S.conn || bleWant; $('lvConnT').textContent = on ? t('lv_disconnect') : t('lv_connect'); $('lvConn').className = on ? '' : 'go'; }
$('lvConn').addEventListener('click', connect);
$('lvTr').addEventListener('click', e => {
  const b = e.target.closest('button'); if (!b || S.conn || bleWant) return;
  for (const x of $('lvTr').children) x.setAttribute('aria-pressed', x === b);
  S.tr = b.dataset.tr; $('lvMq').hidden = S.tr !== 'mqtt'; $('lvUsbH').hidden = S.tr !== 'usb'; $('lvBleH').hidden = S.tr !== 'ble';
});
setInterval(() => { if (S.robot && performance.now() - S.lastTel > 3000) { S.robot = false; status(S.tr === 'ble' ? 'lv_st_re' : 'lv_st_nor', 'wait'); addLog('disc'); } }, 1000);

/* ===== телеметрия ===== */
function route(d) { if (d.map) onMap(d); else onTel(d); }
// Робот құрған карта: 2 бит/ұяшық (0 — зерттелмеген, 1 — бос, 2 — әлсіз, 3 — кедергі)
function decodeMap(d) {
  const raw = atob(d.map), n = d.n, cells = new Uint8Array(n * n);
  for (let i = 0; i < n * n; i++) { const by = raw.charCodeAt(i >> 2); cells[i] = (by >> (6 - 2 * (i & 3))) & 3; }
  return { n, gs: d.gs, o: d.o, cells };
}
function onMap(d) {
  S.mapRaw = { map: d.map, n: d.n, gs: d.gs, o: d.o };
  S.map = decodeMap(d);
  findObstacles(); render(); obsPanel();
}
// Кедергілерді анықтау: көршілес кедергі ұяшықтарын топтау (8-байланыс)
function findObstacles() { S.obs = obstaclesOf(S.map); }
function obstaclesOf(M) {
  if (!M) return []; const n = M.n, seen = new Uint8Array(n * n), out = [];
  for (let k = 0; k < n * n; k++) {
    if (M.cells[k] !== 3 || seen[k]) continue;
    const q = [k]; seen[k] = 1; let x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9, cnt = 0; const pts = [];
    while (q.length) {
      const c = q.pop(), cx = c % n, cy = (c / n) | 0; cnt++; pts.push(c);
      x0 = Math.min(x0, cx); x1 = Math.max(x1, cx); y0 = Math.min(y0, cy); y1 = Math.max(y1, cy);
      for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
        const nx = cx + dx, ny = cy + dy; if (nx < 0 || ny < 0 || nx >= n || ny >= n) continue;
        const nk = ny * n + nx; if (!seen[nk] && M.cells[nk] === 3) { seen[nk] = 1; q.push(nk); }
      }
    }
    if (cnt >= 2) out.push({ x0: x0 * M.gs - M.o, x1: (x1 + 1) * M.gs - M.o, y0: y0 * M.gs - M.o, y1: (y1 + 1) * M.gs - M.o, cnt, pts });
  }
  return out;
}
function obsPanel() {
  const d = S.tel, M = S.map;
  let free = 0; if (M) for (const c of M.cells) if (c) free++;
  $('lvArea').textContent = M ? fmt(free * M.gs * M.gs) + ' м²' : '–';
  $('lvNobs').textContent = S.obs.length;
  if (d && Array.isArray(d.ob) && !S.viewRun) {                       // роботтың өзі анықтаған кедергілер (нөмірі есінде сақталады)
    if (!d.ob.length) { $('lvObs').innerHTML = `<li><span>${t('lv_obs_none')}</span></li>`; return; }
    $('lvObs').innerHTML = d.ob.map(([id, x, y, len, wid, , dd]) => {
      let a = Math.atan2(y - d.y, x - d.x) * 180 / Math.PI - d.th; a = Math.round(((a + 540) % 360) - 180);
      return `<li${d.byp === id ? ' style="color:var(--sig);font-weight:700"' : ''}><span>${esc(t('lv_obs_item', { i: id, d: dd, a: a > 0 ? '+' + a : String(a), w: wid, h: len }))}</span></li>`;
    }).join('');
    return;
  }
  if (!S.obs.length) { $('lvObs').innerHTML = `<li><span>${t('lv_obs_none')}</span></li>`; return; }
  const rx = d ? d.x : 0, ry = d ? d.y : 0, th = d ? d.th : 0;
  const items = S.obs.map((o, i) => {
    let best = 1e9, bx = 0, by = 0;
    for (const c of o.pts) { const x = (c % M.n + 0.5) * M.gs - M.o, y = (((c / M.n) | 0) + 0.5) * M.gs - M.o, dd = Math.hypot(x - rx, y - ry); if (dd < best) { best = dd; bx = x; by = y; } }
    let a = Math.atan2(by - ry, bx - rx) * 180 / Math.PI - th; a = ((a + 540) % 360) - 180;
    o.dist = best; o.label = i + 1;
    return { i: i + 1, d: Math.max(0, best - 0.17), a: Math.round(a), w: o.x1 - o.x0, h: o.y1 - o.y0 };
  }).sort((p, q) => p.d - q.d).slice(0, 10);
  $('lvObs').innerHTML = items.map(o => `<li><span>${esc(t('lv_obs_item', { i: o.i, d: o.d, a: o.a > 0 ? '+' + o.a : String(o.a), w: o.w, h: o.h }))}</span></li>`).join('');
}
function onTel(d) {
  if (!S.robot) { S.robot = true; addLog('conn'); }
  S.lastTel = performance.now(); S.tel = d;
  status('lv_st_on', 'ok', { id: d.id });
  if (S.tr === 'usb' && d.id && !$('lvId').value) $('lvId').value = d.id;
  const last = S.trail[S.trail.length - 1];
  if (!last || Math.hypot(last[0] - d.x, last[1] - d.y) > 0.01) { S.trail.push([d.x, d.y]); if (S.trail.length > 5000) S.trail.shift(); }
  beams(d).forEach(([ang, v]) => {
    if (v > 0 && v < 2.5) {
      const a = (d.th + ang) * Math.PI / 180, x = d.x + Math.cos(a) * (0.11 + v), y = d.y + Math.sin(a) * (0.11 + v);
      if (!S.pts.slice(-12).some(q => Math.hypot(q[0] - x, q[1] - y) < 0.03)) { S.pts.push([x, y]); if (S.pts.length > 6000) S.pts.shift(); }
    }
  });
  const M = S.mission && S.mission.m;                                   // жүріс кезінде: L, d_min, қауіп аймағына кіру саны
  if (M) {
    const st = Math.hypot(d.x - M.px, d.y - M.py); if (st < 0.5) M.L += st; M.px = d.x; M.py = d.y;
    const dz = d.zd != null ? d.zd : Math.min(...d.s.filter(v => v > 0)) - 0.06; if (isFinite(dz)) M.dmin = Math.min(M.dmin, Math.max(0, dz));
    if (d.zn === 1 && M.zPrev !== 1) M.nz++; M.zPrev = d.zn;
    if (d.tp != null && (d.mode === 'AUTO' || d.mode === 'MAP')) { M.tpS = (M.tpS || 0) + d.tp; M.tpN = (M.tpN || 0) + 1; M.mem = d.mem; }
  }
  if (d.ev && d.ev.n !== S.evN) { if (S.evN >= 0 && d.ev.n > 0) { addLog(d.ev.k, d.ev.a, d.ev.b); onEvent(d.ev.k, d.ev.a, d.ev.b, d); } S.evN = d.ev.n; }
  if (d.tst && d.tst[0] !== S.tstN) { S.tstN = d.tst[0]; showTst(); }
  if ((d.mode === 'AUTO' || d.mode === 'MAP') && d.algo !== S.algo) { S.algo = d.algo; buildPar(); }
  if (Array.isArray(d.ob) && (!S.obsMs || performance.now() - S.obsMs > 900)) { S.obsMs = performance.now(); obsPanel(); }
  syncCfg(d); render(); $('lvEmpty').hidden = true;
}
function showTst() {
  const d = S.tel; if (!d || !d.tst || !d.tst[0]) { $('lvTst').textContent = ''; return; }
  const [, k, a, b, c] = d.tst;
  $('lvTst').textContent = k === 1 ? t('lv_tst1', { a, b, c }) : t('lv_tst2', { a, b, c });
}
function addLog(k, a, b) {
  const tm = new Date().toLocaleTimeString('ru-RU', { hour: '2-digit', minute: '2-digit', second: '2-digit' });
  S.log.unshift({ tm, k, a, b }); if (S.log.length > 40) S.log.pop(); drawLog();
}
function drawLog() {
  const E = D().lv_ev;
  $('lvLog').innerHTML = S.log.map(e => {
    const cls = ['done', 'wp', 'leave', 'esc_end', 'conn', 'saved', 'map_done', 'reconn'].includes(e.k) ? 'ok' : ['stuck', 'timeout', 'nopath', 'guard', 'disc'].includes(e.k) ? 'err' : ['lm', 'lost', 'retH', 'esc', 'obs'].includes(e.k) ? 'warn' : '';
    const AN = ['APF', 'VFH+', S.tel && S.tel.par && S.tel.par.tangent === 0 ? 'Bug2' : 'TangentBug'];
    const a2 = e.k === 'obs' ? { s: D().s_dir[Math.round(e.a)] || '', b: e.b } : e.k === 'start' ? { a: e.a, m: AN[Math.round(e.b)] || '' } : e.k === 'algo' ? { m: AN[Math.round(e.a)] || '' } : e.k === 'sit' ? { s: D().sit[['free', 'small', 'wall', 'gap', 'gapX', 'trap', 'move'][Math.round(e.a)]] || '', g: e.b > 0 ? ` (${fmt(e.b, 2)} м)` : '' } : { a: e.a, b: e.b };
    return `<li><time style="width:auto">${e.tm}</time><span class="${cls}">${esc(fill(E[e.k] || e.k, a2))}</span></li>`;
  }).join('');
}
function syncCfg(d) {
  if (!d.cfg) return;
  S.cfg = d.cfg;
  if (document.activeElement !== $('lvLink')) $('lvLink').value = String(d.cfg.link || 0);
  for (const c of document.querySelectorAll('[data-cfg]')) if (document.activeElement !== c) c.checked = !!d.cfg[c.dataset.cfg];
  for (const c of document.querySelectorAll('[data-num]')) if (document.activeElement !== c) c.value = d.cfg[c.dataset.num];
  if (d.par) for (const [k] of PAR[S.algo]) { const el = $('lp_' + k), o = $('lpo_' + k); if (el && document.activeElement !== el) { if (el.type === 'checkbox') el.checked = !!d.par[k]; else { el.value = d.par[k]; if (o) o.textContent = d.par[k]; } } }
  const vm = $('lp_vmax'); if (vm && d.par && document.activeElement !== vm) { vm.value = d.par.vmax; $('lpo_vmax').textContent = d.par.vmax; }
}

/* ===== бағыттарды тексеру шебері ===== */
const WZ = { st: 'idle', g: '' };
function wzSet(st) { WZ.st = st; wzDraw(); }
function wzDraw() {
  const T = $('lvWzT'), B = $('lvWzB'), btn = (k, f, cls = '') => { const b = document.createElement('button'); b.textContent = t(k); if (cls) b.className = cls; b.onclick = f; return b; };
  B.innerHTML = '';
  const map = { idle: 'lv_wz_0', wf: 'lv_wz_wait', wl: 'lv_wz_wait', wg: 'lv_wz_wait', q1: 'lv_wz_q1', q2: 'lv_wz_q2' };
  if (WZ.st === 'done') { T.textContent = t('lv_wz_ok', { g: WZ.g }); B.append(btn('lv_wz_again', wzStart)); return; }
  T.textContent = (WZ.note ? WZ.note + ' ' : '') + t(map[WZ.st] || 'lv_wz_0');
  if (WZ.st === 'idle') B.append(btn('lv_wz_go', wzStart, 'go'));
  if (WZ.st === 'q1') { B.append(btn('lv_wz_yes', () => { WZ.note = ''; wzSet('wl'); send({ c: 'probe', k: 'l' }); }, 'go'), btn('lv_wz_no', () => wzFix(['invL', 'invR'], 'wf', 'f'))); }
  if (WZ.st === 'q2') { B.append(btn('lv_wz_yes', () => { WZ.note = ''; wzSet('wg'); send({ c: 'probe', k: 'g' }); }, 'go'), btn('lv_wz_no', () => wzFix(['swapLR'], 'wl', 'l'))); }
}
function wzStart() { if (!S.robot) { WZ.note = t('lv_wz_conn'); wzSet('idle'); return; } WZ.note = ''; wzSet('wf'); send({ c: 'probe', k: 'f' }); }
function wzFix(keys, st, probe) {
  const c = S.cfg || {};
  for (const k of keys) send({ c: 'set', k, v: c[k] ? 0 : 1 });
  WZ.note = t('lv_wz_fix'); wzSet(st);
  setTimeout(() => send({ c: 'probe', k: probe }), 900);
}
function onEvent(k, a, b, d) {
  if (k === 'pf' && WZ.st === 'wf') { const bad = a < 3 ? (L() === 'ru' ? 'левый' : 'сол') : b < 3 ? (L() === 'ru' ? 'правый' : 'оң') : ''; WZ.note = bad ? t('lv_wz_enc', { s: bad, l: a, r: b }) : ''; wzSet('q1'); }
  if (k === 'pl' && WZ.st === 'wl') wzSet('q2');
  if (k === 'pg' && WZ.st === 'wg') { WZ.g = b ? t('lv_wz_gfix') : t('lv_wz_gok'); wzSet('done'); }
  // жүрістер тарихы
  const met = () => ({ L: 0, dmin: Infinity, nz: 0, zPrev: 0, sx: d.x, sy: d.y, px: d.x, py: d.y });   // нақты жүріс көрсеткіштері
  if (k === 'start') S.mission = { t0: Date.now(), md: 'goal', algo: d.algo, wps: S.wps.slice(), m: met(), scn: S.scn ? S.scn.id : null };
  if (k === 'map_start') S.mission = { t0: Date.now(), md: 'map', algo: d.algo, wps: [], m: met() };
  if (['done', 'map_done', 'stuck', 'timeout', 'nopath', 'stopped'].includes(k) && S.mission) { setTimeout(() => saveRun(k), 1300); }
}

/* ===== Нақты роботқа арналған сценарийлер: әр әдіске 3 сценарий (робот (0; 0) нүктесінде, алға — x, солға — y) ===== */
const SCN = [
  { id: 'a1', algo: 'apf', obs: [[1.0, 0, 0.3, 0.3]], wps: [[2.0, 0]],
    kk: ['Жеке кедергі', 'Роботтан 1 м алға 30 × 30 см қорап қой. Мақсат — 2 м алда.', 'Кіші кедергі. Тебілу өрісі роботты бұрып, қорапты айналып өтеді.'],
    ru: ['Одиночное препятствие', 'Поставьте коробку 30 × 30 см в 1 м перед роботом. Цель — 2 м впереди.', 'Малое препятствие. Поле отталкивания поворачивает робота, он объезжает коробку.'] },
  { id: 'a2', algo: 'apf', obs: [[1.8, -0.3, 0.3, 0.3]], wps: [[1.8, 0]],
    kk: ['Мақсаттың жанындағы кедергі (GNRON)', 'Мақсат 1,8 м алда. Қорапты мақсаттың оң жағына, 30 см жерге қой.', 'Ge–Cui түзетуінің арқасында тебілу мақсат маңында әлсірейді, робот мақсатқа 15 см-ге дейін жетеді.'],
    ru: ['Препятствие у цели (GNRON)', 'Цель в 1,8 м впереди. Поставьте коробку справа от цели на 30 см.', 'Благодаря поправке Ge–Cui отталкивание у цели слабеет, робот подходит к цели ближе 15 см.'] },
  { id: 'a3', algo: 'apf', obs: [[1.2, 0, 0.1, 0.7], [0.95, 0.35, 0.5, 0.1], [0.95, -0.35, 0.5, 0.1]], wps: [[2.2, 0]], par: { escape: 1 },
    kk: ['U-тұзақ', 'Роботтан 0,7 м алда ашық жағы роботқа қараған U-тұзақ жаса: ені 70 см, тереңдігі 50 см. Мақсат тұзақтың артында, 2,2 м алда.', 'Жергілікті минимум. Робот «U-тұзақ» жағдайын танып, қашу режимімен кедергі бойымен шығады.'],
    ru: ['U-ловушка', 'В 0,7 м перед роботом сделайте U-ловушку открытой стороной к роботу: ширина 70 см, глубина 50 см. Цель за ловушкой, 2,2 м впереди.', 'Локальный минимум. Робот распознаёт «U-ловушку» и выходит в режиме выхода вдоль препятствия.'] },
  { id: 'v1', algo: 'vfh', obs: [[1.0, 0.45, 0.4, 0.4], [1.0, -0.45, 0.4, 0.4]], wps: [[2.0, 0]],
    kk: ['Тар өткел', '1 м алда екі қорапты қатар қой, арасында 50 см өткел қалсын (роботтың ені 34 см). Мақсат — 2 м алда.', '«Тар өткел» жағдайы. VFH+ қорды азайтып, өткелдің ортасынан өтеді.'],
    ru: ['Узкий проход', 'В 1 м впереди поставьте две коробки рядом, между ними проход 50 см (ширина робота 34 см). Цель — 2 м впереди.', 'Ситуация «узкий проход». VFH+ уменьшает запас и проходит посередине.'] },
  { id: 'v2', algo: 'vfh', obs: [[1.0, 0.15, 0.1, 1.2]], wps: [[2.2, 0]],
    kk: ['Ұзын қабырға', '1 м алда ұзындығы 1,2 м қабырғаны (тақта, кітаптар) роботқа көлденең қой, ортасы сәл солға ығыссын. Мақсат — 2,2 м алда.', 'Робот кедергінің енін өлшеп, жақын (оң) шетіне аралық мақсат қойып айналып өтеді.'],
    ru: ['Длинная стена', 'В 1 м впереди поставьте стену длиной 1,2 м (доска, книги) поперёк, середина чуть левее. Цель — 2,2 м впереди.', 'Робот измеряет ширину препятствия и объезжает его через промежуточную цель у ближнего (правого) края.'] },
  { id: 'v3', algo: 'vfh', obs: [[0.8, 0.15, 0.3, 0.3], [1.6, -0.15, 0.3, 0.3]], wps: [[2.4, 0]],
    kk: ['Слалом', 'Екі қорап: біріншісі 0,8 м алда, 15 см солға; екіншісі 1,6 м алда, 15 см оңға. Мақсат — 2,4 м алда.', 'Әр кедергі жеке анықталады (K1, K2). Робот жылан тәрізді, тегіс өтеді.'],
    ru: ['Слалом', 'Две коробки: первая в 0,8 м впереди, на 15 см левее; вторая в 1,6 м, на 15 см правее. Цель — 2,4 м впереди.', 'Каждое препятствие определяется отдельно (K1, K2). Робот проходит змейкой, плавно.'] },
  { id: 'b1', algo: 'bug', obs: [[0.8, 0.2, 0.15, 0.15], [1.2, -0.25, 0.15, 0.15], [1.5, 0.3, 0.15, 0.15], [1.9, -0.1, 0.15, 0.15]], wps: [[2.5, 0]], par: { tangent: 1 },
    kk: ['Ағаштар (бөлек кедергілер)', '4 кішкене кедергіні (бөтелке, қорап) суреттегідей 40–50 см аралықпен шашыр. Мақсат — 2,5 м алда.', 'TangentBug әр кедергіні шетінен өтіп, қысқа жолмен жетеді. Классикалық Bug2-мен салыстыру үшін «TangentBug» белгісін алып тастап, қайталап көр.'],
    ru: ['Деревья (отдельные препятствия)', 'Расставьте 4 небольших препятствия (бутылки, коробки) как на рисунке, через 40–50 см. Цель — 2,5 м впереди.', 'TangentBug обходит каждое препятствие с края и доходит коротким путём. Для сравнения с классическим Bug2 снимите флажок «TangentBug» и повторите.'] },
  { id: 'b2', algo: 'bug', obs: [[1.0, 0, 0.1, 1.5]], wps: [[1.8, 0]],
    kk: ['Ұзын қабырғаны айналу', '1 м алда ұзындығы 1,5 м қабырғаны көлденең қой. Мақсат қабырғаның ар жағында, 1,8 м алда.', 'Робот шекара бойымен жүріп, мақсатқа жақын жол көрінгенде шығады (d_reach < d_followed).'],
    ru: ['Обход длинной стены', 'В 1 м впереди поставьте поперёк стену длиной 1,5 м. Цель за стеной, 1,8 м впереди.', 'Робот идёт вдоль границы и покидает её, когда видит путь ближе к цели (d_reach < d_followed).'] },
  { id: 'b3', algo: 'bug', obs: [[1.3, 0, 0.1, 0.8], [1.0, 0.4, 0.6, 0.1], [1.0, -0.4, 0.6, 0.1]], wps: [[2.1, 0]],
    kk: ['Терең U-тұзақ', 'U-тұзақ: ені 80 см, тереңдігі 60 см, ашық жағы роботқа қарасын (0,7 м алда). Мақсат тұзақтың артында, 2,1 м алда.', 'APF мен VFH-ке қиын жағдай. Bug шекара бойымен тұзақтан міндетті түрде шығады (толықтық қасиеті).'],
    ru: ['Глубокая U-ловушка', 'U-ловушка: ширина 80 см, глубина 60 см, открытой стороной к роботу (0,7 м впереди). Цель за ловушкой, 2,1 м впереди.', 'Трудный случай для APF и VFH. Bug гарантированно выходит из ловушки вдоль границы (свойство полноты).'] },
];
function scnText(s) { return s[L()] || s.kk; }
function drawScn() {
  const box = $('lvScnList'); if (!box) return;
  const list = SCN.filter(s => s.algo === S.algo);
  box.innerHTML = list.map(s => { const [n, set, exp] = scnText(s); const on = S.scn && S.scn.id === s.id;
    return `<div class="scn${on ? ' on' : ''}"><div class="hrow"><b>${esc(n)}</b><button data-scn="${s.id}">${t(on ? 'lv_scn_on' : 'lv_scn_load')}</button></div><p><span class="lbl">${t('lv_scn_set')}</span> ${esc(set)}</p><p><span class="lbl">${t('lv_scn_exp')}</span> ${esc(exp)}</p></div>`; }).join('');
}
$('lvScnList').addEventListener('click', e => {
  const b = e.target.closest('[data-scn]'); if (!b) return;
  const s = SCN.find(q => q.id === b.dataset.scn); if (!s) return;
  S.scn = s; S.algo = s.algo; S.wps = s.wps.map(p => p.slice());
  for (const x of document.querySelectorAll('[data-lalgo]')) x.setAttribute('aria-pressed', x.dataset.lalgo === s.algo);
  send({ c: 'algo', a: s.algo });
  for (const [k, v] of Object.entries(s.par || {})) send({ c: 'par', k, v });
  S.autoFit = true; buildPar(); wpText(); drawScn(); render();
});

/* ===== жүрістер тарихы (браузерде сақталады) ===== */
function loadRuns() { try { return JSON.parse(localStorage.getItem('v15runs') || '[]'); } catch (e) { return []; } }
function storeRuns(r) { try { localStorage.setItem('v15runs', JSON.stringify(r)); return true; } catch (e) { return false; } }
let RUNS = loadRuns();
function decim(a, n) { if (a.length <= n) return a.map(p => [+p[0].toFixed(3), +p[1].toFixed(3)]); const k = a.length / n, o = []; for (let i = 0; i < n; i++) { const p = a[Math.floor(i * k)]; o.push([+p[0].toFixed(3), +p[1].toFixed(3)]); } o.push(a[a.length - 1]); return o; }
function saveRun(res) {
  const m = S.mission || { t0: Date.now(), md: 'manual', algo: S.tel ? S.tel.algo : S.algo, wps: S.wps.slice() };
  let free = 0; if (S.map) for (const c of S.map.cells) if (c) free++;
  const run = { id: Date.now(), ts: Date.now(), md: m.md, scn: m.scn || null, algo: m.algo, res, dur: Math.round((Date.now() - m.t0) / 1000), area: S.map ? free * S.map.gs * S.map.gs : 0, nobs: S.obs.length, wps: m.wps, trail: decim(S.trail, 900), map: S.mapRaw || null };
  if (m.m) {                                                            // көрсеткіштер (6), (9), (10), (13)
    const M = m.m, d = S.tel, g = m.wps.length ? m.wps[m.wps.length - 1] : null;
    let Ld = 0, px = M.sx, py = M.sy; for (const [x, y] of m.wps) { Ld += Math.hypot(x - px, y - py); px = x; py = y; }
    run.met = { T: (Date.now() - m.t0) / 1000, L: M.L, dmin: isFinite(M.dmin) ? M.dmin : null, nz: M.nz,
      eg: g && d ? Math.hypot(g[0] - d.x, g[1] - d.y) : null, eta: g && M.L > 0.05 ? Math.min(100, Ld / M.L * 100) : null,
      tp: M.tpN ? M.tpS / M.tpN : null, mem: M.mem != null ? M.mem / 1024 : null };
  }
  RUNS.unshift(run); if (RUNS.length > 30) RUNS.length = 30;
  while (!storeRuns(RUNS) && RUNS.length > 1) RUNS.pop();
  S.mission = null; drawRuns();
}
const mc = (v, n) => `<td>${v == null ? '–' : fmt(v, n)}</td>`;
// Әдістер бойынша жиынтық: R_s (11) және орташа мәндер — тек маршрут жүрістері
function drawStats() {
  const D2 = D(), T = $('lvStats'), goal = RUNS.filter(r => r.md === 'goal' && r.met);
  T.tHead.innerHTML = '<tr>' + D2.lv_stats_cols.map((h, i) => `<th${i ? '' : ' style="text-align:left"'}>${h}</th>`).join('') + '</tr>';
  $('lvStatsW').hidden = !goal.length;
  const avg = (a, k) => { const v = a.map(r => r.met[k]).filter(x => x != null); return v.length ? v.reduce((p, q) => p + q, 0) / v.length : null; };
  T.tBodies[0].innerHTML = ['apf', 'vfh', 'bug'].map(al => {
    const a = goal.filter(r => r.algo === al); if (!a.length) return '';
    const ok = a.filter(r => r.res === 'done'), dm = a.map(r => r.met.dmin).filter(x => x != null);
    return `<tr><td style="text-align:left">${al === 'bug' ? 'Bug2' : al.toUpperCase()}</td><td>${a.length}</td><td>${fmt(ok.length / a.length * 100, 0)} %</td>${mc(avg(ok, 'T'), 1)}${mc(avg(ok, 'L'), 2)}${mc(dm.length ? Math.min(...dm) : null, 2)}${mc(avg(a, 'nz'), 1)}${mc(avg(ok, 'eg'), 2)}${mc(avg(ok, 'eta'), 0)}${mc(avg(a, 'tp'), 2)}${mc(avg(a, 'tp') != null ? avg(a, 'tp') / 50 * 100 : null, 1)}${mc(avg(a, 'mem'), 1)}</tr>`;
  }).join('');
}
function drawRuns() {
  const D2 = D(), tb = $('lvRuns').tBodies[0];
  $('lvRuns').tHead.innerHTML = '<tr>' + D2.lv_hist_cols.map((h, i) => `<th${i === 0 ? '' : i >= 5 ? '' : ' style="text-align:left"'}>${h}</th>`).join('') + '</tr>';
  if (!RUNS.length) { drawStats(); tb.innerHTML = `<tr><td colspan="13" style="text-align:left;color:var(--mut)">${t('lv_hist_none')}</td></tr>`; return; }
  drawStats();
  tb.innerHTML = RUNS.map((r, i) => {
    const dt = new Date(r.ts), tm = dt.toLocaleDateString('ru-RU', { day: '2-digit', month: '2-digit' }) + ' ' + dt.toLocaleTimeString('ru-RU', { hour: '2-digit', minute: '2-digit' });
    return `<tr class="${S.viewRun && S.viewRun.id === r.id ? 'on' : ''}"><td>${RUNS.length - i}</td><td style="text-align:left">${tm}</td><td style="text-align:left">${r.scn && SCN.find(s => s.id === r.scn) ? esc(scnText(SCN.find(s => s.id === r.scn))[0]) : D2.lv_rmode[r.md] || r.md}</td><td style="text-align:left">${r.algo === 'bug' ? 'Bug2' : String(r.algo).toUpperCase()}</td><td style="text-align:left">${D2.lv_res[r.res] || r.res}</td><td>${r.dur} с</td>${mc(r.met && r.met.L, 2)}${mc(r.met && r.met.dmin, 2)}${r.met ? `<td>${r.met.nz}</td>` : '<td>–</td>'}${mc(r.met && r.met.eg, 2)}${mc(r.met && r.met.eta, 0)}<td>${fmt(r.area, 1)} м²</td><td class="acts"><button data-v="${r.id}">${t('lv_hist_view')}</button> <button data-x="${r.id}" aria-label="${t('lv_hist_del')}"><svg viewBox="0 0 24 24"><path d="M4 7h16M9 7V4h6v3M6 7l1 13h10l1-13"/></svg></button></td></tr>`;
  }).join('');
}
$('lvRuns').addEventListener('click', e => {
  const v = e.target.closest('[data-v]'), x = e.target.closest('[data-x]');
  if (v) viewRun(+v.dataset.v);
  if (x) { RUNS = RUNS.filter(r => r.id !== +x.dataset.x); storeRuns(RUNS); if (S.viewRun && S.viewRun.id === +x.dataset.x) viewRun(null); drawRuns(); }
});
function viewRun(id) {
  const r = RUNS.find(q => q.id === id);
  if (!r) { S.viewRun = null; $('lvView').hidden = true; S.autoFit = true; render(); drawRuns(); return; }
  const mapObj = r.map ? decodeMap(r.map) : null;
  S.viewRun = Object.assign({}, r, { mapObj, obs: obstaclesOf(mapObj) });
  const idx = RUNS.length - RUNS.indexOf(r);
  $('lvViewT').textContent = t('lv_hist_showing', { i: idx, m: D().lv_rmode[r.md] || r.md, a: r.algo === 'bug' ? 'Bug2' : r.algo.toUpperCase(), r: D().lv_res[r.res] || r.res });
  $('lvView').hidden = false; S.autoFit = true; render(); drawRuns();
}
$('lvViewX').onclick = () => viewRun(null);
$('lvSaveRun').onclick = () => saveRun('manual');
$('lvExpRuns').onclick = () => {
  try { const a = document.createElement('a'); a.download = 'robot_v15_runs.json'; a.href = URL.createObjectURL(new Blob([JSON.stringify(RUNS, null, 1)], { type: 'application/json' })); document.body.appendChild(a); a.click(); a.remove(); } catch (e) {}
};

/* ===== мониторинг ===== */
const sc = d => d < 0 ? 'var(--mut)' : d < 0.35 ? 'var(--bad)' : d < 0.8 ? 'var(--sig)' : 'var(--ink)';
function buildSens() {
  const N = D().s_dir;
  const rad = S.tel && hasRadar(S.tel), ang = i => i === 5 ? '180°' : (SA[i] > 0 ? '+' : SA[i] < 0 ? '−' : '') + Math.abs(SA[i]) + '°';
  $('lvSens').innerHTML = [4, 3, 2, 1, 0].concat(rad ? [5] : []).map(i => `<div class="lsrow"><span>${N[i]} <small style="color:var(--mut)">${ang(i)}${rad && i >= 1 && i <= 3 ? ' · ' + D().lv_radar_t : ''}</small></span><b class="v" id="lsd${i}">–</b><span class="v" id="lst${i}" style="color:var(--mut)">–</span><span class="meter"><i id="lsm${i}"></i></span></div>`).join('')
    + (rad ? `<p class="hint" id="lsra" style="margin:4px 0 0"></p>` : '');
  S.sensRad = rad;
}
function mon() {
  const d = S.tel; if (!d) return;
  const led = $('lvLed'), c = LEDC[d.led] || LEDC.o;
  led.style.background = c; led.style.boxShadow = d.led !== 'o' ? `0 0 16px ${c}` : 'none';
  $('lvLedT').textContent = D().lv_led[d.led] || d.led;
  $('lvMode').textContent = (D().lv_mode[d.mode] || d.mode) + ' · ' + d.algo.toUpperCase() + (d.st ? ' · ' + d.st : '') + (d.mode === 'MAP' && d.et >= 0 ? ' · ' + t('lv_map_left', { s: d.et }) : '');
  $('lvPos').textContent = fmt(d.x) + '; ' + fmt(d.y);
  $('lvTh').textContent = fmt(d.th, 1) + '°';
  $('lvV').textContent = fmt(d.v) + ' м/с'; $('lvW').textContent = fmt(d.w) + ' рад/с';
  $('lvWp2').textContent = d.nwp ? `${Math.min(d.wp + 1, d.nwp)} / ${d.nwp}` : '–';
  $('lvDg').textContent = d.nwp && d.mode === 'AUTO' ? fmt(Math.hypot(d.gx - d.x, d.gy - d.y)) + ' м' : '–';
  $('lvEnc').textContent = d.tl + ' / ' + d.tr; $('lvMot').textContent = d.cl + ' / ' + d.cr;
  $('lvRes').innerHTML = d.tp != null ? t('lv_res_line', { tp: fmt(d.tp, 2), cpu: fmt(d.cpu, 1), heap: Math.round(d.heap / 1024), mem: fmt(d.mem / 1024, 1) }) : '';
  if (hasRadar(d) !== !!S.sensRad) buildSens();
  const rows = d.s.map((v, i) => [i, v, d.te[i]]); if (hasRadar(d)) rows.push([5, d.rr, 0]);
  if ($('lsra')) $('lsra').textContent = d.cfg && d.cfg.radar === 0 ? D().lv_radar_off : t('lv_radar_ang', { a: (d.ra > 0 ? '+' : '') + d.ra });
  rows.forEach(([i, v, te]) => {
    $('lsd' + i).textContent = v < 0 ? '> 4 м' : fmt(v) + ' м';
    $('lst' + i).textContent = te ? te.toLocaleString('ru-RU') + ' мкс' : '–';
    const m = $('lsm' + i); m.style.width = (v < 0 ? 100 : Math.min(v, 4) / 4 * 100) + '%'; m.style.background = sc(v);
  });
  for (const b of document.querySelectorAll('[data-lalgo]')) b.setAttribute('aria-pressed', b.dataset.lalgo === (d.mode === 'AUTO' || d.mode === 'MAP' ? d.algo : S.algo));
}

/* ===== карта ===== */
const cv = $('lvCv'), g = cv.getContext('2d');
let VS = 1, VX = 0, VY = 0, W = 0, H = 0;
const col = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim() || '#888';
function rgb(n) { const el = document.createElement('i'); el.style.color = `var(${n})`; document.body.appendChild(el); const c = getComputedStyle(el).color; el.remove(); return c; }
let C = {};
function readCol() { for (const k of ['--floor', '--grid', '--ink', '--mut', '--sig', '--apf', '--vfh', '--bug', '--bad', '--ok', '--obs', '--pan', '--line']) C[k] = rgb(k); }
const sx = x => VX + x * VS, sy = y => VY - y * VS;
function src() {
  const V = S.viewRun;
  return V ? { map: V.mapObj, obs: V.obs, trail: V.trail, wps: V.wps, pts: [], tel: null } : { map: S.map, obs: S.obs, trail: S.trail, wps: S.wps, pts: S.pts, tel: S.tel };
}
function fitView() {
  const R = src(), all = R.trail.concat(R.wps, R.pts.slice(-1500), R.obs.flatMap(o => [[o.x0, o.y0], [o.x1, o.y1]])); if (R.tel) all.push([R.tel.x, R.tel.y]);
  let x0 = -0.5, x1 = 2.5, y0 = -1.5, y1 = 1.5;
  for (const [x, y] of all) { x0 = Math.min(x0, x - 0.4); x1 = Math.max(x1, x + 0.4); y0 = Math.min(y0, y - 0.4); y1 = Math.max(y1, y + 0.4); }
  S.view.cx = (x0 + x1) / 2; S.view.cy = (y0 + y1) / 2; S.view.half = Math.max((x1 - x0) / 2 * (H / W || 0.75), (y1 - y0) / 2, 1);
}
function render() {
  const r = cv.getBoundingClientRect(), dpr = devicePixelRatio || 1; W = r.width; H = r.height;
  if (cv.width !== Math.round(W * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); }
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  if (S.autoFit) fitView();
  VS = H / 2 / S.view.half; VX = W / 2 - S.view.cx * VS; VY = H / 2 + S.view.cy * VS;
  g.fillStyle = C['--floor']; g.fillRect(0, 0, W, H);
  const step = VS > 120 ? 0.25 : VS > 50 ? 0.5 : 1;
  const xa = Math.floor((0 - VX) / VS / step) * step, xb = (W - VX) / VS, ya = Math.floor((VY - H) / VS / step) * step, yb = VY / VS;
  g.lineWidth = 1;
  for (let x = xa; x <= xb; x += step) { g.strokeStyle = Math.abs(x % 1) < 1e-6 ? C['--line'] : C['--grid']; g.beginPath(); g.moveTo(sx(x), 0); g.lineTo(sx(x), H); g.stroke(); }
  for (let y = ya; y <= yb; y += step) { g.strokeStyle = Math.abs(y % 1) < 1e-6 ? C['--line'] : C['--grid']; g.beginPath(); g.moveTo(0, sy(y)); g.lineTo(W, sy(y)); g.stroke(); }
  g.strokeStyle = C['--mut']; g.lineWidth = 1.5; g.beginPath(); g.moveTo(sx(0), sy(0)); g.lineTo(sx(0.5), sy(0)); g.moveTo(sx(0), sy(0)); g.lineTo(sx(0), sy(0.5)); g.stroke();
  g.fillStyle = C['--mut']; g.font = '13px Archivo, system-ui, sans-serif'; g.fillText('x', sx(0.55), sy(0) + 4); g.fillText('y', sx(0) - 4, sy(0.58));
  g.fillText(fill(L() === 'ru' ? 'сетка: {s} м' : 'тор: {s} м', { s: step }), 8, H - 8);
  const d0 = S.viewRun ? null : S.tel, mc = C[ALGC[S.viewRun ? S.viewRun.algo : d0 && (d0.mode === 'AUTO' || d0.mode === 'MAP') ? d0.algo : S.algo]];
  // робот құрған карта (HIMM торы)
  const R = src();
  if (R.map && $('lvLGrid').checked) {
    const M = R.map, cs = M.gs * VS + 0.6;
    for (let k = 0; k < M.n * M.n; k++) {
      const v = M.cells[k]; if (!v) continue;
      const x = (k % M.n) * M.gs - M.o, y = ((k / M.n) | 0) * M.gs - M.o;
      if (v === 1) { g.fillStyle = C['--pan']; g.globalAlpha = 0.9; } else { g.fillStyle = mc; g.globalAlpha = v === 3 ? 0.85 : 0.3; }
      g.fillRect(sx(x), sy(y + M.gs), cs, cs);
    }
    g.globalAlpha = 1;
  }
  // анықталған кедергілер
  if (R.obs.length && $('lvLObs').checked && !(R.tel && Array.isArray(R.tel.ob))) {   // робот өзі анықтаса — соның тізімі көрсетіледі
    g.strokeStyle = C['--ink']; g.lineWidth = 1.5; g.setLineDash([4, 3]); g.font = '700 12px Archivo, system-ui, sans-serif';
    R.obs.forEach((o, i) => {
      const x = sx(o.x0) - 3, y = sy(o.y1) - 3, w = (o.x1 - o.x0) * VS + 6, h = (o.y1 - o.y0) * VS + 6;
      g.strokeRect(x, y, w, h);
      g.setLineDash([]); g.fillStyle = C['--ink']; g.fillText('K' + (i + 1), x, y - 4); g.setLineDash([4, 3]);
    });
    g.setLineDash([]);
  }
  // сонар нүктелері
  if ($('lvLPts').checked) { g.fillStyle = C['--apf']; for (const [x, y] of R.pts) g.fillRect(sx(x) - 1.5, sy(y) - 1.5, 3, 3); }
  // маршрут
  const d = S.viewRun ? null : S.tel, ac = mc;
  if (R.wps.length) {
    g.strokeStyle = C['--sig']; g.lineWidth = 2; g.setLineDash([7, 5]); g.beginPath();
    g.moveTo(sx(d ? d.x : 0), sy(d ? d.y : 0)); for (const [x, y] of R.wps) g.lineTo(sx(x), sy(y)); g.stroke(); g.setLineDash([]);
    R.wps.forEach(([x, y], i) => {
      const cur = d && d.mode === 'AUTO' && i === d.wp;
      g.fillStyle = cur ? C['--sig'] : C['--pan']; g.strokeStyle = C['--sig']; g.lineWidth = 2.5;
      g.beginPath(); g.arc(sx(x), sy(y), 11, 0, 7); g.fill(); g.stroke();
      g.fillStyle = cur ? '#1a1206' : C['--ink']; g.font = '700 12px Archivo, system-ui, sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle';
      g.fillText(String(i + 1), sx(x), sy(y) + .5); g.textAlign = 'left'; g.textBaseline = 'alphabetic';
    });
  }
  // із
  if (R.trail.length > 1) { g.strokeStyle = ac; g.lineWidth = 3; g.lineJoin = 'round'; g.beginPath(); R.trail.forEach(([x, y], i) => i ? g.lineTo(sx(x), sy(y)) : g.moveTo(sx(x), sy(y))); g.stroke(); }
  if (!d) {
    if (S.viewRun && R.trail.length) { const [x, y] = R.trail[R.trail.length - 1]; g.fillStyle = ac; g.strokeStyle = '#fff'; g.lineWidth = 2; g.beginPath(); g.arc(sx(x), sy(y), 7, 0, 7); g.fill(); g.stroke(); }
    return;
  }
  // сонар конустары
  const th = d.th * Math.PI / 180;
  const cone = (ang, v, w, alpha) => {
    const a = th + ang * Math.PI / 180, ox = d.x + 0.11 * Math.cos(a), oy = d.y + 0.11 * Math.sin(a), rr = (v < 0 ? 1.2 : Math.min(v, 4)) * VS, cw = w * Math.PI / 180;
    const c = v < 0 ? C['--mut'] : v < 0.35 ? C['--bad'] : v < 0.8 ? C['--sig'] : C['--ink'];
    g.globalAlpha = (v < 0 ? 0.06 : 0.16) * alpha; g.fillStyle = c; g.beginPath(); g.moveTo(sx(ox), sy(oy)); g.arc(sx(ox), sy(oy), rr, -a - cw, -a + cw); g.closePath(); g.fill();
    g.globalAlpha = alpha; if (v >= 0) { g.strokeStyle = c; g.lineWidth = 2.5; g.beginPath(); g.arc(sx(ox), sy(oy), rr, -a - cw, -a + cw); g.stroke(); }
    g.globalAlpha = 1;
  };
  if (!hasRadar(d)) d.s.forEach((v, i) => cone(SA[i], v, 15, 1));
  else {
    cone(-90, d.s[0], 15, 1); cone(90, d.s[4], 15, 1); cone(180, d.rr, 15, 1);
    if (d.cfg && d.cfg.radar === 0) cone(0, d.s[2], 15, 1);
    else {
      RA.forEach((ang, k) => cone(ang, d.rb[k], 7.5, 0.75));                  // радар секторлары
      const a = th + d.ra * Math.PI / 180, ox = d.x + 0.11 * Math.cos(th), oy = d.y + 0.11 * Math.sin(th), k = RA.indexOf(d.ra), v = k >= 0 ? d.rb[k] : -1, L2 = (v > 0 ? Math.min(v, 4) : 1.2) * VS;
      g.strokeStyle = C['--sig']; g.lineWidth = 2; g.setLineDash([6, 5]); g.beginPath(); g.moveTo(sx(ox), sy(oy)); g.lineTo(sx(ox) + Math.cos(a) * L2, sy(oy) - Math.sin(a) * L2); g.stroke(); g.setLineDash([]);
    }
  }
  // таңдалған сценарий: кедергілерді қай жерге қою керек (штрихталған жоспар)
  if (S.scn && !S.viewRun) {
    g.save(); g.setLineDash([6, 5]); g.strokeStyle = C['--mut']; g.fillStyle = 'rgba(120,120,120,.10)'; g.lineWidth = 1.5;
    for (const [x, y, w, h] of S.scn.obs) { g.fillRect(sx(x - w / 2), sy(y + h / 2), w * VS, h * VS); g.strokeRect(sx(x - w / 2), sy(y + h / 2), w * VS, h * VS); }
    g.restore();
  }
  if (d.sit) {                                                // робот анықтаған жағдай
    const D2 = D(), tx = D2.sit_lbl + ': ' + (D2.sit[d.sit] || d.sit) + (d.sgap > 0 && (d.sit === 'gap' || d.sit === 'gapX') ? ' ' + fmt(d.sgap, 2) + ' м' : '');
    g.font = '700 13px Archivo, system-ui, sans-serif'; g.textAlign = 'left'; g.textBaseline = 'top';
    const tw = g.measureText(tx).width; g.fillStyle = C['--pan']; g.globalAlpha = 0.9; g.fillRect(8, 8, tw + 16, 24); g.globalAlpha = 1;
    g.fillStyle = d.sit === 'free' ? C['--mut'] : C['--sig']; g.fillText(tx, 16, 13); g.textBaseline = 'alphabetic';
  }
  // 3 қорғау аймағы (роботтың шетінен 15 / 35 / 60 см) және робот анықтаған кедергілер
  if (d.zn != null) {
    const zc = [C['--bad'], C['--sig'], C['--ok']];
    [0.15, 0.35, 0.60].forEach((z, i) => {
      const on = d.zn === i + 1; g.strokeStyle = zc[i]; g.globalAlpha = on ? 0.95 : 0.35; g.lineWidth = on ? 2.5 : 1.2; g.setLineDash(i ? [6, 5] : []);
      g.beginPath(); g.arc(sx(d.x), sy(d.y), (0.17 + z) * VS, 0, 7); g.stroke(); g.setLineDash([]); g.globalAlpha = 1;
    });
  }
  if (Array.isArray(d.ob) && $('lvLObs').checked) {
    g.font = '700 12px Archivo, system-ui, sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle';
    for (const [id, x, y, len, wid, ang] of d.ob) {
      const by = d.byp === id;
      g.save(); g.translate(sx(x), sy(y)); g.rotate(-ang * Math.PI / 180);
      g.strokeStyle = by ? C['--sig'] : C['--ink']; g.globalAlpha = by ? 1 : 0.6; g.lineWidth = by ? 2.5 : 1.5; g.setLineDash(by ? [] : [4, 4]);
      g.strokeRect(-len / 2 * VS, -wid / 2 * VS, len * VS, wid * VS); g.setLineDash([]); g.restore(); g.globalAlpha = 1;
      const tx = `K${id} · ${fmt(len, 1)}×${fmt(wid, 1)} м`, ly = sy(y) - (Math.max(wid, 0.2) / 2 * VS + 14);
      g.lineWidth = 4; g.strokeStyle = C['--floor']; g.strokeText(tx, sx(x), ly); g.fillStyle = by ? C['--sig'] : C['--ink']; g.fillText(tx, sx(x), ly);
    }
    g.textBaseline = 'alphabetic'; g.textAlign = 'left';
  }
  if (d.byp && d.sg) {
    g.strokeStyle = C['--sig']; g.lineWidth = 2; g.setLineDash([3, 4]); g.beginPath(); g.moveTo(sx(d.x), sy(d.y)); g.lineTo(sx(d.sg[0]), sy(d.sg[1])); g.stroke(); g.setLineDash([]);
    g.fillStyle = C['--sig']; g.save(); g.translate(sx(d.sg[0]), sy(d.sg[1])); g.rotate(Math.PI / 4); g.fillRect(-6, -6, 12, 12); g.restore();
  }
  // алгоритм күйі
  if ((d.mode === 'AUTO' || d.mode === 'MAP') && d.algo === 'apf' && d.f) { const k = 0.4 * VS, L2 = Math.hypot(d.f[0], d.f[1]) || 1; arrow(sx(d.x), sy(d.y), d.f[0] / L2 * k, -d.f[1] / L2 * k, C['--ink']); }
  if ((d.mode === 'AUTO' || d.mode === 'MAP') && d.algo === 'vfh' && d.ks >= 0) { const a = d.ks * Math.PI / 180; arrow(sx(d.x), sy(d.y), Math.cos(a) * 0.5 * VS, -Math.sin(a) * 0.5 * VS, C['--ink']); }
  // робот
  robot(sx(d.x), sy(d.y), th, Math.max(VS, 110), LEDC[d.led] || LEDC.o, hasRadar(d) ? (d.cfg && d.cfg.radar === 0 ? 0 : d.ra) : null);
}
function arrow(x, y, dx, dy, c) {
  const L2 = Math.hypot(dx, dy); if (L2 < 3) return; const ux = dx / L2, uy = dy / L2, h = 10;
  g.strokeStyle = g.fillStyle = c; g.lineWidth = 3; g.beginPath(); g.moveTo(x, y); g.lineTo(x + dx - ux * h * .6, y + dy - uy * h * .6); g.stroke();
  g.beginPath(); g.moveTo(x + dx, y + dy); g.lineTo(x + dx - ux * h - uy * h * .5, y + dy - uy * h + ux * h * .5); g.lineTo(x + dx - ux * h + uy * h * .5, y + dy - uy * h - ux * h * .5); g.closePath(); g.fill();
}
function robot(x, y, th, s, led, ra) {
  g.save(); g.translate(x, y); g.rotate(-th);
  g.fillStyle = 'rgba(0,0,0,.22)'; g.beginPath(); g.ellipse(2, 3, 0.15 * s, 0.13 * s, 0, 0, 7); g.fill();
  g.fillStyle = '#17191c'; for (const [wx, wy] of [[-0.075, 0.118], [0.075, 0.118], [-0.075, -0.118], [0.075, -0.118]]) { g.beginPath(); g.roundRect((wx - 0.034) * s, (wy - 0.017) * s, 0.068 * s, 0.034 * s, 3); g.fill(); }
  g.fillStyle = C['--obs']; g.beginPath(); g.roundRect(-0.13 * s, -0.1 * s, 0.26 * s, 0.2 * s, 0.03 * s); g.fill();
  g.fillStyle = C['--pan']; g.beginPath(); g.roundRect(-0.118 * s, -0.087 * s, 0.236 * s, 0.174 * s, 0.022 * s); g.fill();
  g.fillStyle = '#2a6fb0'; for (const a of (ra == null ? SA : [-90, 90, 180])) { g.save(); g.rotate(-a * Math.PI / 180); g.fillRect(0.097 * s, -0.022 * s, 0.018 * s, 0.044 * s); g.restore(); }
  if (ra != null) {                                                       // SG90 радар: диск және бұрылатын датчик
    g.save(); g.translate(0.09 * s, 0); g.fillStyle = C['--ink']; g.beginPath(); g.arc(0, 0, 0.026 * s, 0, 7); g.fill();
    g.rotate(-ra * Math.PI / 180); g.fillStyle = '#2a6fb0'; g.fillRect(0.012 * s, -0.024 * s, 0.02 * s, 0.048 * s); g.restore();
  }
  g.fillStyle = led; g.strokeStyle = '#fff'; g.lineWidth = 1.5; g.beginPath(); g.arc(-0.02 * s, 0.03 * s, Math.max(4, 0.026 * s), 0, 7); g.fill(); g.stroke();
  g.strokeStyle = C['--ink']; g.lineWidth = 2; g.beginPath(); g.moveTo(-0.05 * s, -0.035 * s); g.lineTo(0.06 * s, -0.035 * s); g.stroke();
  g.fillStyle = C['--ink']; g.beginPath(); g.moveTo(0.08 * s, -0.035 * s); g.lineTo(0.055 * s, -0.05 * s); g.lineTo(0.055 * s, -0.02 * s); g.closePath(); g.fill();
  g.restore();
}
cv.addEventListener('click', e => {
  const b = cv.getBoundingClientRect(), x = (e.clientX - b.left - VX) / VS, y = (VY - (e.clientY - b.top)) / VS;
  const p = [Math.round(x * 100) / 100, Math.round(y * 100) / 100];
  if (S.pick === 'goal') S.wps = [p]; else if (S.wps.length < 20) S.wps.push(p);
  wpText(); render();
});
function wpText() {
  if (!S.wps.length) { $('lvWpTxt').textContent = t('lv_wp_none'); return; }
  let Lsum = 0, px = S.tel ? S.tel.x : 0, py = S.tel ? S.tel.y : 0;
  for (const [x, y] of S.wps) { Lsum += Math.hypot(x - px, y - py); px = x; py = y; }
  $('lvWpTxt').textContent = t('lv_wp_list', { n: S.wps.length, L: Lsum }) + ': ' + S.wps.map(([x, y], i) => `${i + 1} (${fmt(x)}; ${fmt(y)})`).join(', ');
}
$('lvZi').onclick = () => { S.autoFit = false; S.view.half = Math.max(0.5, S.view.half / 1.4); render(); };
$('lvZo').onclick = () => { S.autoFit = false; S.view.half = Math.min(20, S.view.half * 1.4); render(); };
$('lvZf').onclick = () => { S.autoFit = true; render(); };
$('lvPick').addEventListener('click', e => { const b = e.target.closest('button'); if (!b) return; for (const x of $('lvPick').children) x.setAttribute('aria-pressed', x === b); S.pick = b.dataset.pk; });
$('lvClrWp').onclick = () => { S.wps = []; S.scn = null; drawScn(); wpText(); render(); };
$('lvClrMap').onclick = () => { S.trail = []; S.pts = []; S.map = null; S.obs = []; send({ c: 'act', a: 'r' }); obsPanel(); render(); };

/* ===== командалар ===== */
document.querySelector('.lvtabs').addEventListener('click', e => {
  const b = e.target.closest('[data-lalgo]'); if (!b) return;
  S.algo = b.dataset.lalgo; for (const x of document.querySelectorAll('[data-lalgo]')) x.setAttribute('aria-pressed', x === b);
  if (S.scn && S.scn.algo !== S.algo) S.scn = null; drawScn();
  send({ c: 'algo', a: S.algo }); buildPar(); render();
});
$('lvGo').onclick = () => {
  if (S.viewRun) viewRun(null);
  if (S.md === 'map') { send({ c: 'explore', a: S.algo, t: +$('lvDur').value }); return; }
  if (!S.wps.length) { wpText(); return; } send({ c: 'algo', a: S.algo }); send({ c: 'go', a: S.algo, pts: S.wps });
};
$('lvMode2').addEventListener('click', e => {
  const b = e.target.closest('button'); if (!b) return;
  for (const x of $('lvMode2').children) x.setAttribute('aria-pressed', x === b);
  S.md = b.dataset.md; $('lvDurW').hidden = S.md !== 'map'; $('lvPick').style.visibility = S.md === 'map' ? 'hidden' : '';
});
$('lvDur').oninput = e => { $('lvDurO').textContent = e.target.value + ' с'; };
for (const id of ['lvLGrid', 'lvLObs', 'lvLPts']) $(id).onchange = () => render();
$('lvPng').onclick = () => {
  try { const a = document.createElement('a'); a.download = 'robot_v15_map_' + new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-') + '.png'; a.href = cv.toDataURL('image/png'); document.body.appendChild(a); a.click(); a.remove(); } catch (e) {}
};
$('lvStop').onclick = $('lvStop2').onclick = () => { stopHold(); send({ c: 'stop' }); };
for (const b of document.querySelectorAll('[data-act]')) b.onclick = () => { send({ c: 'act', a: b.dataset.act }); if (b.dataset.act === 'r') { S.trail = []; S.pts = []; S.map = null; S.obs = []; obsPanel(); render(); } };
$('lvSp').oninput = e => { S.spd = +e.target.value; $('lvSpO').textContent = S.spd + ' %'; send({ c: 'speed', v: S.spd }); };
let hold = null, holdLR = [0, 0];
function startHold(l, r) { holdLR = [l, r]; clearInterval(hold); const f = () => send({ c: 'drive', l: holdLR[0] * S.spd, r: holdLR[1] * S.spd }); f(); hold = setInterval(f, 100); }
function stopHold() { if (hold) { clearInterval(hold); hold = null; send({ c: 'stop' }); } for (const b of document.querySelectorAll('[data-d]')) b.classList.remove('on'); }
for (const b of document.querySelectorAll('[data-d]')) {
  const [l, r] = b.dataset.d.split(',').map(Number);
  b.addEventListener('pointerdown', e => { e.preventDefault(); b.setPointerCapture(e.pointerId); b.classList.add('on'); startHold(l, r); });
  b.addEventListener('pointerup', stopHold); b.addEventListener('pointercancel', stopHold);
}
const keys = {};
addEventListener('keydown', e => {
  if (!S.conn || /INPUT|SELECT|TEXTAREA/.test(document.activeElement.tagName)) return;
  const k = e.key.toLowerCase(); if (!'wasd '.includes(k) || k === '') return;
  const r = $('live').getBoundingClientRect(); if (r.bottom < 0 || r.top > innerHeight) return;
  e.preventDefault(); if (k === ' ') { stopHold(); return; } if (keys[k]) return; keys[k] = 1; keyDrive();
});
addEventListener('keyup', e => { const k = e.key.toLowerCase(); if ('wasd'.includes(k) && keys[k]) { keys[k] = 0; keyDrive(); } });
function keyDrive() {
  const y = (keys.w ? 1 : 0) - (keys.s ? 1 : 0), x = (keys.d ? 1 : 0) - (keys.a ? 1 : 0);
  if (!x && !y) { stopHold(); return; }
  let l = y + x, r = y - x; const m = Math.max(1, Math.abs(l), Math.abs(r)); startHold(l / m, r / m);
}
for (const c of document.querySelectorAll('[data-cfg]')) c.onchange = () => send({ c: 'set', k: c.dataset.cfg, v: c.checked ? 1 : 0 });
for (const c of document.querySelectorAll('[data-num]')) c.onchange = () => send({ c: 'set', k: c.dataset.num, v: +c.value });
$('lvLink').onchange = e => send({ c: 'set', k: 'link', v: +e.target.value });
$('lvWifi').onclick = () => { if ($('lvWs').value) send({ c: 'wifi', s: $('lvWs').value, p: $('lvWp').value }); };

/* ===== әдіс параметрлері ===== */
function buildPar() {
  const a = S.algo, P = (S.tel && S.tel.par) || NAV.DEFAULTS[a];
  const vmax = S.tel && S.tel.par ? S.tel.par.vmax : 0.2;
  $('lvParams').innerHTML = `<h3 style="margin:0">${t('lv_params', { a: a === 'bug' ? 'Bug2' : a.toUpperCase() })}</h3>` +
    `<label class="rng"><span>${t('lv_vmax')}</span><output id="lpo_vmax">${vmax}</output><input type="range" id="lp_vmax" min="0.1" max="0.45" step="0.01" value="${vmax}"></label>` +
    PAR[a].map(([k, mn, mx, st]) => (k === 'escape' || k === 'tangent')
      ? `<label class="chk"><input type="checkbox" id="lp_${k}" ${P[k] ? 'checked' : ''}>${t(a + '_' + k)}</label>`
      : `<label class="rng"><span>${t(a + '_' + k)}</span><output id="lpo_${k}">${P[k]}</output><input type="range" id="lp_${k}" min="${mn}" max="${mx}" step="${st}" value="${P[k]}"></label>`).join('');
  for (const k of ['vmax'].concat(PAR[a].map(p => p[0]))) {
    const el = $('lp_' + k); if (!el) continue;
    el.addEventListener('input', () => { if ($('lpo_' + k)) $('lpo_' + k).textContent = el.value; });
    el.addEventListener('change', () => send({ c: 'par', k, v: el.type === 'checkbox' ? (el.checked ? 1 : 0) : +el.value }));
  }
}

/* ===== тіл және іске қосу ===== */
function relang() { drawScn(); wzDraw(); drawRuns(); if (S.viewRun) viewRun(S.viewRun.id); obsPanel(); buildSens(); buildPar(); connBtn(); status(stKey, stCls, stArg); wpText(); drawLog(); showTst(); mon(); render(); }
$('langSeg').addEventListener('click', () => setTimeout(relang, 0));
const ro = new ResizeObserver(() => render()); ro.observe($('lvWorld'));
new MutationObserver(() => { readCol(); render(); }).observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });
matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => { readCol(); render(); });
setInterval(() => { if (S.tel) mon(); }, 250);
function boot() { readCol(); relang(); status('lv_st_off', ''); bleAuto(); }
if (document.readyState === 'loading') addEventListener('DOMContentLoaded', boot); else boot();
setTimeout(() => { readCol(); relang(); }, 1600);
window.v15live = { onTel, onMap, route, S };   // тестілеу үшін
}
