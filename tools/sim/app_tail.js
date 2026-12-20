// ---------- controls ----------
const NAMES = ['edge A', 'edge B', 'edge C', 'the corner'];
const WHEELS = ['wheel A', 'wheel B', 'wheel C', 'all three wheels'];
const DEF = { edge: [FW.K1, FW.K2, FW.K3], corner: [FW.CK1, FW.CK2, FW.CK3] };
const RANGE = { edge: [[0, 320, 1], [0, 30, 0.5], [0, 0.05, 0.001]], corner: [[0, 400, 1], [0, 40, 0.5], [0, 0.05, 0.001]] };
let gains = { edge: DEF.edge.slice(), corner: DEF.corner.slice() };
let spot = 0, paused = false, speed = 1, acc = 0, tour = false, tourIdx = 0, tourPoked = false, pokedAt = -9;

function applyGains() {
  const fw = sim.fw;
  [fw.K1, fw.K2, fw.K3] = gains.edge; [fw.CK1, fw.CK2, fw.CK3] = gains.corner;
}
function gainMode() { return spot === 3 ? 'corner' : 'edge'; }
function showSliders() {
  const m = gainMode();
  $('gMode').textContent = m === 'corner' ? '(corner)' : '(edges)';
  for (let i = 0; i < 3; i++) {
    const s = $('g' + (i + 1)), [lo, hi, st] = RANGE[m][i];
    s.min = lo; s.max = hi; s.step = st; s.value = gains[m][i];
    $('o' + (i + 1)).textContent = fmt(gains[m][i], i);
  }
}
const fmt = (v, i) => i === 2 ? (+v).toFixed(3) : i === 1 ? (+v).toFixed(1) : String(Math.round(v));
for (let i = 0; i < 3; i++) $('g' + (i + 1)).addEventListener('input', e => {
  const m = gainMode(); gains[m][i] = parseFloat(e.target.value); $('o' + (i + 1)).textContent = fmt(gains[m][i], i); applyGains();
});
$('bReset').addEventListener('click', () => { gains[gainMode()] = DEF[gainMode()].slice(); applyGains(); showSliders(); });

function place(t, o1, o2) {
  spot = t; pokedAt = -9;
  applyGains();
  sim.releaseOnEngage = true;
  sim.place(t, o1, o2, 0.6);
  rebuildCube();
  for (let k = 0; k < 4; k++) $('s' + k).classList.toggle('on', k === t);
  showSliders();
}
const OFF = [[2, 0], [-2, 0], [2, 0], [1.5, -1.5]];
function stopTour() { tour = false; $('bTour').classList.remove('on'); $('bTour').textContent = 'Auto tour'; }
for (let k = 0; k < 4; k++) $('s' + k).addEventListener('click', () => { stopTour(); place(k, OFF[k][0], OFF[k][1]); });
function poke(s) {
  const fw = sim.fw, e = fw.tgt_e1[fw.state === 'RUN' ? fw.tgt_act : fw.tgt_near];
  sim.kick(s * 15, Q.rot(sim.cube.q, e)); pokedAt = sim.cube.t;
}
$('bPokeL').addEventListener('click', () => { stopTour(); poke(-2); });
$('bPokeR').addEventListener('click', () => { stopTour(); poke(2); });
$('bPause').addEventListener('click', () => { paused = !paused; $('bPause').textContent = paused ? 'Play' : 'Pause'; });
document.querySelectorAll('[data-speed]').forEach(b => b.addEventListener('click', () => {
  speed = parseFloat(b.dataset.speed); document.querySelectorAll('[data-speed]').forEach(x => x.classList.toggle('on', x === b));
}));

// auto tour: each spot in turn, held a little off, let go, then poked
const TOUR = [{ t: 0, tap: 4.0, len: 8.5 }, { t: 1, tap: 3.5, len: 7.5 }, { t: 2, tap: 3.5, len: 7.5 }, { t: 3, tap: 5.0, len: 10.5 }];
function tourStart(i) { tourIdx = (i + TOUR.length) % TOUR.length; tourPoked = false; const s = TOUR[tourIdx]; place(s.t, OFF[s.t][0], OFF[s.t][1]); }
function tourStep() {
  if (!tour) return;
  const s = TOUR[tourIdx], t = sim.cube.t;
  if (!tourPoked && t >= s.tap && sim.fw.state === 'RUN') { poke(s.t === 1 ? -2 : 2); tourPoked = true; }
  if (t >= s.len) tourStart(tourIdx + 1);
}
$('bTour').addEventListener('click', () => {
  if (tour) { stopTour(); return; }
  tour = true; $('bTour').classList.add('on'); $('bTour').textContent = 'Stop tour'; tourStart(0);
});

// ---------- info tips ----------
const tip = $('tip'); let tipFor = null;
function showTip(b) {
  tipFor = b; tip.textContent = b.dataset.tip; tip.classList.add('show');
  const r = b.getBoundingClientRect(), w = tip.offsetWidth, h = tip.offsetHeight;
  let x = Math.max(8, Math.min(innerWidth - w - 8, r.left + r.width / 2 - w / 2));
  let y = r.top - h - 8; if (y < 8) y = r.bottom + 8;
  tip.style.left = x + 'px'; tip.style.top = y + 'px';
}
function hideTip() { tipFor = null; tip.classList.remove('show'); }
document.querySelectorAll('.info').forEach(b => {
  b.setAttribute('aria-label', b.dataset.tip);
  b.addEventListener('mouseenter', () => showTip(b)); b.addEventListener('mouseleave', hideTip);
  b.addEventListener('focus', () => showTip(b)); b.addEventListener('blur', hideTip);
  b.addEventListener('click', e => { e.preventDefault(); e.stopPropagation(); tipFor === b ? hideTip() : showTip(b); });
});
document.addEventListener('click', hideTip);
document.addEventListener('keydown', e => { if (e.key === 'Escape') hideTip(); });

// ---------- plot ----------
function plot(cv) {
  const dpr = Math.min(2, window.devicePixelRatio || 1), W = cv.clientWidth, H = cv.clientHeight;
  if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) { cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr); }
  const g = cv.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, W, H);
  const L = 26, R = 4, T = 4, B = 4, pw = W - L - R, ph = H - T - B, range = 6, span = 8;
  const log = sim.log, tEnd = log.length ? log[log.length - 1].t : 0, t0 = Math.max(0, tEnd - span);
  const y = v => T + ph / 2 - (Math.max(-range, Math.min(range, v)) / range) * ph / 2;
  g.font = '10px ' + css('--mono'); g.fillStyle = css('--muted'); g.strokeStyle = css('--line'); g.lineWidth = 1;
  for (const v of [-range, 0, range]) { g.beginPath(); g.moveTo(L, Math.round(y(v)) + .5); g.lineTo(W - R, Math.round(y(v)) + .5); g.stroke(); g.textAlign = 'right'; g.textBaseline = 'middle'; g.fillText((v > 0 ? '+' : '') + v + '°', L - 4, Math.min(H - 6, Math.max(6, y(v)))); }
  const run = r => r.state === 'RUN';
  for (const [col, get] of [[css('--k1'), r => r.t1], [css('--k3'), r => r.t2]]) {
    g.strokeStyle = col; g.lineWidth = 1.6; g.beginPath(); let first = true;
    for (const r of log) { if (r.t < t0) continue; if (!run(r)) { first = true; continue; } const xx = L + (r.t - t0) / span * pw, v = get(r); if (first) { g.moveTo(xx, y(v)); first = false; } else g.lineTo(xx, y(v)); }
    g.stroke();
  }
}

// ---------- caption + HUD ----------
const MAXRPM = HW.kv_rpm * HW.vbat;
function caption() {
  const fw = sim.fw, t = sim.cube.t, w = WHEELS[spot], W = w[0].toUpperCase() + w.slice(1), many = spot === 3;
  if (!PARTGEO) return 'Loading the cube…';
  if (sim.hold) return `Holding it near <b>${NAMES[spot]}</b>. The motors switch on once it is within 4° for 0.2 s.`;
  if (fw.state !== 'RUN') return `It fell over (past ${many ? '10° on the corner, or a wheel stuck at full power' : '25°'}). Pick a spot to try again.`;
  if (t - pokedAt < 1.6) return `<b>Poke!</b> ${W} ${many ? 'spin' : 'spins'} up to catch it.`;
  if (t < 2.5) return `Let go. ${W} ${many ? 'push' : 'pushes'} it upright.`;
  return `Balancing on <b>${NAMES[spot]}</b>, within ${Math.max(0.1, fw.err_deg).toFixed(1)}° of the balance point.`;
}
let capLast = '';
function hud() {
  const fw = sim.fw, st = sim.hold ? 'HELD' : fw.state;
  const hs = $('hState'); hs.textContent = st === 'RUN' ? 'Balancing' : st === 'HELD' ? 'Held' : st === 'ARM' ? 'Waiting' : 'Fallen';
  hs.className = 'chip ' + (st === 'RUN' ? 'run' : 'arm');
  $('hSpot').textContent = NAMES[spot].replace('the ', '');
  $('hErr').textContent = (fw.state === 'RUN' ? fw.err_deg : fw.near_deg).toFixed(1) + '° off';
  for (let m = 0; m < 3; m++) {
    const rpm = sim.cube.Om[m] * 60 / (2 * Math.PI), f = Math.max(-1, Math.min(1, rpm / MAXRPM));
    const el = $('m' + m); el.style.left = (f < 0 ? 50 + f * 50 : 50) + '%'; el.style.width = Math.abs(f) * 50 + '%';
    $('r' + m).textContent = Math.round(rpm) + ' rpm';
  }
  const c = caption(); if (c !== capLast) { $('caption').innerHTML = c; capLast = c; }
  plot($('plot'));
}

// ---------- loop ----------
let lastT = performance.now();
function frame(now) {
  const dt = Math.min(0.1, (now - lastT) / 1000); lastT = now;
  if (!paused && !document.hidden) { acc += dt * speed; while (acc >= 0.01) { sim.tick(); tourStep(); acc -= 0.01; } if (tour && !userOrbit) az += dt * speed * 0.12; }
  const c = sim.cube;
  body.position.set(...c.x); body.quaternion.set(c.q[1], c.q[2], c.q[3], c.q[0]);
  for (let m = 0; m < 3; m++) if (wheelMeshes[m]) { if (PARTGEO) wheelMeshes[m].rotation.z = -c.wheelAng[m]; else wheelMeshes[m].rotation.y = c.wheelAng[m]; }
  tgt.lerp(new THREE.Vector3(c.x[0], LOOKY, -c.x[1]), 0.08);
  camera.position.set(tgt.x + dist * Math.cos(el) * Math.sin(az), tgt.y + dist * Math.sin(el), tgt.z + dist * Math.cos(el) * Math.cos(az));
  camera.lookAt(tgt);
  sun.target.position.copy(tgt); sun.position.set(tgt.x + 0.6, 1.4, tgt.z + 0.8);
  resize(); renderer.render(scene, camera); hud();
  requestAnimationFrame(frame);
}
let userOrbit = false;
canvas.addEventListener('pointerdown', () => { userOrbit = true; });
// small screens: pull the camera back so the dock doesn't cover the cube
let LOOKY = -0.03; dist = 0.85;
if (innerWidth < 640) { dist = 1.3; el = 0.42; LOOKY = -0.08; }
tgt.y = LOOKY;
tour = true; $('bTour').classList.add('on'); $('bTour').textContent = 'Stop tour';
tourStart(0);
requestAnimationFrame(frame);
})();
