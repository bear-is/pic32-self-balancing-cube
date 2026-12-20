// ---------- three.js scene ----------
const canvas = $('view');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
renderer.shadowMap.enabled = true;
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(40, 1, 0.01, 20);
const world = new THREE.Group(); world.rotation.x = -Math.PI / 2; scene.add(world); // physics z-up -> three y-up
scene.add(new THREE.HemisphereLight(0xffffff, 0x445566, 0.75));
const sun = new THREE.DirectionalLight(0xffffff, 0.75);
sun.position.set(0.6, 1.4, 0.8); sun.castShadow = true;
sun.shadow.mapSize.set(1024, 1024);
Object.assign(sun.shadow.camera, { left: -0.4, right: 0.4, top: 0.4, bottom: -0.4, near: 0.1, far: 4 });
scene.add(sun); scene.add(sun.target);

const floorMat = new THREE.MeshStandardMaterial({ roughness: 0.95 });
const floor = new THREE.Mesh(new THREE.PlaneGeometry(30, 30), floorMat);
floor.receiveShadow = true; world.add(floor);
let grid = null;
function buildGrid() {
  if (grid) world.remove(grid);
  grid = new THREE.GridHelper(2, 40, new THREE.Color(css('--grid')), new THREE.Color(css('--grid')));
  grid.rotation.x = Math.PI / 2; grid.position.z = 0.0005; world.add(grid);
}

const body = new THREE.Group(); world.add(body);
let wheelMeshes = [], frameMats = [], wheelMats = [];
let PARTGEO = null;
const PARTCOL = { side: 0xeeeeea, rw: 0xe6e8ee, corner: 0x3b3f45, mholder: 0xd9dbe0, bchold: 0xe8e6df, chold: 0xe8e6df, bh2: 0xe8e6df, bh1: 0xe8e6df, led: 0xf3e9a0 };
(window.CUBE_PARTS_B64 ? Promise.resolve(window.CUBE_PARTS_B64) : fetch('parts.txt').then(r => { if (!r.ok) throw new Error(r.status); return r.text(); })).then(t => {
  const bs = atob(t.trim()), ab = new ArrayBuffer(bs.length), u8 = new Uint8Array(ab);
  for (let i = 0; i < bs.length; i++) u8[i] = bs.charCodeAt(i);
  PARTGEO = {};
  for (const [k, me] of Object.entries(window.CUBE_PARTS.meshes)) {
    const q = new Int16Array(ab, me.offset, me.count * 3), f = new Float32Array(q.length);
    for (let i = 0; i < q.length; i++) f[i] = q[i] * me.scale;
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(f, 3)); g.computeVertexNormals();
    PARTGEO[k] = g;
  }
  rebuildCube();
}).catch(() => {});
// Black M3 screws: four per plate into the corner pieces (24), plus the three that hang the battery holder.
function addScrews(loc, mt) {
  const head = new THREE.CylinderGeometry(2.75, 2.75, 3, 16), sock = new THREE.CylinderGeometry(1.3, 1.3, 3.2, 6);
  const black = new THREE.MeshStandardMaterial({ color: 0x151618, roughness: 0.35, metalness: 0.5 });
  const pit = new THREE.MeshStandardMaterial({ color: 0x000000, roughness: 1 });
  const up = new THREE.Vector3(0, 1, 0);
  const put = (pos, n) => {
    const g = new THREE.Group(); g.position.copy(pos); g.quaternion.setFromUnitVectors(up, n);
    const hd = new THREE.Mesh(head, black); hd.castShadow = true; g.add(hd);
    const sk = new THREE.Mesh(sock, pit); sk.position.y = 0.2; g.add(sk);
    loc.add(g);
  };
  const E = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  for (let i = 0; i < 3; i++) for (const sg of [-1, 1]) {
    const n = new THREE.Vector3(...E[i]).multiplyScalar(sg), u = new THREE.Vector3(...E[(i + 1) % 3]), w = new THREE.Vector3(...E[(i + 2) % 3]);
    for (const a of [-58, 58]) for (const b of [-58, 58]) put(n.clone().multiplyScalar(77.5).addScaledVector(u, a).addScaledVector(w, b), n);
  }
  // the three screws through the middle of the top plates into the holder's tabs
  for (const s of mt.tabScrews) {
    const h = s.hits.slice(); let k = 0; for (let i = 1; i < 3; i++) if (Math.abs(h[i]) > Math.abs(h[k])) k = i;
    const n = new THREE.Vector3(); n.setComponent(k, Math.sign(h[k])); h[k] = Math.sign(h[k]) * 77.5;
    put(new THREE.Vector3(...h), n);
  }
}
function rebuildStl(inner, c, A) {
  const loc = new THREE.Group();
  loc.quaternion.setFromRotationMatrix(new THREE.Matrix4().makeBasis(new THREE.Vector3(...A[0]), new THREE.Vector3(...A[2]), new THREE.Vector3(...A[1])));
  loc.scale.setScalar(0.001); inner.add(loc);
  const mats = {};
  const mat = k => mats[k] || (mats[k] = new THREE.MeshStandardMaterial({ color: PARTCOL[k], roughness: 0.75, metalness: 0.02, side: THREE.DoubleSide }));
  const tagIdx = { A: 0, B: 1, C: 2 }, cols = ['--wa', '--wb', '--wc'];
  wheelMeshes = []; wheelMats = [];
  for (const ins of window.CUBE_PARTS.instances) {
    const holder = new THREE.Object3D(); holder.matrixAutoUpdate = false; holder.matrix.fromArray(ins.m); loc.add(holder);
    if (ins.group === 'wheel') {
      const m = tagIdx[ins.tag];
      const wm = new THREE.MeshStandardMaterial({ color: new THREE.Color(css(cols[m])), roughness: 0.55, side: THREE.DoubleSide });
      const spin = new THREE.Group(); holder.add(spin);
      const mesh = new THREE.Mesh(PARTGEO.wheel, wm); mesh.castShadow = true; spin.add(mesh);
      // the screws with their nuts: 32 holes at r 57.5 mm; with 24 screws, two gaps of 4 empty holes on opposite sides (2 arcs of 12 screws)
      const nScr = Math.max(0, Math.round(c.hw.screwsPerWheel)), sg = new THREE.CylinderGeometry(3.5, 3.5, 9, 6), sm = new THREE.MeshStandardMaterial({ color: 0x55595f, metalness: 0.6, roughness: 0.4 });
      for (let i = 0; i < nScr; i++) { const a = nScr === 24 ? (4 + i + (i >= 12 ? 4 : 0)) / 32 * Math.PI * 2 : (i + 0.5) / nScr * Math.PI * 2; const sc = new THREE.Mesh(sg, sm); sc.rotation.x = Math.PI / 2; sc.position.set(57.5 * Math.cos(a), 57.5 * Math.sin(a), 2.5); spin.add(sc); }
      wheelMeshes[m] = spin; wheelMats[m] = wm;
      // motor below the hub (wheel z points inwards)
      const mot = new THREE.Mesh(new THREE.CylinderGeometry(21, 21, 25, 28), new THREE.MeshStandardMaterial({ color: 0x2c3036, roughness: 0.5, metalness: 0.4 }));
      mot.rotation.x = Math.PI / 2; mot.position.z = 28.2; mot.castShadow = true; holder.add(mot);
    } else {
      const mesh = new THREE.Mesh(PARTGEO[ins.part], mat(ins.part)); mesh.castShadow = true; holder.add(mesh);
    }
  }
  // battery in the holder, MCU board on top (from the STL assembly)
  const mt = window.CUBE_PARTS.mount;
  const basis = new THREE.Matrix4().makeBasis(new THREE.Vector3(...mt.x), new THREE.Vector3(...mt.y), new THREE.Vector3(...mt.z));
  const bat = new THREE.Mesh(new THREE.BoxGeometry(70, 34, 18), new THREE.MeshStandardMaterial({ color: 0x3b4048, roughness: 0.6 }));
  bat.quaternion.setFromRotationMatrix(basis); bat.position.set(...mt.battery); bat.castShadow = true; loc.add(bat);
  const pcb = new THREE.Mesh(new THREE.BoxGeometry(68, 50, 2), new THREE.MeshStandardMaterial({ color: 0x24613a, roughness: 0.7 }));
  pcb.quaternion.setFromRotationMatrix(basis); pcb.position.set(...mt.mcu); loc.add(pcb);
  addScrews(loc, mt);
  // balance corner marker
  const dot = new THREE.Mesh(new THREE.SphereGeometry(4, 16, 12), new THREE.MeshStandardMaterial({ color: new THREE.Color(css('--corner')) }));
  dot.position.set(76, 76, 76); loc.add(dot);
  frameMats = [];
}
function rebuildCube() {
  while (body.children.length) body.remove(body.children[0]);
  showMass();
  if (PARTGEO) { const c0 = sim.cube, inner0 = new THREE.Group(); inner0.position.set(-c0.com[0], -c0.com[1], -c0.com[2]); body.add(inner0); rebuildStl(inner0, c0, c0.ax); applyTheme(); return; }
  const c = sim.cube, s = c.hw.side, A = c.ax, com = c.com;
  const inner = new THREE.Group(); inner.position.set(-com[0], -com[1], -com[2]); body.add(inner);
  // frame: box aligned with the wheel axes (basis A, C, B is right-handed)
  const basis = new THREE.Matrix4().makeBasis(new THREE.Vector3(...A[0]), new THREE.Vector3(...A[2]), new THREE.Vector3(...A[1]));
  const box = new THREE.Group(); box.quaternion.setFromRotationMatrix(basis); inner.add(box);
  const panelMat = new THREE.MeshStandardMaterial({ transparent: true, opacity: 0.16, roughness: 0.4, depthWrite: false, side: THREE.DoubleSide });
  const edgeMat = new THREE.LineBasicMaterial();
  frameMats = [panelMat, edgeMat];
  const g = new THREE.BoxGeometry(s, s, s);
  const shell = new THREE.Mesh(g, panelMat); shell.castShadow = true; box.add(shell);
  box.add(new THREE.LineSegments(new THREE.EdgesGeometry(g), edgeMat));
  // electronics block + battery as a hint of mass
  const pcb = new THREE.Mesh(new THREE.BoxGeometry(s * 0.45, s * 0.3, s * 0.12), new THREE.MeshStandardMaterial({ color: 0x2b5d3a, roughness: 0.7 }));
  pcb.castShadow = true; box.add(pcb);
  // balance corner marker
  const pc = V.mul(V.add(V.add(A[0], A[1]), A[2]), s / 2);
  const dot = new THREE.Mesh(new THREE.SphereGeometry(s * 0.035, 16, 12), new THREE.MeshStandardMaterial({ color: new THREE.Color(css('--corner')) }));
  dot.position.set(...pc); inner.add(dot);
  // wheels
  wheelMeshes = []; wheelMats = [];
  const cols = ['--wa', '--wb', '--wc'];
  for (let m = 0; m < 3; m++) {
    const holder = new THREE.Group();
    holder.position.set(...c.wheelPos[m]);
    holder.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), new THREE.Vector3(...A[m]));
    inner.add(holder);
    const spin = new THREE.Group(); holder.add(spin);
    const r = c.hw.rWheel;
    const mat = new THREE.MeshStandardMaterial({ color: new THREE.Color(css(cols[m])), roughness: 0.45, metalness: 0.2 });
    const rim = new THREE.Mesh(new THREE.TorusGeometry(r * 0.9, r * 0.1, 10, 48), mat); rim.rotation.x = Math.PI / 2; rim.castShadow = true;
    const disc = new THREE.Mesh(new THREE.CylinderGeometry(r * 0.82, r * 0.82, 0.003, 40), new THREE.MeshStandardMaterial({ color: 0x888f98, transparent: true, opacity: 0.5 }));
    const spoke = new THREE.Mesh(new THREE.BoxGeometry(r * 1.6, 0.006, r * 0.14), mat);
    spin.add(rim, disc, spoke);
    const motor = new THREE.Mesh(new THREE.CylinderGeometry(r * 0.38, r * 0.38, 0.02, 24), new THREE.MeshStandardMaterial({ color: 0x30363d, roughness: 0.6 }));
    motor.position.y = c.hw.wheelSide * (c.hw.wheelInset - c.hw.motorInset); holder.add(motor);
    wheelMeshes.push(spin); wheelMats.push(mat);
  }
  applyTheme();
}
function applyTheme() {
  renderer.setClearColor(new THREE.Color(css('--bg'))); scene.fog = new THREE.Fog(new THREE.Color(css('--bg')), 1.4, 4.5);
  floorMat.color = new THREE.Color(css('--floor'));
  if (frameMats.length) { frameMats[0].color = new THREE.Color(css('--frame')); frameMats[1].color = new THREE.Color(css('--frame')); }
  ['--wa', '--wb', '--wc'].forEach((n, i) => { if (wheelMats[i]) wheelMats[i].color = new THREE.Color(css(n)); });
  buildGrid();
}
const mq = window.matchMedia('(prefers-color-scheme: dark)');
if (mq.addEventListener) mq.addEventListener('change', () => setTimeout(applyTheme, 30));
new MutationObserver(() => setTimeout(applyTheme, 30)).observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });

// orbit camera
let az = 0.9, el = 0.32, dist = 0.75; const tgt = new THREE.Vector3(0, 0.1, 0);
const ptrs = new Map(); let pinch0 = 0;
canvas.addEventListener('pointerdown', e => { canvas.setPointerCapture(e.pointerId); ptrs.set(e.pointerId, [e.clientX, e.clientY]); if (ptrs.size === 2) { const [a, b] = [...ptrs.values()]; pinch0 = Math.hypot(a[0] - b[0], a[1] - b[1]); } });
canvas.addEventListener('pointermove', e => {
  if (!ptrs.has(e.pointerId)) return;
  const p = ptrs.get(e.pointerId);
  if (ptrs.size === 1) { az -= (e.clientX - p[0]) * 0.008; el = Math.max(-0.1, Math.min(1.45, el + (e.clientY - p[1]) * 0.006)); }
  ptrs.set(e.pointerId, [e.clientX, e.clientY]);
  if (ptrs.size === 2) { const [a, b] = [...ptrs.values()]; const d = Math.hypot(a[0] - b[0], a[1] - b[1]); if (pinch0) dist = Math.max(0.25, Math.min(3, dist * pinch0 / d)); pinch0 = d; }
});
const up = e => { ptrs.delete(e.pointerId); pinch0 = 0; };
canvas.addEventListener('pointerup', up); canvas.addEventListener('pointercancel', up);
canvas.addEventListener('wheel', e => { if (EMBED && !e.ctrlKey) return; e.preventDefault(); dist = Math.max(0.25, Math.min(3, dist * Math.exp(e.deltaY * 0.001))); }, { passive: false });

function resize() {
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (canvas.width !== Math.round(w * renderer.getPixelRatio()) || canvas.height !== Math.round(h * renderer.getPixelRatio())) {
    renderer.setSize(w, h, false); camera.aspect = w / Math.max(1, h); camera.updateProjectionMatrix();
  }
}

