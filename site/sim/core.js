/* Cube reaction-wheel simulator core.
 * Body frame = IMU frame (all firmware vectors are in it).
 * Physics: rigid cube + 3 reaction wheels, penalty ground contact on the 8 corners
 * with stick/slip friction. Controller: a port of the firmware's balancing loop
 * (the Timer3 interrupt in main.c), run every 10 ms on simulated IMU readings. */
(function (root) {
'use strict';
const DEG2RAD = 0.01745329, RAD2DEG = 57.29578;

// ---------- small vector / quaternion helpers ----------
const V = {
  add: (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]],
  sub: (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]],
  mul: (a, s) => [a[0] * s, a[1] * s, a[2] * s],
  dot: (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2],
  cross: (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]],
  len: a => Math.hypot(a[0], a[1], a[2]),
  norm: a => { const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / l, a[1] / l, a[2] / l]; },
};
const M3 = {
  mulv: (m, v) => [m[0] * v[0] + m[1] * v[1] + m[2] * v[2], m[3] * v[0] + m[4] * v[1] + m[5] * v[2], m[6] * v[0] + m[7] * v[1] + m[8] * v[2]],
  inv(m) {
    const [a, b, c, d, e, f, g, h, i] = m;
    const A = e * i - f * h, B = -(d * i - f * g), C = d * h - e * g;
    const det = a * A + b * B + c * C;
    return [A / det, -(b * i - c * h) / det, (b * f - c * e) / det,
            B / det, (a * i - c * g) / det, -(a * f - c * d) / det,
            C / det, -(a * h - b * g) / det, (a * e - b * d) / det];
  },
};
const Q = { // [w,x,y,z], body -> world
  rot(q, v) {
    const [w, x, y, z] = q;
    const t = [2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])];
    return [v[0] + w * t[0] + (y * t[2] - z * t[1]), v[1] + w * t[1] + (z * t[0] - x * t[2]), v[2] + w * t[2] + (x * t[1] - y * t[0])];
  },
  conj: q => [q[0], -q[1], -q[2], -q[3]],
  mul(a, b) {
    return [a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
  },
  norm: q => { const l = Math.hypot(...q); return q.map(x => x / l); },
  fromAxisAngle(ax, ang) { const s = Math.sin(ang / 2); const n = V.norm(ax); return [Math.cos(ang / 2), n[0] * s, n[1] * s, n[2] * s]; },
  fromUnitVectors(a, b) { // rotation taking a to b
    const d = V.dot(a, b);
    if (d < -0.999999) { let ax = V.cross([1, 0, 0], a); if (V.len(ax) < 1e-6) ax = V.cross([0, 1, 0], a); return Q.fromAxisAngle(ax, Math.PI); }
    const c = V.cross(a, b); return Q.norm([1 + d, c[0], c[1], c[2]]);
  },
};

// ---------- firmware constants (main.c) ----------
const FW = {
  EDGE_AXIS: [-0.4096, 0.7089, -0.5742],
  EDGE_A_BALANCE_DEG: -70.83,
  AXM: [[0.4096, -0.7089, 0.5742], [-0.8134, 0.0012, 0.5817], [0.4131, 0.7053, 0.5761]],
  CORNER_UP: [-0.0057, 0.0254, -0.9997],
  K1: 160, K2: 10.5, K3: 0.016,
  CK1: 100, CK2: 12, CK3: 0.016, Kyaw: 0.002,
  BEMF_TAU: 0.7, BEMF_BETA: 1.0,      // corner motor model ('m tau beta')
  PWM_SCALE: 5000 / 255, PWM_LIMIT: 5000, LOOP_MS: 10,
  GYRO_AMOUNT_RUN: 0.996, GYRO_AMOUNT_ARM: 0.98, GYRO_RATE_ALPHA: 0.4,
  ENGAGE_DEG: 4.0, ENGAGE_TICKS: 20, CUTOFF_DEG: 25.0,
  CORNER_CUTOFF_DEG: 10.0, SAT_TICKS: 60, // corner: past 10 deg, or a wheel at full PWM for 0.6 s
};

// ---------- hardware model ----------
const HW_DEFAULT = {
  side: 0.152,         // m, cube edge length (side plate STL)
  massBody: 0.42,      // kg: printed frame ~285 g, 3S LiPo ~45 g, PIC32+BLE+IMU+wiring ~60 g, frame screws ~30 g
  massMotor: 0.11,     // kg each, Nidec 24H
  motorInset: 0.015,   // m, motor centre in from its face
  wheelSide: 1,        // +1: wheels on the faces that meet at the balance corner
  bodyShape: 0.24,     // I = shape * m * s^2  (solid cube 1/6=0.167, thin shell 5/18=0.278)
  massWheel: 0.107,    // kg each: printed wheel ~27 g + 24 x (M4 screw + 2 nuts) ~80 g at r 57.5 mm
  rWheel: 0.0632,      // m, outer radius (wheel STL 126.4 mm)
  wheelRimFrac: 0.76,  // J = frac * m r^2 -> 3.2e-4 kg m^2 from STL + 24 bolts
  wheelInset: 0.03,    // m, wheel plane distance in from its face
  comOffsetMode: 'partsA', // default: parts COM nudged so edge A balances at the measured -70.83; 'parts' (on the corner diagonal: B and C balance at their geometric setpoints, as on the real cube), 'measured', 'center'
  vbat: 12.29,         // V
  kv_rpm: 600,         // rpm per volt (no-load), Nidec 24H guess; 600 keeps B/C stable like the real cube (400 drifts and falls ~40 s)
  rMotor: 2.0,         // ohm, winding resistance
  wheelFriction: 2e-5, // N m s / rad, bearing viscous drag
  maxRpm: 9000,
  gyroNoise: 0.05,     // deg/s rms
  accNoise: 0.003,     // g rms
  pwmFlip: [1, 1, 1],  // physical motor polarity (firmware msign is separate)
  // used when the STL assembly (PARTS) is loaded:
  plaDensity: 1.1,     // g/cm3 effective for the printed parts (PLA 1.24 x ~90% fill on thin parts)
  massBattery: 0.085,  // kg, 3S LiPo on the holder at the top corner
  massElec: 0.06,      // kg, PIC32 board + Bluefruit + IMU + regulator, on the holder
  massWiring: 0.02,    // kg, spread around the centre
  screwsPerWheel: 24,  // M4 screw + 2 nuts each, at r 57.5 mm (32 holes, 24 filled: 2 arcs of 12, gaps of 4 opposite)
  screwGrams: 3.35,    // g per screw + 2 nuts
  frameScrewGrams: 24, // g, screws holding plates to the 8 corners
};

// Local STL assembly frame -> body (IMU) frame: local x -> wheel A axis, local z -> B, local y -> C.
// The balance corner is local (+,+,+). Built from the cube's STL parts.
function partsMassProps(info, h, A) {
  const R = [A[0][0], A[2][0], A[1][0], A[0][1], A[2][1], A[1][1], A[0][2], A[2][2], A[1][2]]; // columns A0, A2, A1
  const toB = v => M3.mulv(R, v);
  let mass = 0, S = [0, 0, 0];
  const I = [0, 0, 0, 0, 0, 0, 0, 0, 0]; // local frame, g mm^2, about the cube centre
  const add = (m, c, Ic) => {
    mass += m; S = V.add(S, V.mul(c, m));
    const r2 = V.dot(c, c);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) I[i * 3 + j] += (Ic ? Ic[i * 3 + j] : 0) + m * ((i === j ? r2 : 0) - c[i] * c[j]);
  };
  const cyl = (m, r, len, n) => { // solid cylinder inertia about its centre, axis n
    const ia = 0.5 * m * r * r, it = m * (3 * r * r + len * len) / 12, o = [];
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) o.push(it * (i === j ? 1 : 0) + (ia - it) * n[i] * n[j]);
    return o;
  };
  const tagN = { A: [1, 0, 0], B: [0, 0, 1], C: [0, 1, 0] };
  const wheel = { mass: 0, J: 0 };
  const groups = {};
  for (const p of info.parts) {
    const m = p.vol_cm3 * h.plaDensity;
    const Ic = p.I_per_g.flat().map(x => x * m);
    add(m, p.com, Ic);
    groups[p.part] = (groups[p.part] || 0) + m;
    if (p.group === 'wheel') {
      const n = tagN[p.tag];
      let J = 0; for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) J += n[i] * Ic[i * 3 + j] * n[j];
      wheel.mass = m; wheel.J = J;
    }
  }
  // wheel screws: a ring at r 57.5 mm, 2.5 mm inside the rim plane
  const ms = h.screwsPerWheel * h.screwGrams, rs = 57.5;
  for (const t of ['A', 'B', 'C']) {
    const n = tagN[t], ia = ms * rs * rs, it = ia / 2, o = [];
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) o.push(it * (i === j ? 1 : 0) + (ia - it) * n[i] * n[j]);
    add(ms, V.mul(n, 66.1), o);
  }
  wheel.mass += ms; wheel.J += ms * rs * rs;
  // motors (stators + rotors): cylinder r 21 mm, 25 mm long, inside the motor holder
  const mm = h.massMotor * 1000;
  for (const t of ['A', 'B', 'C']) add(mm, V.mul(tagN[t], 40.4), cyl(mm, 21, 25, tagN[t]));
  // battery in the holder, MCU board on top of the holder's platform (positions from the STL assembly)
  const mt = info.mount, d = mt.z;
  add(h.massBattery * 1000, mt.battery, cyl(h.massBattery * 1000, 18, 70, mt.x));
  add(h.massElec * 1000, mt.mcu, cyl(h.massElec * 1000, 30, 4, d));
  add(h.massWiring * 1000, [0, 0, 0], [1, 0, 0, 0, 1, 0, 0, 0, 1].map(x => x * h.massWiring * 1000 * 900));
  // frame screws at the 8 corners
  for (let i = 0; i < 3; i++) for (const sg of [-1, 1]) for (const a of [-58, 58]) for (const b of [-58, 58]) {
    const p = [0, 0, 0]; p[i] = sg * 72; p[(i + 1) % 3] = a; p[(i + 2) % 3] = b; add(h.frameScrewGrams / 24, p, null);
  }
  const comL = V.mul(S, 1 / mass);
  // to body frame, SI units
  const Rt = [R[0], R[3], R[6], R[1], R[4], R[7], R[2], R[5], R[8]];
  const mul = (X, Y) => { const o = []; for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) { let s = 0; for (let k = 0; k < 3; k++) s += X[i * 3 + k] * Y[k * 3 + j]; o.push(s); } return o; };
  const Ib = mul(mul(R, I), Rt).map(x => x * 1e-9);
  return {
    mass: mass / 1000, comParts: V.mul(toB(comL), 0.001), Icentre: Ib, Jw: wheel.J * 1e-9, wheelMass: wheel.mass / 1000,
    wheelPos: [[1, 0, 0], [0, 0, 1], [0, 1, 0]].map(n => V.mul(toB(n), 0.0686)),
    motorPos: [[1, 0, 0], [0, 0, 1], [0, 1, 0]].map(n => V.mul(toB(n), 0.0404)),
    breakdown: Object.assign({}, groups, { wheelScrews: 3 * ms, motors: 3 * mm, battery: h.massBattery * 1000, electronics: h.massElec * 1000, wiring: h.massWiring * 1000, frameScrews: h.frameScrewGrams }),
    R,
  };
}

function orthonormalize(ax) { // symmetric orthonormalization (polar), closest orthonormal triad
  let A = ax.map(v => V.norm(v));
  for (let it = 0; it < 20; it++) {
    const n = [];
    for (let i = 0; i < 3; i++) {
      let v = A[i].slice();
      for (let j = 0; j < 3; j++) if (j !== i) v = V.sub(v, V.mul(A[j], 0.5 * V.dot(A[i], A[j])));
      n.push(V.norm(v));
    }
    A = n;
  }
  return A;
}

function edgeUpFromAngle(deg) { // port of edge_up_from_angle()
  const n = V.norm(FW.EDGE_AXIS);
  const ab = n.map(Math.abs);
  let e = [0, 0, 0];
  if (ab[0] <= ab[1] && ab[0] <= ab[2]) e[0] = 1; else if (ab[1] <= ab[2]) e[1] = 1; else e[2] = 1;
  const u = V.norm(V.sub(e, V.mul(n, V.dot(e, n))));
  const v = V.cross(n, u);
  const c = Math.cos(deg * DEG2RAD), s = Math.sin(deg * DEG2RAD);
  return [0, 1, 2].map(k => c * u[k] - s * v[k]);
}

// ---------- firmware port (main.c) ----------
class Firmware {
  constructor() { this.reset(); }
  reset() {
    this.K1 = FW.K1; this.K2 = FW.K2; this.K3 = FW.K3;
    this.CK1 = FW.CK1; this.CK2 = FW.CK2; this.CK3 = FW.CK3; this.Kyaw = FW.Kyaw;
    this.bemf_tau = FW.BEMF_TAU; this.bemf_beta = FW.BEMF_BETA; this.model_on = false;
    this.speed_model = [0, 0, 0]; this.sat_ticks = 0;
    this.spd_leak = 0; this.msign = [1, 1, 1];
    this.edgeADeg = FW.EDGE_A_BALANCE_DEG;
    this.targetsInit();
    this.up_est = FW.CORNER_UP.slice(); this.up_initialized = false;
    this.tilt1 = 0; this.tilt2 = 0; this.rate1 = 0; this.rate2 = 0;
    this.wspd = [0, 0, 0]; this.wpwm = [0, 0, 0]; this.out = [0, 0, 0]; this.brake = true;
    this.state = 'ARM'; this.auto_rearm = true; this.engage_count = 0;
    this.tgt_act = 3; this.tgt_near = 3; this.near_deg = 180; this.err_deg = 0;
  }
  targetsInit() {
    const A = FW.AXM;
    this.tgt_up = [];
    for (let m = 0; m < 3; m++) {
      const j = (m + 1) % 3, k = (m + 2) % 3;
      this.tgt_up.push(V.norm(V.mul(V.add(A[j], A[k]), -1)));
    }
    this.tgt_up[0] = edgeUpFromAngle(this.edgeADeg);
    this.tgt_up.push(V.norm(FW.CORNER_UP));
    this.tgt_e1 = []; this.tgt_e2 = [];
    for (let t = 0; t < 4; t++) {
      const up = this.tgt_up[t] = V.norm(this.tgt_up[t]);
      const ref = A[t === 3 ? 0 : t];
      const e1 = V.norm(V.sub(ref, V.mul(up, V.dot(ref, up))));
      this.tgt_e1[t] = e1; this.tgt_e2[t] = V.cross(up, e1);
    }
  }
  setOut(m, pwm) { // motor_out()
    pwm = Math.max(-FW.PWM_LIMIT, Math.min(FW.PWM_LIMIT, pwm));
    const dt = FW.LOOP_MS * 0.001;
    if (this.model_on) { // corner motor model: the wheel settles at the speed this PWM holds
      this.speed_model[m] += (pwm - this.speed_model[m]) * (dt / this.bemf_tau);
      this.wspd[m] = Math.trunc(this.speed_model[m] * (this.bemf_tau / dt));
    } else this.wspd[m] += pwm;
    if (this.spd_leak > 0) this.wspd[m] -= Math.trunc(this.wspd[m] * this.spd_leak);
    this.wpwm[m] = pwm;
    this.out[m] = this.msign[m] * pwm;
  }
  stopAll() { this.out = [0, 0, 0]; this.brake = true; }
  step(acc, gyro) { // acc: raw counts, gyro: deg/s
    const dt = FW.LOOP_MS * 0.001;
    const ga = this.state === 'RUN' ? FW.GYRO_AMOUNT_RUN : FW.GYRO_AMOUNT_ARM;
    let a = acc.slice(); const al = V.len(a); const w = gyro;
    if (al > 1) {
      a = V.mul(a, 1 / al);
      if (!this.up_initialized) { this.up_est = a.slice(); this.up_initialized = true; }
      else {
        const wr = V.mul(w, DEG2RAD);
        const c = V.cross(this.up_est, wr);
        let u = V.add(this.up_est, V.mul(c, dt));
        const k = 1 - ga;
        u = V.add(u, V.mul(V.sub(a, u), k));
        this.up_est = V.norm(u);
      }
    }
    let best = 0, bd = -2;
    for (let t = 0; t < 4; t++) { const d = V.dot(this.up_est, this.tgt_up[t]); if (d > bd) { bd = d; best = t; } }
    if (bd > 1) bd = 1;
    this.near_deg = Math.acos(bd) * RAD2DEG; this.tgt_near = best;

    const t = this.state === 'RUN' ? this.tgt_act : best;
    const us = this.tgt_up[t];
    const th = V.cross(this.up_est, us);
    let t1 = V.dot(th, this.tgt_e1[t]) * RAD2DEG, t2 = V.dot(th, this.tgt_e2[t]) * RAD2DEG;
    if (V.dot(this.up_est, us) < 0) { t1 = t2 = 180; }
    const r1 = V.dot(w, this.tgt_e1[t]), r2 = V.dot(w, this.tgt_e2[t]);
    const RA = FW.GYRO_RATE_ALPHA;
    this.rate1 = RA * r1 + (1 - RA) * this.rate1;
    this.rate2 = RA * r2 + (1 - RA) * this.rate2;
    this.tilt1 = t1; this.tilt2 = t2;
    const mag = Math.hypot(t1, t2); this.err_deg = mag;

    if (this.state === 'ARM') {
      if (this.near_deg < FW.ENGAGE_DEG) {
        if (++this.engage_count >= FW.ENGAGE_TICKS) {
          this.tgt_act = best; this.wspd = [0, 0, 0]; this.wpwm = [0, 0, 0];
          this.model_on = this.bemf_tau > 0 && best === 3; this.speed_model = [0, 0, 0]; this.sat_ticks = 0;
          this.rate1 = r1; this.rate2 = r2; this.out = [0, 0, 0]; this.brake = false;
          this.state = 'RUN';
          if (this.onEngage) this.onEngage(best);
        }
      } else this.engage_count = 0;
    } else if (this.state === 'RUN') {
      // edges: past 25 deg ends the run; corner: past 10 deg or a wheel at full PWM
      // for 0.6 s, then it re-arms (the sim also re-arms after an edge fall if auto_rearm)
      const corner = this.tgt_act === 3;
      if (corner && this.wpwm.some(p => Math.abs(p) >= FW.PWM_LIMIT)) this.sat_ticks++; else this.sat_ticks = 0;
      if (mag > (corner ? FW.CORNER_CUTOFF_DEG : FW.CUTOFF_DEG) || this.sat_ticks >= FW.SAT_TICKS) {
        this.stopAll(); this.wspd = [0, 0, 0]; this.wpwm = [0, 0, 0]; this.engage_count = 0;
        this.state = (corner || this.auto_rearm) ? 'ARM' : 'FALLEN';
        if (this.onFall) this.onFall();
        return;
      }
      const PS = FW.PWM_SCALE;
      if (this.tgt_act !== 3) {
        const m = this.tgt_act;
        const u = -(this.K1 * PS * t1 + this.K2 * PS * this.rate1) + this.K3 * this.wspd[m];
        this.setOut(m, Math.trunc(u));
        for (let o = 0; o < 3; o++) if (o !== m) { this.out[o] = 0; this.wpwm[o] = 0; this.wspd[o] = 0; }
      } else {
        const e1 = this.tgt_e1[3], e2 = this.tgt_e2[3];
        const p1 = this.CK1 * PS * t1 + this.CK2 * PS * this.rate1;
        const p2 = this.CK1 * PS * t2 + this.CK2 * PS * this.rate2;
        const T = [0, 1, 2].map(k => -(p1 * e1[k] + p2 * e2[k]));
        let S = [0, 0, 0];
        for (let m = 0; m < 3; m++) S = V.add(S, V.mul(FW.AXM[m], this.wspd[m]));
        const sy = V.dot(S, us);
        const Sp = V.sub(S, V.mul(us, sy));
        const pw = [0, 1, 2].map(m => {
          const am = FW.AXM[m];
          return Math.trunc(V.dot(T, am) + this.CK3 * V.dot(Sp, am) - this.Kyaw * sy * V.dot(am, us)
            + (this.model_on ? this.bemf_beta * this.speed_model[m] : 0));
        });
        for (let m = 0; m < 3; m++) this.setOut(m, pw[m]);
      }
    }
  }
}

// ---------- physics ----------
class Cube {
  constructor(hw) { this.configure(hw || HW_DEFAULT); }
  configure(hw) {
    this.hw = Object.assign({}, HW_DEFAULT, hw);
    const h = this.hw, s = h.side;
    this.ax = orthonormalize(FW.AXM);          // physical wheel axes / face normals
    const A = this.ax;
    // geometric corners relative to the cube centre
    this.cornersC = [];
    for (const i of [-1, 1]) for (const j of [-1, 1]) for (const k of [-1, 1])
      this.cornersC.push(V.add(V.add(V.mul(A[0], i * s / 2), V.mul(A[1], j * s / 2)), V.mul(A[2], k * s / 2)));
    // wheel and motor centres (relative to cube centre): on the three faces that meet at the balance corner
    const sd = h.wheelSide;
    const PARTS = (typeof globalThis !== 'undefined' && globalThis.CUBE_PARTS) || null;
    if (PARTS) return this.configureFromParts(PARTS, h, A);
    this.wheelPos = A.map(a => V.mul(a, sd * (s / 2 - h.wheelInset)));
    this.motorPos = A.map(a => V.mul(a, sd * (s / 2 - h.motorInset)));
    const M = h.massBody, mw = h.massWheel, mm = h.massMotor;
    this.mass = M + 3 * mw + 3 * mm;
    // centre of mass from the parts (frame/battery/electronics at the centre)
    let cp = [0, 0, 0];
    for (let m = 0; m < 3; m++) cp = V.add(cp, V.add(V.mul(this.wheelPos[m], mw), V.mul(this.motorPos[m], mm)));
    this.comParts = V.mul(cp, 1 / this.mass);
    this.com = [0, 0, 0];
    if (h.comOffsetMode === 'parts') this.com = this.comParts.slice();
    if (h.comOffsetMode === 'partsA') this.com = this.partsComNudged();
    if (h.comOffsetMode === 'measured') this.com = this.measuredCom();
    if (Array.isArray(h.comOffsetMode)) this.com = h.comOffsetMode.slice();
    this.corners = this.cornersC.map(c => V.sub(c, this.com)); // relative to COM
    // inertia about the COM in body frame
    let I = [0, 0, 0, 0, 0, 0, 0, 0, 0];
    const Ib = h.bodyShape * M * s * s;
    I[0] += Ib; I[4] += Ib; I[8] += Ib;
    const addPoint = (m, r) => { // parallel axis
      const r2 = V.dot(r, r);
      for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) I[i * 3 + j] += m * ((i === j ? r2 : 0) - r[i] * r[j]);
    };
    addPoint(M, V.mul(this.com, -1)); // frame + battery + electronics at the centre
    for (let m = 0; m < 3; m++) { // motors as short cylinders (r 12 mm)
      const Im = 0.5 * mm * 0.012 * 0.012;
      I[0] += Im; I[4] += Im; I[8] += Im;
      addPoint(mm, V.sub(this.motorPos[m], this.com));
    }
    this.Jw = h.wheelRimFrac * mw * h.rWheel * h.rWheel;
    const Jt = 0.5 * this.Jw;           // wheel inertia about a diameter (approx.)
    for (let m = 0; m < 3; m++) {
      const a = A[m];
      for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++)
        I[i * 3 + j] += Jt * (i === j ? 1 : 0) + (this.Jw - Jt) * a[i] * a[j];
      addPoint(mw, V.sub(this.wheelPos[m], this.com));
    }
    this.I = I;
    const Ir = I.slice();
    for (let m = 0; m < 3; m++) for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) Ir[i * 3 + j] -= this.Jw * A[m][i] * A[m][j];
    this.IrInv = M3.inv(Ir);
    // motor
    this.ke = 60 / (2 * Math.PI * h.kv_rpm); // V s/rad (= kt)
    this.reset();
  }
  configureFromParts(info, h, A) {
    const p = partsMassProps(info, h, A);
    this.massProps = p;
    this.mass = p.mass; this.comParts = p.comParts; this.wheelPos = p.wheelPos; this.motorPos = p.motorPos;
    this.com = [0, 0, 0];
    if (h.comOffsetMode === 'parts') this.com = this.comParts.slice();
    if (h.comOffsetMode === 'partsA') this.com = this.partsComNudged();
    if (h.comOffsetMode === 'measured') this.com = this.measuredCom();
    if (Array.isArray(h.comOffsetMode)) this.com = h.comOffsetMode.slice();
    this.corners = this.cornersC.map(c => V.sub(c, this.com));
    const I = p.Icentre.slice(), c = this.com, r2 = V.dot(c, c);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) I[i * 3 + j] -= this.mass * ((i === j ? r2 : 0) - c[i] * c[j]);
    this.I = I; this.Jw = p.Jw;
    const Ir = I.slice();
    for (let m = 0; m < 3; m++) for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) Ir[i * 3 + j] -= this.Jw * A[m][i] * A[m][j];
    this.IrInv = M3.inv(Ir);
    this.ke = 60 / (2 * Math.PI * h.kv_rpm);
    this.reset();
  }
  partsComNudged() {
    // parts COM, moved the least so edge A balances at the firmware's edge-A setpoint (the one measured on the real cube)
    const A = this.ax, s = this.hw.side, ue = new Firmware().tgt_up[0];
    const pe = V.mul(V.add(A[1], A[2]), s / 2); // a point on the edge-A pivot line
    const n = V.norm(V.cross(A[0], ue));
    const d = V.dot(V.sub(this.comParts, pe), n);
    return V.sub(this.comParts, V.mul(n, d));
  }
  measuredCom() {
    // where the COM must be for the firmware's edge-A and corner up vectors to be the true balance points
    const A = this.ax, s = this.hw.side;
    const fw = new Firmware();
    const uc = fw.tgt_up[3], ue = fw.tgt_up[0];
    const dc = V.add(V.mul(V.add(V.add(A[0], A[1]), A[2]), s / 2), V.mul(uc, s * Math.sqrt(3) / 2));
    let de = V.add(V.mul(V.add(A[1], A[2]), s / 2), V.mul(ue, s / Math.SQRT2));
    de = V.sub(de, V.mul(A[0], V.dot(de, A[0])));
    const sum = V.add(dc, de);
    return V.sub(sum, V.mul(A[0], 0.5 * V.dot(sum, A[0]))); // (I - P_A/2)(dc+de)
  }
  reset() {
    this.q = [1, 0, 0, 0]; this.x = [0, 0, 0.3]; this.v = [0, 0, 0]; this.w = [0, 0, 0];
    this.Om = [0, 0, 0]; this.wheelAng = [0, 0, 0];
    this.anchors = new Array(8).fill(null);
    this.t = 0; this.accW = [0, 0, 0]; this.lastV = [0, 0, 0];
    this.extF = null; this.extT = null;
  }
  // pose the cube so body vector `upB` points straight up and its lowest point touches the floor
  placeUp(upB, yaw) {
    let q = Q.fromUnitVectors(V.norm(upB), [0, 0, 1]);
    q = Q.mul(Q.fromAxisAngle([0, 0, 1], yaw || 0), q);
    this.q = Q.norm(q);
    let zmin = Infinity;
    for (const c of this.corners) zmin = Math.min(zmin, Q.rot(this.q, c)[2]);
    this.x = [0, 0, -zmin + 1e-5];
    this.v = [0, 0, 0]; this.w = [0, 0, 0];
    this.anchors = new Array(8).fill(null);
  }
  upBody() { return Q.rot(Q.conj(this.q), [0, 0, 1]); }
  imu(rng) {
    const g = [0, 0, -9.81];
    const f = Q.rot(Q.conj(this.q), V.sub(this.accW, g)); // specific force, body
    const n = () => (rng ? rng() : 0);
    const h = this.hw;
    const acc = f.map(x => (x / 9.81 + n() * h.accNoise) * 16384);
    const gyro = this.w.map(x => x * RAD2DEG + n() * h.gyroNoise);
    return { acc, gyro };
  }
  substep(dt, pwm, brake) {
    const h = this.hw, A = this.ax;
    // forces in world
    let F = [0, 0, -9.81 * this.mass];
    let Tw = [0, 0, 0]; // world torque about COM
    const k = 3e4, c = 250, kt = 3e4, ct = 150, mu = 0.8;
    for (let i = 0; i < 8; i++) {
      const r = Q.rot(this.q, this.corners[i]);
      const p = V.add(this.x, r);
      if (p[2] < 0) {
        const vp = V.add(this.v, V.cross(Q.rot(this.q, this.w), r));
        let fn = -k * p[2] - c * vp[2];
        if (fn < 0) fn = 0;
        if (!this.anchors[i]) this.anchors[i] = [p[0], p[1]];
        let fx = -kt * (p[0] - this.anchors[i][0]) - ct * vp[0];
        let fy = -kt * (p[1] - this.anchors[i][1]) - ct * vp[1];
        const ft = Math.hypot(fx, fy), fmax = mu * fn;
        if (ft > fmax && ft > 0) { // slip: drag the anchor along
          const s = fmax / ft; fx *= s; fy *= s;
          this.anchors[i] = [p[0] + fx / kt, p[1] + fy / kt];
        }
        const fc = [fx, fy, fn];
        F = V.add(F, fc); Tw = V.add(Tw, V.cross(r, fc));
      } else this.anchors[i] = null;
    }
    if (this.extF) { F = V.add(F, this.extF.F); Tw = V.add(Tw, V.cross(Q.rot(this.q, this.extF.r), this.extF.F)); }
    // motors (body frame). +pwm pushes the body along +a_m, wheel the other way.
    const tau = [0, 0, 0];
    for (let m = 0; m < 3; m++) {
      const duty = (pwm[m] * h.pwmFlip[m]) / 5000;
      let tq = this.ke * (duty * h.vbat - this.ke * this.Om[m]) / h.rMotor;
      if (brake) tq = -this.ke * this.ke * this.Om[m] / (0.3 * h.rMotor);
      tau[m] = tq - h.wheelFriction * this.Om[m];
    }
    const Tb = Q.rot(Q.conj(this.q), Tw);
    // H = I w - sum J Om a
    let H = M3.mulv(this.I, this.w);
    for (let m = 0; m < 3; m++) H = V.sub(H, V.mul(A[m], this.Jw * this.Om[m]));
    let rhs = V.sub(Tb, V.cross(this.w, H));
    for (let m = 0; m < 3; m++) rhs = V.add(rhs, V.mul(A[m], tau[m]));
    const wd = M3.mulv(this.IrInv, rhs);
    for (let m = 0; m < 3; m++) {
      const omd = V.dot(A[m], wd) + tau[m] / this.Jw;
      this.Om[m] += omd * dt;
      const lim = h.maxRpm * 2 * Math.PI / 60;
      this.Om[m] = Math.max(-lim, Math.min(lim, this.Om[m]));
      this.wheelAng[m] += (V.dot(A[m], this.w) - this.Om[m]) * dt;
    }
    this.w = V.add(this.w, V.mul(wd, dt));
    const acc = V.mul(F, 1 / this.mass);
    this.v = V.add(this.v, V.mul(acc, dt));
    this.x = V.add(this.x, V.mul(this.v, dt));
    this.accW = acc;
    const ww = this.w; // body rates: q' = q * (0, w)/2
    const dq = Q.mul(this.q, [0, ww[0], ww[1], ww[2]]);
    this.q = Q.norm(this.q.map((qi, i) => qi + 0.5 * dq[i] * dt));
    this.t += dt;
  }
}

// ---------- simulation wrapper ----------
function gaussRng(seed) {
  let s = seed || 12345;
  const u = () => { s = (s * 1664525 + 1013904223) >>> 0; return (s + 0.5) / 4294967296; };
  return () => Math.sqrt(-2 * Math.log(u())) * Math.cos(2 * Math.PI * u());
}

class Sim {
  constructor(hw) {
    this.cube = new Cube(hw); this.fw = new Firmware(); this.rng = gaussRng(7);
    this.sub = 20; this.hold = null; this.releaseOnEngage = true;
    this.fw.onEngage = () => { if (this.releaseOnEngage) this.hold = null; };
    this.log = [];
  }
  // put the cube near target t (0..2 edges, 3 corner), firmware tilt offsets off1/off2 deg; held until release
  place(t, off1, off2, yaw) {
    const fw = this.fw, us = fw.tgt_up[t];
    const phi = V.add(V.mul(fw.tgt_e1[t], -(off1 || 0) * DEG2RAD), V.mul(fw.tgt_e2[t], -(off2 || 0) * DEG2RAD));
    const ang = V.len(phi);
    const up = ang > 1e-9 ? Q.rot(Q.fromAxisAngle(phi, ang), us) : us.slice();
    this.cube.reset(); this.cube.placeUp(up, yaw || 0.6);
    this.hold = { q: this.cube.q.slice(), x: this.cube.x.slice() };
    const keep = { K1: fw.K1, K2: fw.K2, K3: fw.K3, CK1: fw.CK1, CK2: fw.CK2, CK3: fw.CK3, Kyaw: fw.Kyaw, bemf_tau: fw.bemf_tau, bemf_beta: fw.bemf_beta, msign: fw.msign.slice(), spd_leak: fw.spd_leak, edgeADeg: fw.edgeADeg };
    fw.reset(); Object.assign(fw, keep); fw.targetsInit();
    this.log = [];
  }
  release() { this.hold = null; }
  kick(degPerSec, dirWorld) { // tap: sudden tilt rate about a world axis
    const c = this.cube; this.hold = null;
    const wb = Q.rot(Q.conj(c.q), V.mul(V.norm(dirWorld), degPerSec * DEG2RAD));
    c.w = V.add(c.w, wb);
  }
  tick() { // one 10 ms control period
    const c = this.cube, fw = this.fw;
    const { acc, gyro } = c.imu(this.rng);
    fw.step(acc, gyro);
    const dt = FW.LOOP_MS * 0.001 / this.sub;
    for (let i = 0; i < this.sub; i++) {
      if (this.hold) { c.q = this.hold.q.slice(); c.x = this.hold.x.slice(); c.v = [0, 0, 0]; c.w = [0, 0, 0]; c.accW = [0, 0, 0]; }
      c.substep(dt, fw.out, fw.brake);
    }
    if (this.hold) { c.q = this.hold.q.slice(); c.x = this.hold.x.slice(); c.v = [0, 0, 0]; c.w = [0, 0, 0]; c.accW = [0, 0, 0]; }
    const rpm = c.Om.map(o => o * 60 / (2 * Math.PI));
    const rec = { t: c.t, t1: fw.tilt1, t2: fw.tilt2, pwm: fw.wpwm.slice(), rpm, state: fw.state, tgt: fw.state === 'RUN' ? fw.tgt_act : fw.tgt_near, near: fw.near_deg, held: !!this.hold };
    this.log.push(rec); if (this.log.length > 6000) this.log.shift();
    return rec;
  }
}

const api = { V, Q, FW, HW_DEFAULT, Firmware, Cube, Sim, DEG2RAD, RAD2DEG };
if (typeof module !== 'undefined') module.exports = api; else root.CubeSim = api;
})(this);
