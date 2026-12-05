// Duct92 indoor drone: the digital twin of ../../drone (a 49 g ducted quad flown
// with an ELRS radio running Betaflight). The frame and prop guard are the real
// printed parts (STL exported from Fusion); flight follows Betaflight's modes:
//   ANGLE   - self-levelling, sticks set the tilt (40° max), the default for learning
//   HORIZON - self-levelling up to 60°
//   ACRO    - sticks set rotation rates (70°/s centre, 400°/s max), no levelling
// ANGLE and HORIZON add a game-only altitude assist (centred throttle holds height);
// in ACRO the throttle is raw, as on the real drone.
//
// Same shape as Hexapod (spawn, update, damage, center, forward, servoFrame,
// attachments, dispose) so the Game, bot and HUD can use it.
import * as THREE from 'three';
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js';
import { DRONE, GRAVITY } from './drone.config.js';
import { ARENA_HALF, OBSTACLES } from '../arena.js';

export const FLIGHT_MODES = ['ANGLE', 'HORIZON', 'ACRO'];

const FILES = {
  frame: new URL('../../cad/mesh/duct92_frame.stl', import.meta.url).href,
  guard: new URL('../../cad/mesh/duct92_guard.stl', import.meta.url).href,
};
let geos = null;
let loading = null;

/** CAD (mm, Z up, +Y forward, +X right) -> sim (m, Y up, +Z forward, +X left). */
function prep(g) {
  g.rotateX(-Math.PI / 2);
  g.rotateY(Math.PI);
  g.scale(0.001, 0.001, 0.001);
  g.computeVertexNormals();
  return g;
}

/** Load the printed-part meshes once. Resolves true if they loaded (else simple shapes are used). */
export function loadDroneMeshes() {
  if (!loading) {
    const loader = new STLLoader();
    loading = Promise.all(Object.entries(FILES).map(([k, url]) => loader.loadAsync(url).then((g) => [k, prep(g)])))
      .then((list) => {
        geos = Object.fromEntries(list);
        return true;
      })
      .catch(() => false);
  }
  return loading;
}

const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const rad = (d) => (d * Math.PI) / 180;
/** Betaflight-style rate curve: centre sensitivity + cubic growth to the max rate. */
const rateCurve = (x, c, m, expo) => {
  const a = Math.abs(x);
  const shaped = a * (1 - expo) + a * a * a * expo;
  return Math.sign(x) * rad(c * shaped + (m - c) * Math.pow(shaped, 3));
};

const _up = new THREE.Vector3();
const _c = new THREE.Vector3();
const _d = new THREE.Vector3();
const _e = new THREE.Euler(0, 0, 0, 'YXZ');
const _q = new THREE.Quaternion();
const _qt = new THREE.Quaternion();
const _w = new THREE.Vector3();

function mat(color, opts = {}) {
  return new THREE.MeshStandardMaterial({ color, roughness: 0.55, metalness: 0.1, ...opts });
}

export class Drone {
  constructor({ scene, world, terrain = null, name, color, isBot = false }) {
    this.type = 'drone';
    this.cfg = DRONE;
    this.name = name;
    this.isBot = isBot;
    this.world = world;
    this.terrain = terrain;
    this.scene = scene;
    this.color = color;
    this.maxHp = 100;
    this.hp = 100;
    this.alive = true;
    this.pos = new THREE.Vector3();
    this.v = new THREE.Vector3(); // world velocity
    this.vel = { x: 0, z: 0, w: 0 }; // body-frame, same convention as Hexapod (for the bot's lead)
    this.q = new THREE.Quaternion();
    this.yaw = 0;
    this.heading = 0;
    this.aimPitch = 0;
    this.attachments = { top: null, front: null };
    this.loadout = { top: 'none', front: 'none' };
    this.bodyId = world.add_body(DRONE.hitRadius);
    // camera framing (the drone is a lot smaller than the hexapod)
    this.cam = { back: 0.45, up: 0.14, close: 0.28, garage: 0.3 };

    this.root = new THREE.Group();
    this.root.name = name;
    scene.add(this.root);
    // body pivots about the collision centre; the model inside is offset back down
    this.body = new THREE.Group();
    this.body.position.y = DRONE.centerY;
    this.root.add(this.body);
    this.model = new THREE.Group();
    this.model.position.y = -DRONE.centerY;
    this.body.add(this.model);
    this.bodyMat = mat(color, { roughness: 0.45, emissive: 0x000000 });
    this.#build();
    this.spawn(0, 0, 0);
  }

  #build() {
    const c = DRONE;
    const guardMat = mat(0xffc53d, { roughness: 0.5 });
    if (geos) {
      const frame = new THREE.Mesh(geos.frame, this.bodyMat);
      const guard = new THREE.Mesh(geos.guard, guardMat);
      frame.castShadow = guard.castShadow = true;
      this.model.add(frame, guard);
    } else {
      // fallback: open ducts + base plate
      const ductGeo = new THREE.CylinderGeometry(c.duct.or, c.duct.or, c.duct.h, 32, 1, true);
      ductGeo.translate(0, c.duct.h / 2, 0);
      for (const [x, z] of this.#motorXZ()) {
        const d = new THREE.Mesh(ductGeo, new THREE.MeshStandardMaterial({ color: this.color, side: THREE.DoubleSide }));
        d.position.set(x, 0, z);
        this.model.add(d);
        const g = new THREE.Mesh(new THREE.RingGeometry(0.004, c.duct.or, 24), new THREE.MeshStandardMaterial({ color: 0xffc53d, wireframe: true }));
        g.rotation.x = -Math.PI / 2;
        g.position.set(x, c.guardY, z);
        this.model.add(g);
      }
      const plate = new THREE.Mesh(new THREE.BoxGeometry(0.063, 0.001, 0.063), this.bodyMat);
      plate.position.y = 0.0005;
      this.model.add(plate);
    }
    // reference electronics (same as the Fusion assembly)
    const fc = new THREE.Mesh(new THREE.BoxGeometry(0.032, 0.0016, 0.032), mat(0x1e7a46));
    fc.position.y = 0.0048;
    const batt = new THREE.Mesh(new THREE.BoxGeometry(0.0118, 0.0061, 0.0673), mat(0x2b5fbf));
    batt.position.set(0, 0.012, 0.00135);
    const led = new THREE.Mesh(new THREE.SphereGeometry(0.0025, 8, 6), new THREE.MeshStandardMaterial({ color: 0xffffff, emissive: 0x66ccff, emissiveIntensity: 1.5 }));
    led.position.set(0, 0.008, 0.016);
    this.model.add(fc, batt, led);
    this.led = led;

    // motors + props. Betaflight order, props-out: M1 rear-right CCW, M2 front-right CW,
    // M3 rear-left CW, M4 front-left CCW (sim +X is the drone's left)
    const motorMat = mat(0x2a2a2e, { metalness: 0.5, roughness: 0.4 });
    const bladeMat = new THREE.MeshStandardMaterial({ color: 0x222222, transparent: true, opacity: 0.85 });
    const blurMat = new THREE.MeshBasicMaterial({ color: 0x888888, transparent: true, opacity: 0, depthWrite: false });
    this.props = [];
    const spin = [1, -1, -1, 1]; // +1 = CCW seen from above
    this.#motorXZ().forEach(([x, z], i) => {
      const m = new THREE.Mesh(new THREE.CylinderGeometry(0.007, 0.007, 0.01, 16), motorMat);
      m.position.set(x, 0.0016 + 0.005, z);
      m.castShadow = true;
      this.model.add(m);
      const prop = new THREE.Group();
      prop.position.set(x, c.prop.y, z);
      for (let k = 0; k < 3; k++) {
        const b = new THREE.Mesh(new THREE.BoxGeometry(0.017, 0.0008, 0.006), bladeMat);
        b.position.x = 0.0105;
        b.rotation.x = 0.35 * spin[i];
        const arm = new THREE.Group();
        arm.rotation.y = (k * Math.PI * 2) / 3;
        arm.add(b);
        prop.add(arm);
      }
      const blur = new THREE.Mesh(new THREE.CircleGeometry(c.prop.r, 32), blurMat.clone());
      blur.rotation.x = -Math.PI / 2;
      prop.add(blur);
      this.model.add(prop);
      this.props.push({ group: prop, blur, dir: spin[i], angle: Math.random() * 6 });
    });
  }

  /** Motor centres M1..M4 in the sim frame (+X left, +Z forward). */
  #motorXZ() {
    const a = DRONE.motorOffset;
    return [[-a, -a], [-a, a], [a, -a], [a, a]];
  }

  setLoadout() {
    /* fixed design: no attachments */
  }

  spawn(x, z, yaw) {
    this.pos.set(x, this.ground(x, z), z);
    this.v.set(0, 0, 0);
    this.heading = this.yaw = yaw;
    this.q.setFromEuler(_e.set(0, yaw, 0, 'YXZ'));
    this.hp = this.maxHp;
    this.alive = true;
    this.armed = false;
    this.mode = 0;
    this.turtle = false;
    this.flipped = false;
    this.flipT = 0;
    this.landed = true;
    this.throttle = 0;
    this.thrust = 0;
    this.flightTime = 0;
    this.warnT = 0;
    this.hitFlash = 0;
    this.battery = { soc: 1, v: DRONE.battery.vFull, a: 0, mAh: 0 };
    this.#sync();
  }

  damage(amount, from) {
    if (!this.alive) return;
    this.hp = Math.max(0, this.hp - amount);
    this.hitFlash = 1;
    this.lastHitBy = from;
    if (this.hp <= 0) {
      this.alive = false;
      this.armed = false;
    }
  }

  forward(out = new THREE.Vector3()) {
    return out.set(Math.sin(this.yaw), 0, Math.cos(this.yaw));
  }

  ground(x, z) {
    return this.terrain ? this.terrain.height(x, z) : 0;
  }

  /* ---------------- radio switches ---------------- */

  #switches(cmd, game) {
    const say = (t, time = 1.4) => game?.banner?.('', t, time, true);
    if (cmd.cycleMode) {
      this.mode = (this.mode + 1) % 3;
      say(`Flight mode: ${FLIGHT_MODES[this.mode]}`);
    }
    if (cmd.gait != null && cmd.gait !== this.mode) {
      this.mode = cmd.gait;
      say(`Flight mode: ${FLIGHT_MODES[this.mode]}`);
    }
    if (cmd.toggleBalance || cmd.gaitStep) {
      this.turtle = !this.turtle;
      say(this.turtle ? 'TURTLE on: arm, then push a stick to flip over' : 'TURTLE off');
    }
    if (cmd.toggleTerrain) {
      if (this.armed) {
        this.armed = false;
        say('DISARMED');
      } else if (!this.landed) say('Cannot arm in the air');
      else if (this.battery.v < DRONE.battery.vCutoff) say('Battery flat: restart to swap the pack');
      else if (this.flipped && !this.turtle) say('Upside down: switch TURTLE on first (B / GAIT)');
      else {
        this.armed = true;
        say(this.flipped ? 'ARMED (turtle): push a stick toward the side to flip' : `ARMED · ${FLIGHT_MODES[this.mode]}`);
      }
    }
  }

  /* ---------------- flight ---------------- */

  update(dt, cmd, game) {
    if (this.alive) this.#switches(cmd, game);
    const n = 4; // sub-steps for stable collisions
    for (let i = 0; i < n; i++) this.#step(dt / n, cmd, game);
    this.#battery(dt, game);
    if (this.armed && !this.landed) this.flightTime += dt;
    this.hitFlash = Math.max(0, this.hitFlash - dt * 4);
    this.bodyMat.emissive.setRGB(this.hitFlash * 0.9, this.hitFlash * 0.25, this.hitFlash * 0.1);
    // props
    for (const p of this.props) {
      const speed = this.armed && !this.flipped ? 40 + 260 * this.throttle : this.armed ? 30 : 0;
      p.angle += p.dir * speed * dt;
      p.group.rotation.y = p.angle;
      p.blur.material.opacity = Math.min(0.35, speed / 600);
    }
    this.led.material.emissive.setHex(this.armed ? 0xff3b3b : 0x66ccff);
    this.#sync();
  }

  #step(dt, cmd, game) {
    const c = DRONE;
    const m = c.massKg;
    const roll = clamp(cmd.moveX || 0, -1, 1); // + = left
    const pitch = clamp(cmd.moveZ || 0, -1, 1); // + = forward
    const yawS = clamp(cmd.turn || 0, -1, 1); // + = turn left
    const climb = clamp((cmd.aim || 0) + (cmd.heightRate || 0), -1, 1);
    const R = c.rates;

    // turtle: flip back over while armed and upside down
    if (this.flipped) {
      this.throttle = 0;
      if (this.armed && this.turtle && Math.hypot(roll, pitch) > 0.3) {
        this.flipT += dt;
        if (this.flipT > 0.6) {
          this.flipped = false;
          this.flipT = 0;
          this.armed = false;
          this.q.setFromEuler(_e.set(0, this.heading, 0, 'YXZ'));
          game?.banner?.('', 'Flipped! Disarm, turn TURTLE off, re-arm', 2, true);
        }
      }
    }

    let thrust = 0;
    up(this.q);
    if (this.armed && !this.flipped && this.alive) {
      // attitude
      if (this.mode === 2) {
        _w.set(rateCurve(pitch, R.centerDeg, R.maxDeg, R.expo), rateCurve(yawS, R.yawCenterDeg, R.yawMaxDeg, R.expo), -rateCurve(roll, R.centerDeg, R.maxDeg, R.expo));
        const ang = _w.length() * dt;
        if (ang > 0) this.q.multiply(_q.setFromAxisAngle(_w.normalize(), ang)).normalize();
        this.heading = _e.setFromQuaternion(this.q, 'YXZ').y;
      } else if (!this.landed || climb > 0.05) {
        const lim = rad(this.mode === 0 ? c.angleLimitDeg : c.horizonLimitDeg);
        this.heading += rateCurve(yawS, R.yawCenterDeg, R.yawMaxDeg, R.expo) * dt;
        _qt.setFromEuler(_e.set(pitch * lim, this.heading, -roll * lim, 'YXZ'));
        this.q.slerp(_qt, 1 - Math.exp(-dt / c.attitudeTau));
      }
      up(this.q);
      // throttle
      const sag = clamp(Math.pow(this.battery.v / 3.9, 1.5), 0.2, 1.1);
      let thr;
      if (this.mode === 2) {
        thr = climb >= 0 ? c.hoverThrottle + climb * (1 - c.hoverThrottle) : c.hoverThrottle * (1 + climb);
      } else if (this.landed && climb <= 0.05) {
        thr = c.idleThrottle;
      } else {
        // altitude assist (game aid): centred stick holds height, tilt compensated
        const vzWanted = climb * 1.3;
        thr = (c.hoverThrottle / sag + 0.35 * (vzWanted - this.v.y)) / Math.max(0.45, _up.y);
      }
      this.throttle = clamp(thr, c.idleThrottle, 1);
      thrust = this.throttle * c.thrustMaxN * sag;
    } else {
      this.throttle = 0;
    }
    this.thrust = thrust;

    // forces
    _d.copy(_up).multiplyScalar(thrust);
    _d.y -= m * GRAVITY;
    _d.addScaledVector(this.v, -c.dragNs);
    this.v.addScaledVector(_d, dt / m);
    if (!this.alive) this.v.multiplyScalar(1 - dt * 0.5);
    this.pos.addScaledVector(this.v, dt);

    this.#collide(dt, game);
  }

  #collide(dt, game) {
    const c = DRONE;
    const r = c.bodyRadius;
    let impact = 0;
    const center = _c.set(this.pos.x, this.pos.y + c.centerY, this.pos.z);
    const bounce = (nx, ny, nz, restitution = 0.3) => {
      const vn = this.v.x * nx + this.v.y * ny + this.v.z * nz;
      if (vn < 0) {
        impact = Math.max(impact, -vn);
        this.v.x -= (1 + restitution) * vn * nx;
        this.v.y -= (1 + restitution) * vn * ny;
        this.v.z -= (1 + restitution) * vn * nz;
      }
    };
    let support = false;

    // floor (frame underside on the ground)
    const g = this.ground(this.pos.x, this.pos.z);
    if (this.pos.y <= g) {
      center.y += g - this.pos.y;
      if (this.v.y < 0) impact = Math.max(impact, -this.v.y);
      this.v.y = Math.max(0, this.v.y);
      support = true;
    }
    // box obstacles (pillar, crates, low walls)
    for (const [ox, oz, sx, sy, sz] of OBSTACLES) {
      const px = clamp(center.x, ox - sx / 2, ox + sx / 2);
      const py = clamp(center.y, 0, sy);
      const pz = clamp(center.z, oz - sz / 2, oz + sz / 2);
      let dx = center.x - px;
      let dy = center.y - py;
      let dz = center.z - pz;
      const dist = Math.hypot(dx, dy, dz);
      if (dist >= r) continue;
      if (dist < 1e-6) {
        dx = 0;
        dy = 1;
        dz = 0;
      } else {
        dx /= dist;
        dy /= dist;
        dz /= dist;
      }
      center.x += dx * (r - dist);
      center.y += dy * (r - dist);
      center.z += dz * (r - dist);
      if (dy > 0.7) {
        if (this.v.y < 0) impact = Math.max(impact, -this.v.y);
        this.v.y = Math.max(0, this.v.y);
        support = true;
      } else bounce(dx, dy, dz);
    }
    // room walls and ceiling
    const lim = ARENA_HALF - r;
    if (center.x > lim) (center.x = lim), bounce(-1, 0, 0);
    if (center.x < -lim) (center.x = -lim), bounce(1, 0, 0);
    if (center.z > lim) (center.z = lim), bounce(0, 0, -1);
    if (center.z < -lim) (center.z = -lim), bounce(0, 0, 1);
    if (center.y > c.ceiling - r) (center.y = c.ceiling - r), bounce(0, -1, 0);
    // other robots and targets (bump them)
    for (const t of game?.targets?.() ?? []) {
      if (t === this || !t.alive) continue;
      t.center(_d);
      const rr = r + (t.cfg?.hitRadius ?? 0.1) * 0.8;
      const dx = center.x - _d.x;
      const dy = center.y - _d.y;
      const dz = center.z - _d.z;
      const dist = Math.hypot(dx, dy, dz);
      if (dist >= rr || dist < 1e-6) continue;
      center.x += (dx / dist) * (rr - dist);
      center.y += (dy / dist) * (rr - dist);
      center.z += (dz / dist) * (rr - dist);
      const before = impact;
      bounce(dx / dist, dy / dist, dz / dist, 0.4);
      if (impact > 1.2 && impact > before) t.damage?.(impact * 4, this);
    }
    this.pos.set(center.x, center.y - c.centerY, center.z);

    // resting on something: friction, settle level unless upside down
    this.landed = support && this.v.y <= 0.05;
    if (this.landed) {
      const k = Math.min(1, dt * 10);
      this.v.x -= this.v.x * k;
      this.v.z -= this.v.z * k;
      if (!this.armed || this.flipped || this.throttle <= c.idleThrottle + 1e-3) {
        _qt.setFromEuler(_e.set(0, this.heading, this.flipped ? Math.PI : 0, 'YXZ'));
        this.q.slerp(_qt, Math.min(1, dt * 12));
      }
    }

    // hits: the ducts and guard turn most bumps into bounces
    if (impact > DRONE.breakSpeed && this.alive) {
      this.damage(this.hp, null);
      game?.audio?.play('boom');
      game?.banner?.('', `Crashed at ${impact.toFixed(1)} m/s: drone broken`, 2.5, true);
    } else if (impact > DRONE.crashSpeed && !this.flipped) {
      this.damage(impact * 6, null);
      this.armed = false;
      this.flipped = true;
      this.heading = this.yaw;
      game?.audio?.play('clank');
      game?.banner?.('', 'Crash! Upside down: TURTLE (B) + arm (V) + push a stick', 2.5, true);
    } else if (impact > 1.0) {
      this.damage((impact - 1) * 4, null);
      game?.audio?.play('hit');
      if (game?.effects) game.effects.sparks(center.clone(), 0xffd27a, 4);
    }
  }

  #battery(dt, game) {
    const b = DRONE.battery;
    const bat = this.battery;
    const w = DRONE.massKg * GRAVITY;
    const tw = this.thrust / w;
    // power ~ thrust^1.5, scaled so a hover matches the design budget (about 16.9 W)
    const p = (this.armed && !this.flipped ? Math.max(0.8, (DRONE.hoverPowerW - 0.6) * Math.pow(Math.max(tw, 0), 1.5)) : 0) + 0.6;
    const ocv = 3.3 + 1.05 * Math.pow(Math.max(bat.soc, 0), 0.8);
    bat.a = p / Math.max(3.0, bat.v);
    bat.soc = Math.max(0, bat.soc - (bat.a * dt) / 3600 / b.capacityAh);
    bat.mAh += (bat.a * dt) / 3.6;
    bat.v = ocv - bat.a * b.rInt;
    this.warnT -= dt;
    if (this.armed && bat.v < b.vWarn && this.warnT <= 0) {
      this.warnT = 6;
      game?.audio?.play('whoosh');
      game?.banner?.('', `LOW BATTERY ${bat.v.toFixed(2)} V: land now`, 2, true);
    }
  }

  #sync() {
    this.root.position.copy(this.pos);
    this.body.quaternion.copy(this.q);
    this.yaw = _e.setFromQuaternion(this.q, 'YXZ').y;
    const s = Math.sin(this.yaw);
    const co = Math.cos(this.yaw);
    this.vel.x = this.v.x * co - this.v.z * s;
    this.vel.z = this.v.x * s + this.v.z * co;
    this.center(_c);
    this.world.set_body(this.bodyId, _c.x, _c.y, _c.z, this.alive);
  }

  center(out = new THREE.Vector3()) {
    return out.set(this.pos.x, this.pos.y + DRONE.centerY, this.pos.z);
  }

  /** HUD rows (same format as attachment HUDs). */
  hudRows() {
    const b = this.battery;
    const low = b.v < DRONE.battery.vWarn;
    return [
      { label: 'Battery', bar: b.soc, barColor: low ? 'var(--bad)' : 'var(--ok)', note: `${b.v.toFixed(2)} V · ${Math.round(b.mAh)} mAh` },
      { label: 'Throttle', bar: this.throttle, barColor: '#ffc53d', note: this.armed ? (this.flipped ? 'TURTLE' : FLIGHT_MODES[this.mode]) : 'disarmed (V)' },
    ];
  }

  /** Telemetry panel laid out like the radio's duct92.lua screen. */
  telemetryHtml() {
    const b = this.battery;
    const pct = Math.round(b.soc * 100);
    const t = this.flightTime;
    const mmss = `${Math.floor(t / 60)}:${String(Math.floor(t % 60)).padStart(2, '0')}`;
    const alt = Math.max(0, this.pos.y - this.ground(this.pos.x, this.pos.z));
    const spd = Math.hypot(this.v.x, this.v.y, this.v.z);
    const state = !this.alive ? 'BROKEN' : this.flipped ? 'FLIPPED' : this.armed ? 'ARMED' : 'DISARMED';
    const cls = !this.alive || this.flipped ? 'bad' : this.armed ? 'auto' : 'manual';
    return `
      <div class="t-row"><b class="t-mode ${cls}">${state}</b><span>${FLIGHT_MODES[this.mode]}</span><span class="${this.turtle ? 'lit' : 'dim'}">TURTLE</span></div>
      <div class="t-row"><span class="${b.v < DRONE.battery.vWarn ? 'bad' : ''}">${b.v.toFixed(2)} V</span><span>${pct}%</span><span>${b.a.toFixed(1)} A</span></div>
      <div class="t-row"><span>alt ${alt.toFixed(2)} m</span><span>${spd.toFixed(1)} m/s</span><span>⏱ ${mmss}</span></div>`;
  }

  servoFrame() {
    return []; // no servos: the real drone is driven by its ESC, not the USB twin link
  }

  dispose() {
    this.root.removeFromParent();
    this.world.set_body(this.bodyId, 0, -100, 0, false);
  }
}

function up(q) {
  return _up.set(0, 1, 0).applyQuaternion(q);
}
