// Game: owns the renderer, the Rust physics world, the robots, the camera and
// the HUD, and runs the main loop.
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { World } from './core.js';
import { buildArena, ARENA_HALF, SPAWN_Z, TargetDummy } from './arena.js';
import { robotById } from './robots/index.js';
import { Effects, Audio } from './fx.js';
import { Input } from './input.js';
import { BotBrain } from './bot.js';
import { TwinPanel } from './twin.js';
import { GAITS } from './robots/hexapod.control.js';
import { HoopCourse } from './course.js';

// touch radio-switch labels per robot (the same three buttons drive different switches)
const SWITCH_LABELS = {
  hexapod: { mode: 'MODE', gait: 'GAIT', terrain: 'TERR' },
  drone: { mode: 'MODE', gait: 'TURTLE', terrain: 'ARM' },
};

const PLAYER_COLOR = 0xff7a1a;
const BOT_COLOR = 0x3aa0ff;
const CAMERA_MODES = ['chase', 'close', 'top', 'orbit'];
const isTouch = matchMedia('(pointer: coarse)').matches;

export class Game {
  constructor() {
    this.canvas = document.getElementById('view');
    this.state = 'menu';
    this.hq = !isTouch;
    this.#setupRenderer();
    this.effects = new Effects(this.scene);
    this.audio = new Audio();
    this.input = new Input(this.canvas, document.getElementById('touch'));
    this.twin = new TwinPanel(document.getElementById('twin'));
    this.camMode = 'chase';
    this.robots = [];
    this.dummies = [];
    this.bots = [];
    this.player = null;
    this.settings = null;
    this.over = false;
    this.lastTime = performance.now();
    this.#bindHud();
  }

  #setupRenderer() {
    const r = new THREE.WebGLRenderer({ canvas: this.canvas, antialias: true, powerPreference: 'high-performance' });
    r.outputColorSpace = THREE.SRGBColorSpace;
    r.toneMapping = THREE.ACESFilmicToneMapping;
    r.toneMappingExposure = 1.05;
    this.renderer = r;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x1b1e23);
    this.scene.fog = new THREE.Fog(0x1b1e23, 9, 22);
    this.camera = new THREE.PerspectiveCamera(60, 1, 0.02, 60);
    this.camera.position.set(0.8, 0.6, -1.2);

    this.scene.add(new THREE.HemisphereLight(0xdfe8ff, 0x30302a, 1.1));
    const sun = new THREE.DirectionalLight(0xffffff, 2.2);
    sun.position.set(3, 6, 2);
    sun.shadow.mapSize.set(2048, 2048);
    const s = ARENA_HALF + 1;
    Object.assign(sun.shadow.camera, { left: -s, right: s, top: s, bottom: -s, near: 0.5, far: 20 });
    sun.shadow.bias = -0.0005;
    sun.shadow.normalBias = 0.01;
    this.scene.add(sun);
    this.sun = sun;

    this.orbit = new OrbitControls(this.camera, this.canvas);
    this.orbit.enabled = false;
    this.orbit.enableDamping = true;
    this.orbit.maxPolarAngle = Math.PI * 0.49;
    this.orbit.minDistance = 0.3;
    this.orbit.maxDistance = 12;

    this.applyQuality();
    const resize = () => {
      const w = innerWidth;
      const h = innerHeight;
      this.renderer.setSize(w, h, false);
      this.camera.aspect = w / h;
      this.camera.fov = w < h ? 72 : 60;
      this.camera.updateProjectionMatrix();
    };
    addEventListener('resize', resize);
    addEventListener('orientationchange', () => setTimeout(resize, 200));
    resize();
  }

  applyQuality() {
    const dpr = Math.min(devicePixelRatio || 1, this.hq ? 2 : 1.5);
    this.renderer.setPixelRatio(dpr);
    this.renderer.shadowMap.enabled = this.hq;
    this.renderer.shadowMap.type = THREE.PCFShadowMap;
    this.sun.castShadow = this.hq;
    this.scene.traverse((o) => {
      if (o.isMesh && o.material && !o.material.transparent) {
        o.castShadow = this.hq;
        o.receiveShadow = this.hq;
      }
      if (o.material) o.material.needsUpdate = true;
    });
  }

  /* ---------------- world & robots ---------------- */

  #resetWorld() {
    for (const r of this.robots) r.dispose();
    for (const d of this.dummies) d.dispose();
    this.arena?.removeFromParent();
    this.terrain?.free();
    this.world?.free();
    this.effects.clear();
    this.course?.dispose();
    this.course = null;
    this.robots = [];
    this.dummies = [];
    this.bots = [];
    this.world = new World(ARENA_HALF);
    const ground = this.settings?.ground ?? 'flat';
    this.arena = buildArena(this.scene, this.world, { shadows: this.hq, ground, seed: (this.settings?.seed ?? 7) | 0 });
    this.terrain = this.arena.userData.terrain;
  }

  #makeRobot(robotId, opts) {
    const def = robotById(robotId);
    const r = def.create({ scene: this.scene, world: this.world, terrain: this.terrain, ...opts });
    r.team = opts.team;
    this.robots.push(r);
    if (this.hq) r.root.traverse((o) => o.isMesh && (o.castShadow = true));
    return r;
  }

  /** Garage preview: the player's robot standing on a turntable. */
  showGarage(settings) {
    this.state = 'menu';
    this.settings = settings;
    this.#resetWorld();
    this.player = this.#makeRobot(settings.robot, { name: 'You', color: PLAYER_COLOR, loadout: settings.you, team: 'player' });
    this.player.spawn(0, -SPAWN_Z, 0);
    this.over = false;
    this.input.releasePointer();
    document.getElementById('hud').classList.add('hidden');
    this.twin.toggle(false);
  }

  updateGarageLoadout(settings) {
    this.settings = settings;
    this.player?.setLoadout(settings.you);
  }

  startMatch(settings) {
    this.settings = settings;
    this.#resetWorld();
    this.player = this.#makeRobot(settings.robot, { name: 'You', color: PLAYER_COLOR, loadout: settings.you, team: 'player' });
    this.player.spawn(0, -SPAWN_Z, 0);
    // AUTO mode: your robot runs the same behaviour tree as the bot
    this.autoBrain = new BotBrain(this.player, 'hard');
    this.input.layout = settings.layout ?? 'game';
    const flying = this.player.type === 'drone';
    if (flying) this.course = new HoopCourse(this.scene, this.terrain);
    const labels = SWITCH_LABELS[this.player.type] ?? SWITCH_LABELS.hexapod;
    document.querySelectorAll('#touch [data-switch]').forEach((b) => (b.textContent = labels[b.dataset.switch]));
    if (settings.mode === 'battle') {
      const botRobot = robotById(settings.robot).botRobot ?? settings.robot;
      const bot = this.#makeRobot(botRobot, { name: 'Bot', color: BOT_COLOR, loadout: settings.bot, team: 'bot', isBot: true });
      bot.spawn(0, SPAWN_Z, Math.PI);
      this.bots.push(new BotBrain(bot, settings.botLevel));
    } else if (!flying) {
      for (const [x, z] of [[-0.8, 0.6], [0.8, 0.6], [0, 2.6], [-2.5, -0.8], [2.5, -0.8]]) {
        const d = new TargetDummy(this.scene, this.world, x, z, this.terrain.height(x, z));
        d.face_toward(0, -SPAWN_Z);
        this.dummies.push(d);
      }
    }
    this.over = false;
    this.state = 'playing';
    document.getElementById('hud').classList.remove('hidden');
    document.getElementById('hp-bot').classList.toggle('hidden', settings.mode !== 'battle');
    document.body.classList.toggle('touch', isTouch);
    document.getElementById('touch').classList.toggle('hidden', !isTouch);
    if (flying) {
      const arm = isTouch ? 'ARM' : this.input.lastDevice === 'gamepad' ? 'Back' : 'V';
      this.banner(settings.mode === 'battle' ? 'FLY THE COURSE!' : 'FREE FLIGHT', `Arm with ${arm}, then fly through the green hoop${settings.mode === 'battle' ? ' (the hexapod is hunting you)' : ''}`, 2.4);
    } else this.banner(settings.mode === 'battle' ? 'FIGHT!' : 'FREE DRIVE', settings.mode === 'battle' ? '' : 'Knock over the targets', 1.4);
    this.camBlend = 0;
  }

  /** Things that can be hit (robots + practice targets). */
  targets() {
    return [...this.robots, ...this.dummies];
  }

  showPreview(robot) {
    return robot === this.player;
  }

  hitBody(bodyId, dmg, from, point) {
    const t = this.targets().find((x) => x.bodyId === bodyId);
    if (!t || !t.alive) return;
    t.damage(dmg, from);
    this.effects.sparks(point ?? t.center(new THREE.Vector3()), from?.color ?? 0xffcc66, 12);
    this.audio.play('hit');
    if (!t.alive && t.type) {
      this.audio.play('boom');
      for (let i = 0; i < 12; i++) this.effects.sparks(t.center(new THREE.Vector3()), 0xff6a00, 4);
    }
  }

  /** In AUTO the behaviour tree drives; any stick input takes control back (as on the robot). */
  #playerCommand(dt, cmd) {
    const p = this.player;
    if (p.ctl?.mode !== 'auto' || !p.alive) return cmd;
    if (cmd.sticks) {
      p.ctl.mode = 'manual';
      this.banner('', 'Manual: you took control back', 1.2, true);
      return cmd;
    }
    const auto = this.autoBrain.think(dt, this);
    // your switch flicks still go through (gait, terrain, balance, mode)
    for (const k of ['gait', 'gaitStep', 'toggleTerrain', 'toggleBalance', 'cycleMode']) if (cmd[k] != null && cmd[k] !== false) auto[k] = cmd[k];
    return auto;
  }

  /** Short banner when a radio switch changes something. */
  #switchBanner() {
    const c = this.player.ctl;
    if (!c) return;
    const now = { mode: c.mode, gait: c.gaitReq, terrain: c.terrainMode, balance: c.balanceOn };
    const was = this.lastSwitches;
    this.lastSwitches = now;
    if (!was) return;
    if (now.mode !== was.mode) this.banner('', now.mode === 'auto' ? 'AUTO: the behaviour tree drives. Move a stick to take over.' : now.mode === 'pose' ? 'POSE: sticks tilt and twist the body' : 'MANUAL: sticks walk', 1.8, true);
    else if (now.gait !== was.gait) this.banner('', `Gait: ${GAITS[now.gait]}`, 1, true);
    else if (now.terrain !== was.terrain) this.banner('', now.terrain ? 'Terrain mode ON: body 105 mm, 45 mm steps, feet feel for the ground' : 'Terrain mode off', 1.6, true);
    else if (now.balance !== was.balance) this.banner('', now.balance ? 'Balance ON (IMU levelling)' : 'Balance off', 1.2, true);
  }

  /* ---------------- HUD ---------------- */

  #bindHud() {
    this.hud = {
      you: document.querySelector('#hp-you .bar i'),
      bot: document.querySelector('#hp-bot .bar i'),
      status: document.getElementById('status'),
      banner: document.getElementById('banner'),
      radar: document.getElementById('radar'),
      telemetry: document.getElementById('telemetry'),
      botName: document.querySelector('#hp-bot .name'),
    };
    this.telT = 0;
    this.radarCtx = this.hud.radar.getContext('2d');
    this.bannerT = 0;
    document.getElementById('btn-cam').addEventListener('click', () => this.cycleCamera());
    document.getElementById('btn-twin').addEventListener('click', () => this.twin.toggle());
    document.getElementById('btn-full').addEventListener('click', () => toggleFullscreen());
    if (!document.fullscreenEnabled && !document.webkitFullscreenEnabled) document.getElementById('btn-full').classList.add('hidden');
    addEventListener('keydown', (e) => {
      if (this.state !== 'playing') return;
      if (e.code === 'KeyC') this.cycleCamera();
      if (e.code === 'KeyT') this.twin.toggle();
    });
  }

  cycleCamera() {
    const i = CAMERA_MODES.indexOf(this.camMode);
    this.camMode = CAMERA_MODES[(i + 1) % CAMERA_MODES.length];
    this.orbit.enabled = this.camMode === 'orbit';
    if (this.orbit.enabled) {
      this.input.releasePointer();
      this.orbit.target.copy(this.player.pos).setY(0.1);
    }
    this.banner('', `Camera: ${this.camMode}`, 0.8, true);
  }

  banner(title, sub = '', time = 1.5, small = false) {
    const b = this.hud.banner;
    b.innerHTML = small ? `<small>${sub}</small>` : `${title}${sub ? `<small>${sub}</small>` : ''}`;
    b.classList.add('show');
    this.bannerT = time;
  }

  endBanner(won, why) {
    const b = this.hud.banner;
    const what = this.player?.type === 'drone' ? 'drone' : 'hexapod';
    b.innerHTML = `<span style="color:${won ? 'var(--ok)' : 'var(--bad)'}">${won ? 'VICTORY' : 'DEFEATED'}</span><small>${why ?? (won ? 'Bot destroyed' : `Your ${what} is down`)}</small><button id="again">Rematch</button><button id="garage">Garage</button>`;
    b.classList.add('show');
    this.bannerT = Infinity;
    b.querySelector('#again').addEventListener('click', () => this.startMatch(this.settings));
    b.querySelector('#garage').addEventListener('click', () => this.onGarage?.());
    this.input.releasePointer();
  }

  #updateHud(dt) {
    const p = this.player;
    this.hud.you.style.width = `${(p.hp / p.maxHp) * 100}%`;
    const bot = this.bots[0]?.robot;
    if (bot) this.hud.bot.style.width = `${(bot.hp / bot.maxHp) * 100}%`;

    let html = '';
    const rows = [...(p.hudRows?.() ?? []), ...(this.course ? [this.course.status()] : [])];
    for (const h of rows) html += `<div class="row"><span class="lbl">${h.label}</span><span class="mini"><i style="width:${Math.round(h.bar * 100)}%;background:${h.barColor}"></i></span><span class="note">${h.note}</span></div>`;
    for (const a of Object.values(p.attachments)) {
      if (!a?.hud) continue;
      const h = a.hud();
      html += `<div class="row"><span class="lbl">${h.label}</span><span class="mini"><i style="width:${Math.round(h.bar * 100)}%;background:${h.barColor}"></i></span><span class="note">${h.note}</span></div>`;
    }
    if (!html && !p.hudRows) html = '<div class="row"><span class="note">No attachments. Open the Garage to add some.</span></div>';
    if (this.hud.status.innerHTML !== html) this.hud.status.innerHTML = html;

    if (this.bannerT !== Infinity) {
      this.bannerT -= dt;
      if (this.bannerT <= 0) this.hud.banner.classList.remove('show');
    }
    this.#drawRadar();
    this.telT -= dt;
    if (this.telT <= 0) {
      this.telT = 0.1;
      this.#drawTelemetry();
      const brain = this.bots[0];
      if (brain) this.hud.botName.textContent = `Bot · ${brain.node}`;
    }
  }

  /** The robot's telemetry, laid out like the HexaMk1 radio widget (radio/WIDGETS). */
  #drawTelemetry() {
    const p = this.player;
    const c = p.ctl;
    const el = this.hud.telemetry;
    if (el && p.telemetryHtml) {
      el.innerHTML = p.telemetryHtml();
      return;
    }
    if (!c || !el) return;
    const deg = (v) => `${((v * 180) / Math.PI).toFixed(1)}°`;
    const b = c.battery;
    const pct = Math.round(b.soc * 100);
    let feet = '';
    for (const i of [3, 4, 5, 0, 1, 2]) feet += `<i class="${c.contacts & (1 << i) ? 'on' : ''}"></i>`;
    const mode = c.fault || { manual: 'MAN', pose: 'POSE', auto: 'AUTO' }[c.mode];
    const gait = GAITS[p.gait.current_gait()] + (c.autoRipple && c.gaitReq === 0 ? '*' : '');
    const m = Math.round(c.margin * 1000);
    // artificial horizon: the line tilts with roll and moves with pitch
    const roll = (-c.imu.roll * 180) / Math.PI;
    const pitch = Math.max(-12, Math.min(12, ((c.imu.pitch * 180) / Math.PI) * 0.8));
    el.innerHTML = `
      <div class="t-row"><b class="t-mode ${c.fault ? 'bad' : c.mode}">${mode}</b><span>${gait}</span><span class="${c.terrainMode ? 'lit' : 'dim'}">TERR</span><span class="${c.balanceOn ? 'lit' : 'dim'}">BAL</span></div>
      <div class="t-row"><span class="t-hz"><i style="transform:translateY(${pitch}px) rotate(${roll}deg)"></i></span><span>R ${deg(c.imu.roll)}<br>P ${deg(c.imu.pitch)}</span><span class="t-feet" title="foot switches (left side on top)">${feet}</span></div>
      <div class="t-row"><span class="${m < 25 ? 'bad' : ''}">margin ${m < -900 ? '—' : m + ' mm'}</span><span>h ${Math.round(c.height * 1000)} mm</span></div>
      <div class="t-row"><span class="${b.v < 10.5 ? 'bad' : ''}">${b.v.toFixed(1)} V</span><span>${pct}%</span><span>${b.a.toFixed(1)} A</span></div>`;
  }

  #drawRadar() {
    const c = this.radarCtx;
    const W = this.hud.radar.width;
    const R = W / 2;
    const p = this.player;
    c.clearRect(0, 0, W, W);
    const sensor = p.sensor;
    const hasSensor = !!p.attachments.front;
    const range = this.course ? 3.5 : sensor?.maxDist ?? 4;
    const scale = (R - 6) / range;
    // Radar is "heading up": rotate world so the robot faces up
    const toScreen = (wx, wz) => {
      const dx = wx - p.pos.x;
      const dz = wz - p.pos.z;
      const s = Math.sin(-p.yaw);
      const co = Math.cos(-p.yaw);
      const lx = dx * co + dz * s;
      const lz = -dx * s + dz * co;
      return [R - lx * scale, R - lz * scale];
    };
    c.strokeStyle = 'rgba(255,255,255,0.12)';
    c.beginPath();
    c.arc(R, R, R / 2, 0, Math.PI * 2);
    c.stroke();
    if (this.course) {
      // drone: show the hoops (next one green) instead of sensor contacts
      const next = this.course.target();
      for (const h of this.course.hoops) {
        const [x, y] = toScreen(h.center.x, h.center.z);
        if (Math.hypot(x - R, y - R) > R - 4) continue;
        c.fillStyle = h === next ? '#39e27a' : 'rgba(255,255,255,0.35)';
        c.beginPath();
        c.arc(x, y, h === next ? 5 : 3, 0, Math.PI * 2);
        c.fill();
      }
      if (next) {
        const [x, y] = toScreen(next.center.x, next.center.z);
        const a = Math.atan2(y - R, x - R);
        c.strokeStyle = '#39e27a';
        c.beginPath();
        c.moveTo(R + Math.cos(a) * 10, R + Math.sin(a) * 10);
        c.lineTo(R + Math.cos(a) * (R - 8), R + Math.sin(a) * (R - 8));
        c.stroke();
      }
    } else if (!hasSensor) {
      c.fillStyle = 'rgba(255,255,255,0.45)';
      c.font = '12px system-ui, sans-serif';
      c.textAlign = 'center';
      c.fillText('No sensor', R, R + 4);
    } else if (sensor) {
      if (sensor.kind === 'lidar' && sensor.points) {
        c.fillStyle = 'rgba(255,107,107,0.85)';
        for (let i = 0; i < sensor.rays; i++) {
          const d = sensor.points[i * 2];
          if (d >= range - 0.01) continue;
          const a = p.yaw - sensor.fov / 2 + (sensor.fov * i) / (sensor.rays - 1);
          const [x, y] = toScreen(p.pos.x + Math.sin(a) * d, p.pos.z + Math.cos(a) * d);
          c.fillRect(x - 1, y - 1, 2, 2);
        }
      }
      if (sensor.kind === 'sonar') {
        c.fillStyle = 'rgba(102,204,255,0.18)';
        c.beginPath();
        c.moveTo(R, R);
        c.arc(R, R, sensor.reading * scale, -Math.PI / 2 - sensor.fov / 2, -Math.PI / 2 + sensor.fov / 2);
        c.closePath();
        c.fill();
      }
      for (const ct of sensor.contacts ?? []) {
        const [x, y] = toScreen(p.pos.x + Math.sin(ct.angle) * ct.dist, p.pos.z + Math.cos(ct.angle) * ct.dist);
        const t = this.targets().find((q) => q.bodyId === ct.bodyId);
        c.fillStyle = t?.team === 'bot' ? '#3aa0ff' : '#ffffff';
        c.beginPath();
        c.arc(x, y, 4, 0, Math.PI * 2);
        c.fill();
      }
    }
    // Me
    c.fillStyle = '#ff7a1a';
    c.beginPath();
    c.moveTo(R, R - 7);
    c.lineTo(R - 5, R + 5);
    c.lineTo(R + 5, R + 5);
    c.closePath();
    c.fill();
  }

  /* ---------------- camera ---------------- */

  #updateCamera(dt) {
    const p = this.player;
    if (!p) return;
    const cam = this.camera;
    if (this.state === 'menu') {
      // Slow turntable around the robot, framed to the right of the menu
      const t = performance.now() / 1000;
      const a = t * 0.25;
      const target = p.pos.clone().add(new THREE.Vector3(0, p.cam ? 0.02 : 0.1, 0));
      const narrow = innerWidth < 640;
      const gd = p.cam?.garage ?? 0.75;
      cam.position.set(target.x + Math.sin(a) * gd, target.y + gd * 0.47, target.z + Math.cos(a) * gd);
      cam.lookAt(target);
      if (!narrow) {
        // shift the robot to the right so the menu doesn't cover it
        const right = new THREE.Vector3().setFromMatrixColumn(cam.matrixWorld, 0);
        cam.position.addScaledVector(right, -0.28 * ((p.cam?.garage ?? 0.75) / 0.75));
      }
      return;
    }
    if (this.camMode === 'orbit') {
      this.orbit.target.lerp(new THREE.Vector3(p.pos.x, 0.1, p.pos.z), 0.1);
      this.orbit.update();
      return;
    }
    const fwd = p.forward(new THREE.Vector3());
    let want;
    let look;
    if (this.camMode === 'top') {
      want = new THREE.Vector3(p.pos.x, 3.2, p.pos.z - 1.2);
      look = new THREE.Vector3(p.pos.x, 0, p.pos.z + 0.2);
    } else {
      const close = this.camMode === 'close';
      // Phones held upright see less side-to-side, so pull the camera back
      const portrait = cam.aspect < 1 ? 1.6 : 1;
      const back = (close ? p.cam?.close ?? 0.55 : p.cam?.back ?? 0.95) * portrait;
      const up = (close ? (p.cam ? p.cam.up * 0.6 : 0.22) : p.cam?.up ?? 0.42) * (portrait > 1 ? 1.3 : 1) + p.aimPitch * 0.15;
      want = p.pos.clone().addScaledVector(fwd, -back).add(new THREE.Vector3(0, up, 0));
      look = p.pos.clone().addScaledVector(fwd, portrait > 1 ? 0.2 : 0.6).add(new THREE.Vector3(0, (p.cam ? 0.02 : 0.12) + p.aimPitch * 0.4, 0));
      // Keep the camera inside the arena walls; lift it when squeezed against one
      const lim = ARENA_HALF - 0.05;
      const over = Math.max(0, Math.abs(want.x) - lim, Math.abs(want.z) - lim);
      want.x = THREE.MathUtils.clamp(want.x, -lim, lim);
      want.z = THREE.MathUtils.clamp(want.z, -lim, lim);
      want.y += over * 0.25;
    }
    const k = 1 - Math.exp(-dt * 7);
    cam.position.lerp(want, this.camBlend < 1 ? Math.max(k, 0.06) : k);
    this.camLook = this.camLook ?? look.clone();
    this.camLook.lerp(look, Math.min(1, k * 1.6));
    cam.lookAt(this.camLook);
    this.camBlend = Math.min(1, (this.camBlend ?? 0) + dt);
  }

  /* ---------------- main loop ---------------- */

  pause(on) {
    if (this.state === 'menu') return;
    this.state = on ? 'paused' : 'playing';
    document.getElementById('pause').classList.toggle('hidden', !on);
    this.input.enabled = !on;
    if (on) this.input.releasePointer();
  }

  start() {
    const loop = () => {
      requestAnimationFrame(loop);
      const now = performance.now();
      const dt = Math.min(0.05, (now - this.lastTime) / 1000);
      this.lastTime = now;
      this.frame(dt);
    };
    loop();
  }

  frame(dt) {
    if (!this.world) return;
    const playing = this.state === 'playing';
    if (this.state === 'menu') {
      this.player?.update(dt, { moveX: 0, moveZ: 0, turn: 0, aim: 0 }, this);
    } else if (playing) {
      let cmd = this.input.read(dt);
      if (cmd.pause) this.pause(true);
      cmd = this.#playerCommand(dt, cmd);
      this.player.update(dt, this.over ? {} : cmd, this);
      this.#switchBanner();
      for (const b of this.bots) b.robot.update(dt, this.over ? {} : b.think(dt, this), this);
      for (const d of this.dummies) d.update(dt);

      const events = this.world.step(dt);
      for (let i = 0; i < events.length; i += 8) {
        const [kind, target, dmg, x, y, z, , owner] = events.subarray(i, i + 8);
        const pos = new THREE.Vector3(x, y, z);
        if (kind === 1) this.hitBody(target, dmg, this.robots.find((r) => r.bodyId === owner), pos);
        else this.effects.splat(pos);
      }
      this.effects.drawProjectiles(this.world.projectile_state());

      // Smoke from badly damaged robots
      for (const r of this.robots) if (r.hp < 35 && Math.random() < (r.alive ? 0.15 : 0.4)) this.effects.smoke(r.center(new THREE.Vector3()));

      if (this.course && !this.over) {
        const ev = this.course.update(dt, this.player);
        if (ev === 'hoop') {
          this.audio.play('whoosh');
          this.banner('', `Hoop ${this.course.next}/${this.course.hoops.length}`, 0.8, true);
        } else if (ev === 'done') {
          const t = this.course.status().fmt(this.course.time);
          if (this.settings.mode === 'battle') {
            this.over = true;
            setTimeout(() => this.endBanner(true, `Course cleared under fire in ${t}`), 600);
          } else {
            this.banner('COURSE CLEAR', `${t}${this.course.best === this.course.time ? ' · new best!' : ''}`, 3.5);
            setTimeout(() => this.course?.reset(), 3500);
          }
        }
      }
      if (this.settings.mode === 'battle' && !this.over) {
        const bot = this.bots[0].robot;
        const flat = this.player.type === 'drone' && this.player.battery.soc <= 0.01;
        if (!this.player.alive || !bot.alive || flat) {
          this.over = true;
          setTimeout(() => this.endBanner(this.player.alive && !flat, flat ? 'Battery flat before the course was done' : undefined), 900);
        }
      }
      this.#updateHud(dt);
      this.twin.update(dt, this.player, cmd);
    }
    this.effects.update(playing ? dt : 0);
    this.#updateCamera(dt);
    this.renderer.render(this.scene, this.camera);
  }
}

function toggleFullscreen() {
  const d = document;
  const el = d.documentElement;
  if (d.fullscreenElement || d.webkitFullscreenElement) (d.exitFullscreen || d.webkitExitFullscreen)?.call(d);
  else (el.requestFullscreen || el.webkitRequestFullscreen)?.call(el)?.catch?.(() => {});
}
