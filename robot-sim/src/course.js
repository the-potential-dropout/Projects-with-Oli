// Hoop course for the Duct92 drone: fly through the hoops in order, against the clock.
import * as THREE from 'three';

// [x, z, height of the hoop centre] in the 6 x 6 m arena, clear of the pillar, crates and walls
const HOOPS = [
  [0, -1.0, 0.55],
  [1.7, -0.4, 0.9],
  [1.6, 1.4, 1.3],
  [0, 2.35, 0.7],
  [-1.7, 1.3, 1.6],
  [-1.65, -0.5, 0.8],
  [-0.6, -2.2, 0.65],
  [0, 0, 1.25],
];
const RADIUS = 0.28;
const BEST_KEY = 'robot-sim-drone-best';

export class HoopCourse {
  constructor(scene, terrain) {
    this.scene = scene;
    this.group = new THREE.Group();
    scene.add(this.group);
    this.hoops = HOOPS.map(([x, z, h], i) => {
      const prev = HOOPS[(i + HOOPS.length - 1) % HOOPS.length];
      const next = HOOPS[(i + 1) % HOOPS.length];
      const n = new THREE.Vector3(next[0] - prev[0], 0, next[1] - prev[1]).normalize();
      const center = new THREE.Vector3(x, (terrain ? terrain.height(x, z) : 0) + h, z);
      const mat = new THREE.MeshStandardMaterial({ color: 0xffffff, emissive: 0x000000, roughness: 0.4, transparent: true });
      const mesh = new THREE.Mesh(new THREE.TorusGeometry(RADIUS, 0.014, 10, 48), mat);
      mesh.position.copy(center);
      mesh.lookAt(center.clone().add(n));
      const label = makeLabel(String(i + 1));
      label.position.copy(center).add(new THREE.Vector3(0, RADIUS + 0.08, 0));
      this.group.add(mesh, label);
      return { center, n, mesh, mat, label };
    });
    this.best = Number(localStorage.getItem(BEST_KEY)) || null;
    this.reset();
  }

  reset() {
    this.next = 0;
    this.time = 0;
    this.running = false;
    this.done = false;
    this.prevSide = null;
    this.#paint();
  }

  #paint() {
    this.hoops.forEach((h, i) => {
      const passed = i < this.next;
      const target = i === this.next && !this.done;
      h.mat.color.setHex(target ? 0x39e27a : passed ? 0x44505c : 0xffffff);
      h.mat.emissive.setHex(target ? 0x0f6a33 : 0x000000);
      h.mesh.scale.setScalar(target ? 1.06 : 1);
      h.mat.opacity = passed ? 0.18 : 1;
      h.mat.depthWrite = !passed;
      h.label.material.opacity = passed ? 0.25 : 1;
    });
  }

  /** The hoop to fly through next (for the radar), or null. */
  target() {
    return this.done ? null : this.hoops[this.next];
  }

  /** Returns 'hoop' when a hoop is passed, 'done' when the course is complete. */
  update(dt, drone) {
    if (this.done) return null;
    if (!this.running && drone.armed && !drone.landed) this.running = true;
    if (this.running) this.time += dt;
    const h = this.hoops[this.next];
    const c = drone.center(new THREE.Vector3());
    const rel = c.clone().sub(h.center);
    const side = rel.dot(h.n);
    let event = null;
    if (this.prevSide !== null && Math.sign(side) !== Math.sign(this.prevSide)) {
      const lateral = rel.addScaledVector(h.n, -side).length();
      if (lateral < RADIUS - 0.04) {
        this.next++;
        event = 'hoop';
        if (this.next >= this.hoops.length) {
          this.done = true;
          event = 'done';
          if (!this.best || this.time < this.best) {
            this.best = this.time;
            try {
              localStorage.setItem(BEST_KEY, String(this.best));
            } catch {
              /* private mode */
            }
          }
        }
        this.#paint();
        this.prevSide = null;
        return event;
      }
    }
    this.prevSide = side;
    return event;
  }

  status() {
    const fmt = (t) => `${Math.floor(t / 60)}:${(t % 60).toFixed(1).padStart(4, '0')}`;
    return {
      label: 'Hoops',
      bar: this.next / this.hoops.length,
      barColor: '#39e27a',
      note: `${this.next}/${this.hoops.length} · ${fmt(this.time)}${this.best ? ` · best ${fmt(this.best)}` : ''}`,
      fmt,
    };
  }

  dispose() {
    this.group.removeFromParent();
  }
}

function makeLabel(text) {
  const c = document.createElement('canvas');
  c.width = c.height = 64;
  const g = c.getContext('2d');
  g.fillStyle = '#39e27a';
  g.font = 'bold 44px system-ui, sans-serif';
  g.textAlign = 'center';
  g.textBaseline = 'middle';
  g.fillText(text, 32, 34);
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(c), transparent: true, depthWrite: false }));
  s.scale.set(0.14, 0.14, 1);
  return s;
}
