// Vehicle states are ground truth for comparison. Only button presses are
// sent as events. The controller infers traffic from the instrument readings.
import { TrafficSensors } from './sensors.js';
import * as THREE from 'three';
import { APPROACHES, CROSSWALKS, ARM, LANE, RW, STOP, CW_IN, CW_OUT, CURB, rightOf } from './world.js';

const CAR_LEN = 4.2;
const CAR_HALF_W = 0.9;
const ACCEL = 3;          // m/s²
const DECEL = 5;          // comfortable braking, m/s²
const V_TURN = 5;         // m/s through a right turn
const PED_SPEED = 1.6;    // m/s
const CAR_COLORS = [0xd23c3c, 0x2f6fd6, 0xe8e8e8, 0x222222, 0xf0b429, 0x3aa66b, 0x8a5cd6, 0x9aa3ad];
const PED_COLORS = [0xe76f51, 0x2a9d8f, 0xe9c46a, 0x264653, 0xf4a261, 0x6d597a];

// ---- routes -------------------------------------------------------------------
// s = distance travelled by the front bumper from the spawn point.
// 'S' = straight, 'R' = right turn (quarter circle around the kerb corner).
const TURN_R = RW - LANE;              // arc radius
const ARC = (Math.PI / 2) * TURN_R;
const S_TURN = ARM - RW;               // s where the arc starts (edge of the box)
const STOP_S = ARM - STOP;             // s of the stop line
const RIGHT_EXIT = { N: 'W', S: 'E', E: 'N', W: 'S' };   // arm a right-turner leaves by

const routeLength = r => (r === 'R' ? S_TURN + ARC + (ARM - RW) : 2 * ARM);

// World position + heading of a point at distance s along a route.
function pathPose(a, route, s) {
  const [dx, dz] = a.dir, [rx, rz] = rightOf(a.dir);
  let u, lat, hu = 1, hl = 0;   // forward / lateral in the approach frame
  if (route === 'S' || s <= S_TURN) { u = s - ARM; lat = LANE; }
  else if (s <= S_TURN + ARC) {
    const th = (s - S_TURN) / TURN_R;
    u = -RW + TURN_R * Math.sin(th); lat = RW - TURN_R * Math.cos(th);
    hu = Math.cos(th); hl = Math.sin(th);
  } else { u = -LANE; lat = RW + (s - S_TURN - ARC); hu = 0; hl = 1; }
  return {
    x: dx * u + rx * lat, z: dz * u + rz * lat,
    hx: dx * hu + rx * hl, hz: dz * hu + rz * hl,
  };
}

let nextCarId = 1;
const pick = a => a[Math.floor(Math.random() * a.length)];

export class Simulation {
  constructor(scene, emit) {
    this.scene = scene;
    this.emit = emit;                 // (event) => void
    this.sensors = new TrafficSensors();
    this.rates = { A: 10, B: 10, P: 3 };   // cars/min per phase, peds/min
    this.turnShare = 0.25;            // fraction of cars turning right
    this.cars = { N: [], S: [], E: [], W: [] };
    this.backlog = { N: 0, S: 0, E: 0, W: 0 };
    this.peds = [];
    this.carGeo = {
      body: new THREE.BoxGeometry(1.8, 0.8, CAR_LEN),
      cabin: new THREE.BoxGeometry(1.6, 0.6, 2.2),
      glass: new THREE.MeshStandardMaterial({ color: 0x1c2733, roughness: 0.2, metalness: 0.4 }),
      blinker: new THREE.MeshStandardMaterial({ color: 0x332200, emissive: 0xffa500, emissiveIntensity: 0 }),
      blinkerBox: new THREE.BoxGeometry(0.3, 0.2, 0.2),
    };
    this.pedGeo = new THREE.CapsuleGeometry(0.28, 0.9, 4, 8);
  }

  clear() {
    this.sensors.reset();
    for (const list of Object.values(this.cars)) for (const c of list) this.scene.remove(c.mesh);
    for (const p of this.peds) this.scene.remove(p.mesh);
    this.cars = { N: [], S: [], E: [], W: [] };
    this.backlog = { N: 0, S: 0, E: 0, W: 0 };
    this.peds = [];
  }

  allCars() { return Object.values(this.cars).flat(); }

  waiting(phase) {
    let n = 0;
    for (const [k, a] of Object.entries(APPROACHES)) {
      if (a.phase === phase) n += this.cars[k].filter(c => c.arrived && !c.passed).length;
    }
    return n;
  }

  // ------------------------------------------------------------------ cars --
  activePolice() {
    // Keep the request until the rear bumper clears the far crosswalk.
    return this.allCars().find(c => c.lights.length && c.s < ARM + CW_OUT + CAR_LEN);
  }

  spawnPolice() {
    const open = Object.keys(this.cars).filter(k => {
      const last = this.cars[k].at(-1);
      return !last || last.s >= CAR_LEN + 5;
    });
    return open.length ? this.spawnCar(pick(open), true) : null;
  }

  spawnCar(k, police = false) {
    const list = this.cars[k];
    const last = list[list.length - 1];
    if (last && last.s - CAR_LEN < 5) { this.backlog[k] = Math.min(this.backlog[k] + 1, 5); return; }
    const a = APPROACHES[k];
    const route = !police && Math.random() < this.turnShare ? 'R' : 'S';
    const vmax = 9 + Math.random() * 4;
    const mesh = new THREE.Group();
    const body = new THREE.Mesh(this.carGeo.body, new THREE.MeshStandardMaterial({ color: police ? 0xffffff : pick(CAR_COLORS), roughness: 0.4, metalness: 0.3 }));
    body.position.y = 0.6; body.castShadow = true;
    const cabin = new THREE.Mesh(this.carGeo.cabin, this.carGeo.glass);
    cabin.position.set(0, 1.25, -0.3); cabin.castShadow = true;
    mesh.add(body, cabin);
    const lights = [];
    if (police) {
      this.lightBox ??= new THREE.BoxGeometry(0.77, 0.32, 0.48);
      this.stripeBox ??= new THREE.BoxGeometry(1.84, 0.38, CAR_LEN - 0.1);
      this.stripe ??= new THREE.MeshStandardMaterial({ color: 0x142f58 });
      const stripe = new THREE.Mesh(this.stripeBox, this.stripe);
      stripe.position.y = 0.68;
      mesh.add(stripe);
      for (const side of [-1, 1]) {
        const mat = new THREE.MeshBasicMaterial({ color: side < 0 ? 0xff1435 : 0x126aff });
        const lamp = new THREE.Mesh(this.lightBox, mat);
        lamp.position.set(side * 0.4, 1.72, -0.3);
        mesh.add(lamp);
        lights.push(lamp);
      }
    }
    let blinkers = null;
    if (route === 'R') {   // right indicator, front and back (car faces +z, right is -x)
      const mat = this.carGeo.blinker.clone();
      for (const z of [CAR_LEN / 2 - 0.1, -CAR_LEN / 2 + 0.1]) {
        const b = new THREE.Mesh(this.carGeo.blinkerBox, mat);
        b.position.set(-0.75, 0.75, z);
        mesh.add(b);
      }
      blinkers = mat;
    }
    this.scene.add(mesh);
    const v = last ? Math.min(vmax, last.v) : vmax;
    const c = {
      id: nextCarId++, k, a, route, s: 0, v, vmax, mesh, blinkers, lights,
      arrived: false, passed: false, yellow: null,
      // crosswalks on this route and where to stop for them
      cws: [
        { name: a.near, at: ARM - CW_OUT - 0.5 },
        route === 'R'
          ? { name: RIGHT_EXIT[k], at: S_TURN + ARC + (CW_IN - RW) - 0.3 }
          : { name: a.far, at: ARM + CW_IN - 0.5 },
      ],
    };
    list.push(c);
    this.pose(c);
    return c;
  }

  pose(c) {
    const ctr = pathPose(c.a, c.route, c.s - CAR_LEN / 2);
    c.x = ctr.x; c.z = ctr.z; c.hx = ctr.hx; c.hz = ctr.hz;
    // two discs cover the body: used for collision look-ahead
    const o = CAR_LEN / 4;
    c.discs = [[c.x + c.hx * o, c.z + c.hz * o], [c.x - c.hx * o, c.z - c.hz * o]];
  }

  // Distance along c's path (from its front bumper) to the first point where
  // its body would touch car o. Infinity if o is not in the way.
  hitDistance(c, o, range) {
    if (Math.hypot(o.x - c.x, o.z - c.z) > range + CAR_LEN * 1.5) return Infinity;
    const R = CAR_LEN / 4 + 0.35 + CAR_HALF_W;   // disc radius + my half width
    for (let d = 0; d <= range; d += 0.5) {
      const p = pathPose(c.a, c.route, c.s + d);
      for (const [ox, oz] of o.discs) {
        if ((p.x - ox) ** 2 + (p.z - oz) ** 2 < R * R) return d;
      }
    }
    return Infinity;
  }

  updateCars(dt, sig) {
    const cars = this.allCars();
    const busy = {};
    for (const name of Object.keys(CROSSWALKS)) busy[name] = this.crosswalkBusy(name);
    const blink = Math.floor(performance.now() / 350) % 2 === 0;

    for (const c of cars) {
      const light = sig.signals[c.a.phase];
      let limit = Infinity;

      // traffic light
      if (!c.passed) {
        if (light === 'green') c.yellow = null;
        else if (light === 'yellow' && c.yellow === null) {
          c.yellow = STOP_S - c.s < (c.v * c.v) / (2 * 7) + 0.5 ? 'go' : 'stop';
        }
        if ((light === 'red' && c.yellow !== 'go') || (light === 'yellow' && c.yellow === 'stop')) limit = STOP_S;
      }
      // yield to pedestrians still on a crosswalk this car is about to enter
      for (const cw of c.cws) if (busy[cw.name] && c.s < cw.at + 0.6) limit = Math.min(limit, cw.at);

      // any car (same lane, merging, or crossing) in the way
      const range = Math.max(8, (c.v * c.v) / (2 * DECEL) + 8);
      for (const o of cars) {
        if (o === c) continue;
        const d = this.hitDistance(c, o, range);
        if (d === Infinity) continue;
        // two cars blocking each other: the older one goes first
        if (o.k !== c.k && c.id < o.id && this.hitDistance(o, c, range) < Infinity) continue;
        limit = Math.min(limit, c.s + d - 0.6);
      }

      const room = limit - c.s;
      let vTarget = Math.min(c.vmax, Math.sqrt(Math.max(0, 2 * DECEL * (room - 0.2))));
      if (c.route === 'R' && c.s < S_TURN + ARC) {
        vTarget = Math.min(vTarget, Math.sqrt(V_TURN ** 2 + 2 * DECEL * Math.max(0, S_TURN - c.s)));
      }
      c.v = vTarget > c.v ? Math.min(vTarget, c.v + ACCEL * dt) : vTarget;
      c.s = Math.max(c.s, Math.min(c.s + c.v * dt, limit));
      if (c.s === limit) c.v = 0;

      // Ground truth for the comparison panel only.
      if (!c.passed && !c.arrived && light !== 'green' && c.v < 0.3) {
        c.arrived = true;
      }
      if (!c.passed && c.s >= STOP_S) {
        c.passed = true;
      }

      this.pose(c);
      c.mesh.position.set(c.x, 0, c.z);
      c.mesh.rotation.y = Math.atan2(c.hx, c.hz);
      if (c.lights.length) {
        c.lights[0].visible = blink;
        c.lights[1].visible = !blink;
      }
      if (c.blinkers) c.blinkers.emissiveIntensity = blink && c.s < S_TURN + ARC + 3 ? 2 : 0;
    }

    // remove cars that left the map
    for (const k of Object.keys(this.cars)) {
      this.cars[k] = this.cars[k].filter(c => {
        const gone = c.s > routeLength(c.route);
        if (gone) this.scene.remove(c.mesh);
        return !gone;
      });
    }
  }

  // ------------------------------------------------------------ pedestrians --
  crosswalkBusy(name) {
    return this.peds.some(p => p.cw === name && p.stage === 'crossing' && p.onRoad);
  }

  // Spawn a pedestrian heading for crosswalk `name`. If atCurb, they appear at
  // the waiting spot and press the button right away (on-screen button).
  spawnPed(name, atCurb = false, side = Math.random() < 0.5 ? -1 : 1) {
    const cw = CROSSWALKS[name];
    const along = cw.axis === 'x' ? 0 : 1;    // index of coordinate they walk along
    const used = this.peds.filter(p => p.cw === name && p.side === side &&
      (p.stage === 'waiting' || p.stage === 'approach')).map(p => p.slot);
    const slot = [0, 1, 2].find(n => !used.includes(n)) ?? 2;
    const fixed = cw.at[1 - along] + Math.sign(cw.at[1 - along]) * slot * 0.65;
    const out = Math.sign(fixed);
    const spot = (s) => (along === 0 ? [s * CURB, fixed] : [fixed, s * CURB]);
    const start = spot(side), end = spot(-side);
    // come from far down one of the two sidewalks of this corner
    const far = 25 + Math.random() * 20;
    const from = Math.random() < 0.5
      ? (along === 0 ? [side * CURB, out * far] : [out * far, side * CURB])
      : (along === 0 ? [side * far, fixed] : [fixed, side * far]);
    const away = Math.random() < 0.5
      ? (along === 0 ? [-side * CURB, out * far] : [out * far, -side * CURB])
      : (along === 0 ? [-side * far, fixed] : [fixed, -side * far]);
    // keep sidewalk paths off the road surface
    const clampWalk = ([x, z]) => [Math.abs(x) < RW + 0.6 ? Math.sign(x || 1) * CURB : x, Math.abs(z) < RW + 0.6 ? Math.sign(z || 1) * CURB : z];

    const mesh = new THREE.Mesh(this.pedGeo, new THREE.MeshStandardMaterial({ color: pick(PED_COLORS) }));
    mesh.castShadow = true;
    this.scene.add(mesh);
    const p = {
      cw: name, road: cw.road, mesh, along, side, slot,
      path: atCurb ? [start, end, clampWalk(away)] : [clampWalk(from), start, end, clampWalk(away)],
      stage: atCurb ? 'waiting' : 'approach', onRoad: false, pressed: false,
      pos: atCurb ? [...start] : [...clampWalk(from)],
      speed: PED_SPEED * (0.85 + Math.random() * 0.3),
    };
    p.target = 1;                      // next path point
    if (atCurb) this.press(p);
    this.peds.push(p);
  }

  press(p) {
    p.pressed = true;
    this.sensors.press(p.cw);
    this.emit({ type: 'ped', road: p.road });
  }

  updatePeds(dt, sig) {
    for (const p of this.peds) {
      const walk = sig.ped[p.road];
      if (p.stage === 'waiting') {
        if (walk === 'walk') { p.stage = 'crossing'; p.target = p.path.length - 2; }   // far curb
        else if (!p.pressed) this.press(p);
      }
      if (p.stage === 'waiting') { this.place(p); continue; }

      const tgt = p.path[p.target];
      const dx = tgt[0] - p.pos[0], dz = tgt[1] - p.pos[1];
      const d = Math.hypot(dx, dz);
      // hurry up if the signal starts flashing while crossing
      const step = p.speed * dt * (p.stage === 'crossing' && walk !== 'walk' ? 1.6 : 1);
      if (d <= step) {
        p.pos = [...tgt];
        if (p.stage === 'approach') {
          p.stage = 'waiting';
          if (walk !== 'walk') this.press(p);
        } else if (p.stage === 'crossing') {
          p.stage = 'leaving'; p.target++;
        } else {
          p.done = true;
        }
      } else {
        p.pos[0] += dx / d * step; p.pos[1] += dz / d * step;
        p.mesh.rotation.y = Math.atan2(dx, dz);
      }
      p.onRoad = Math.abs(p.pos[p.along]) < RW + 0.8;
      this.place(p);
    }
    this.peds = this.peds.filter(p => { if (p.done) this.scene.remove(p.mesh); return !p.done; });
  }

  place(p) {
    const bob = p.stage === 'waiting' ? 0 : Math.abs(Math.sin(performance.now() / 160)) * 0.08;
    p.mesh.position.set(p.pos[0], 0.9 + bob, p.pos[1]);
  }

  // ------------------------------------------------------------------- step --
  step(dt, sig) {
    for (const [k, a] of Object.entries(APPROACHES)) {
      // each approach gets half of its phase's rate
      if (Math.random() < (this.rates[a.phase] / 2 / 60) * dt) this.spawnCar(k);
      else if (this.backlog[k] > 0 && Math.random() < dt) { this.backlog[k]--; this.spawnCar(k); }
    }
    if (Math.random() < (this.rates.P / 60) * dt) this.spawnPed(pick(Object.keys(CROSSWALKS)));
    // Keep motion and collision checks stable when rendering slows down.
    const steps = Math.max(1, Math.ceil(dt / 0.025));
    for (let n = 0; n < steps; n++) {
      this.updateCars(dt / steps, sig);
      this.updatePeds(dt / steps, sig);
      this.sensors.scan(this.cars, this.peds, CAR_LEN, dt / steps);
    }
  }
}
