// Static 3D scene: ground, roads, markings, buildings, signal heads.
import * as THREE from 'three';

// ---- geometry shared with the simulation (1 unit = 1 m) ----------------------
export const RW = 4;            // road half width (one lane each way)
export const LANE = 2;          // lane centre offset from road centre
export const CW_IN = 4.8;       // crosswalk inner edge (distance from centre)
export const CW_OUT = 7.8;      // crosswalk outer edge
export const CW_MID = (CW_IN + CW_OUT) / 2;
export const STOP = 8.6;        // stop line distance from centre
export const ARM = 90;          // road length from centre
export const CURB = RW + 1.6;   // pedestrian waiting spot (distance from road axis)

// Approaches are named after where cars come FROM. dir = travel direction (x, z).
// Phase A = north-south, phase B = east-west. North is -z.
export const APPROACHES = {
  N: { phase: 'A', dir: [0, 1], near: 'N', far: 'S' },
  S: { phase: 'A', dir: [0, -1], near: 'S', far: 'N' },
  E: { phase: 'B', dir: [-1, 0], near: 'E', far: 'W' },
  W: { phase: 'B', dir: [1, 0], near: 'W', far: 'E' },
};

// Crosswalks are named after the intersection arm they sit on.
// road = the road (phase) they cross; axis = direction pedestrians walk.
export const CROSSWALKS = {
  N: { road: 'A', axis: 'x', at: [0, -CW_MID] },
  S: { road: 'A', axis: 'x', at: [0, CW_MID] },
  E: { road: 'B', axis: 'z', at: [CW_MID, 0] },
  W: { road: 'B', axis: 'z', at: [-CW_MID, 0] },
};

export const rightOf = ([dx, dz]) => [-dz, dx];

const COLORS = {
  grass: 0x5d8a4a, road: 0x34383e, walk: 0xb9b6ae, line: 0xf2f2f2, yellowLine: 0xf2c230,
  pole: 0x2a2d31, housing: 0x1b1d20,
};

function seeded(seed) {
  return () => { seed = (seed * 16807) % 2147483647; return (seed - 1) / 2147483646; };
}

function box(w, h, d, color, opts = {}) {
  const m = new THREE.Mesh(
    new THREE.BoxGeometry(w, h, d),
    new THREE.MeshStandardMaterial({ color, roughness: 0.9, ...opts }),
  );
  m.castShadow = !!opts.castShadow;
  m.receiveShadow = true;
  return m;
}

function flat(w, d, color, y) {
  const m = new THREE.Mesh(new THREE.PlaneGeometry(w, d), new THREE.MeshStandardMaterial({ color, roughness: 1 }));
  m.rotation.x = -Math.PI / 2;
  m.position.y = y;
  m.receiveShadow = true;
  return m;
}

export function buildWorld(scene) {
  // ground + roads
  scene.add(flat(ARM * 2.6, ARM * 2.6, COLORS.grass, -0.02));
  scene.add(flat(RW * 2, ARM * 2, COLORS.road, 0));
  scene.add(flat(ARM * 2, RW * 2, COLORS.road, 0.001));

  // sidewalks + grass blocks in the four corners
  const rand = seeded(7);
  for (const sx of [-1, 1]) for (const sz of [-1, 1]) {
    const size = ARM - RW;
    const walk = box(size, 0.15, size, COLORS.walk);
    walk.position.set(sx * (RW + size / 2), 0.075, sz * (RW + size / 2));
    scene.add(walk);
    const g = size - 3;
    const lawn = box(g, 0.2, g, COLORS.grass);
    lawn.position.set(sx * (RW + 3 + g / 2), 0.1, sz * (RW + 3 + g / 2));
    scene.add(lawn);

    // buildings
    for (let i = 0; i < 5; i++) {
      const w = 6 + rand() * 8, d = 6 + rand() * 8, h = 5 + rand() * 18;
      const b = box(w, h, d, new THREE.Color().setHSL(0.08 + rand() * 0.5, 0.15, 0.55 + rand() * 0.2), { castShadow: true });
      const ax = 14 + rand() * 45, az = 14 + rand() * 45;
      b.position.set(sx * ax, h / 2 + 0.2, sz * az);
      scene.add(b);
    }
    // trees along the sidewalk
    for (let d = 16; d < ARM - 5; d += 14) {
      for (const [tx, tz] of [[sx * (RW + 3.8), sz * d], [sx * d, sz * (RW + 3.8)]]) {
        const trunk = box(0.3, 1.6, 0.3, 0x5b3a1e);
        trunk.position.set(tx, 1, tz);
        const crown = new THREE.Mesh(new THREE.ConeGeometry(1.3, 3, 8), new THREE.MeshStandardMaterial({ color: 0x2f6b34 }));
        crown.position.set(tx, 3.2, tz);
        crown.castShadow = true;
        scene.add(trunk, crown);
      }
    }
  }

  // markings
  const white = new THREE.MeshStandardMaterial({ color: COLORS.line, roughness: 0.6 });
  const mark = (w, d, x, z, mat = white) => {
    const m = new THREE.Mesh(new THREE.PlaneGeometry(w, d), mat);
    m.rotation.x = -Math.PI / 2;
    m.position.set(x, 0.01, z);
    m.receiveShadow = true;
    scene.add(m);
  };
  const yellow = new THREE.MeshStandardMaterial({ color: COLORS.yellowLine, roughness: 0.6 });
  for (let d = STOP + 1; d < ARM; d += 4) {          // centre lines
    mark(0.18, 2, -0.15, d + 1, yellow); mark(0.18, 2, 0.15, d + 1, yellow);
    mark(0.18, 2, -0.15, -d - 1, yellow); mark(0.18, 2, 0.15, -d - 1, yellow);
    mark(2, 0.18, d + 1, -0.15, yellow); mark(2, 0.18, d + 1, 0.15, yellow);
    mark(2, 0.18, -d - 1, -0.15, yellow); mark(2, 0.18, -d - 1, 0.15, yellow);
  }
  for (const [name, cw] of Object.entries(CROSSWALKS)) {   // zebra stripes
    for (let o = -RW + 0.5; o <= RW - 0.4; o += 1) {
      if (cw.axis === 'x') mark(0.5, CW_OUT - CW_IN, o, cw.at[1]);
      else mark(CW_OUT - CW_IN, 0.5, cw.at[0], o);
    }
    void name;
  }
  for (const a of Object.values(APPROACHES)) {             // stop lines
    const [dx, dz] = a.dir, [rx, rz] = rightOf(a.dir);
    const cx = -dx * STOP + rx * LANE, cz = -dz * STOP + rz * LANE;
    if (dx === 0) mark(RW, 0.4, cx, cz); else mark(0.4, RW, cx, cz);
  }

  return { vehicleHeads: buildVehicleHeads(scene), pedHeads: buildPedHeads(scene) };
}

// ---- signal heads -------------------------------------------------------------
function lampMaterial(color) {
  return new THREE.MeshStandardMaterial({ color: 0x222222, emissive: color, emissiveIntensity: 0 });
}

function buildVehicleHeads(scene) {
  const heads = [];
  for (const [name, a] of Object.entries(APPROACHES)) {
    const [dx, dz] = a.dir, [rx, rz] = rightOf(a.dir);
    const g = new THREE.Group();
    const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.12, 0.12, 4.2, 8), new THREE.MeshStandardMaterial({ color: COLORS.pole }));
    pole.position.y = 2.1;
    pole.castShadow = true;
    const housing = box(0.7, 2, 0.5, COLORS.housing, { castShadow: true });
    housing.position.y = 4.4;
    g.add(pole, housing);
    const lamps = {};
    [['red', 0xff2a2a, 0.6], ['yellow', 0xffb300, 0], ['green', 0x22ff66, -0.6]].forEach(([k, c, y]) => {
      const l = new THREE.Mesh(new THREE.SphereGeometry(0.22, 16, 12), lampMaterial(c));
      l.position.set(0, 4.4 + y, 0.26);
      g.add(l);
      lamps[k] = l;
    });
    g.position.set(-dx * (STOP + 0.6) + rx * (RW + 1), 0, -dz * (STOP + 0.6) + rz * (RW + 1));
    g.rotation.y = Math.atan2(-dx, -dz);   // face oncoming traffic
    scene.add(g);
    heads.push({ name, phase: a.phase, lamps });
  }
  return heads;
}

function buildPedHeads(scene) {
  const heads = [];
  for (const [name, cw] of Object.entries(CROSSWALKS)) {
    for (const side of [-1, 1]) {
      const g = new THREE.Group();
      const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.08, 0.08, 2.6, 8), new THREE.MeshStandardMaterial({ color: COLORS.pole }));
      pole.position.y = 1.3;
      const housing = box(0.5, 0.9, 0.35, COLORS.housing);
      housing.position.y = 2.6;
      const walk = new THREE.Mesh(new THREE.BoxGeometry(0.36, 0.3, 0.05), lampMaterial(0x33ff88));
      walk.position.set(0, 2.42, 0.19);
      const stop = new THREE.Mesh(new THREE.BoxGeometry(0.36, 0.3, 0.05), lampMaterial(0xff3a2a));
      stop.position.set(0, 2.78, 0.19);
      const button = new THREE.Mesh(new THREE.BoxGeometry(0.22, 0.3, 0.12), lampMaterial(0xffd000));
      button.position.set(0, 1.1, 0.12);
      g.add(pole, housing, walk, stop, button);
      const off = RW + 0.8;
      if (cw.axis === 'x') {
        g.position.set(side * off, 0, cw.at[1] + Math.sign(cw.at[1]) * 1.9);
        g.rotation.y = side > 0 ? -Math.PI / 2 : Math.PI / 2;   // face across the road
      } else {
        g.position.set(cw.at[0] + Math.sign(cw.at[0]) * 1.9, 0, side * off);
        g.rotation.y = side > 0 ? Math.PI : 0;
      }
      scene.add(g);
      heads.push({ crosswalk: name, road: cw.road, walk, stop, button });
    }
  }
  return heads;
}

export function updateHeads(world, sig, pedRequest, t) {
  const blink = Math.floor(t * 2) % 2 === 0;
  for (const h of world.vehicleHeads) {
    const s = sig.signals[h.phase];
    for (const [k, l] of Object.entries(h.lamps)) l.material.emissiveIntensity = k === s ? 2.2 : 0.04;
  }
  for (const h of world.pedHeads) {
    const p = sig.ped[h.road];
    h.walk.material.emissiveIntensity = p === 'walk' ? 2 : 0.04;
    h.stop.material.emissiveIntensity = p === 'dont_walk' || (p === 'flash' && blink) ? 2 : 0.04;
    h.button.material.emissiveIntensity = pedRequest?.[h.road] ? 1.6 : 0.05;
  }
}
