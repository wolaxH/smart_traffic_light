import { APPROACHES, STOP, CURB, CROSSWALKS, rightOf } from './world.js';

export const ENTRIES = Object.keys(CROSSWALKS);
// One calibrated roadside tracker per approach. Coordinates are in metres,
// with the first axis pointing upstream and the second toward the curb.
export const RADAR = { upstream: 4.2, lateral: 4.4, range: 46, min: -35, max: 1 };
export function roadPoint(k, u, v) {
  const [dx,dz] = APPROACHES[k].dir;
  return [-dx*u - dz*v, -dz*u + dx*v];
}

function scanRadar(k, targets, length) {
  const dir = APPROACHES[k].dir, right = rightOf(dir);
  const returns = [];
  for (const c of targets) {
    const u = -c.x*dir[0] - c.z*dir[1];
    const v = c.x*right[0] + c.z*right[1];
    const a = u - RADAR.upstream, b = v - RADAR.lateral;
    const range = Math.hypot(a,b), angle = Math.atan2(b,a)*180/Math.PI;
    if (range > RADAR.range || angle < RADAR.min || angle > RADAR.max) continue;
    const speed = c.v * (c.hx*dir[0] + c.hz*dir[1]);
    // Approximate a module's tracked-object output with bounded measurement
    // error, retaining stationary returns. No queue or signal state is sent.
    const cm = (m, error) => Math.round(m*100 + (2*Math.random()-1)*error);
    returns.push([c.id, cm(u - STOP - length/2, 8), cm(v, 10), cm(speed, 8)]);
  }
  return returns.sort((a,b) => a[1]-b[1]).slice(0,16);
}

// Each crossing has two curb banks, each sampled in three 65 cm cells.
// A cell reports the nearest surface in mm, not a pedestrian count.
export class TrafficSensors {
  constructor() { this.reset(); }

  reset() {
    this.elapsed = 0.1;
    this.frame = {};
    this.live = {};
    for (const k of ENTRIES) {
      this.frame[k] = { radar: [], tof: Array(6).fill(3000) };
      this.live[k] = { pressed: 0 };
    }
  }

  press(k) { this.live[k].pressed = 0.9; }

  scan(cars, peds, length, dt) {
    this.elapsed += dt;
    const targets = this.elapsed >= 0.1 ? Object.values(cars).flat() : null;
    if (targets) this.elapsed %= 0.1;
    for (const k of ENTRIES) {
      const { tof } = this.frame[k];
      const live = this.live[k];
      live.pressed = Math.max(0, live.pressed - dt);
      if (targets) this.frame[k].radar = scanRadar(k, targets, length);
      tof.fill(3000);
      const cw = CROSSWALKS[k];
      const axis = cw.axis === 'x' ? 0 : 1;
      for (const p of peds) {
        const across = p.pos[axis];
        if (Math.abs(Math.abs(across) - CURB) > 0.32) continue;
        const cell = Math.round((p.pos[1-axis] - cw.at[1-axis]) *
          Math.sign(cw.at[1-axis]) / 0.65);
        if (cell < 0 || cell > 2) continue;
        const index = (across > 0 ? 3 : 0) + cell;
        tof[index] = Math.min(tof[index], Math.round(3000 - (p.mesh.position.y + 0.73) * 1000));
      }
    }
  }
}
