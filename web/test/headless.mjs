// Headless check: runs the real simulation against the controller on :8080
// for N seconds and prints every phase switch.  Usage: node test/headless.mjs 60
import * as THREE from 'three';
import { Simulation } from '../public/sim.js';
const API = 'http://localhost:8080/api';
const post = (p, b) => fetch(API + p, { method: 'POST', body: JSON.stringify(b) }).then(r => r.json());
let state = await post('/reset', {});
let pending = [];
const sim = new Simulation(new THREE.Scene(), e => pending.push(e));
sim.rates = { A: 24, B: 12, P: 6 };
sim.turnShare = 0.4;
let collisions = 0, turned = 0; const stuck = new Map(); let maxStuck = 0;
const switches = []; let last = state.state; let maxQ = 0, steps = 0, peds = 0;
const T = +process.argv[2] || 75;
const t0 = Date.now();
while ((Date.now() - t0) / 1000 < T) {
  for (let i = 0; i < 4; i++) sim.step(0.05, state);
  await new Promise(r => setTimeout(r, 200));
  state = await post('/sync', { events: pending.splice(0), sensors: sim.sensors.frame });
  if (state.state !== last) { switches.push(`${((Date.now()-t0)/1000).toFixed(1)}s ${last}->${state.state} (t_sw=${state.t_sw}, f=${state.f}, w_c=${state.w_c}, w_t=${state.w_t}, p_t=${state.p_t})`); last = state.state; }
  for (const ph of ['A','B']) if (sim.waiting(ph) !== state.queue[ph]) { /* allow transient */ }
  const all = sim.allCars();
  for (let i = 0; i < all.length; i++) for (let j = i + 1; j < all.length; j++) {
    const a = all[i], b = all[j];
    for (const [ax, az] of a.discs) for (const [bx, bz] of b.discs) if (Math.hypot(ax - bx, az - bz) < 1.5) collisions++;
  }
  for (const c of all) {
    if (c.route === 'R' && c.s > 95) turned = Math.max(turned, c.id);
    const green = state.signals[c.a.phase] === 'green';
    const n = c.v < 0.05 && green ? (stuck.get(c.id) || 0) + 0.2 : 0;
    stuck.set(c.id, n); maxStuck = Math.max(maxStuck, n);
  }
  maxQ = Math.max(maxQ, state.queue.A, state.queue.B); steps++;
  peds = Math.max(peds, sim.peds.length);
}
console.log(switches.join('\n'));
const cars = Object.values(sim.cars).flat();
console.log('final sim waiting', sim.waiting('A'), sim.waiting('B'), 'pico queue', state.queue, 'maxQ', maxQ);
console.log('cars alive', cars.length, 'peds alive', sim.peds.length, 'peds stages', sim.peds.map(p=>p.stage).join(','));
console.log('collision samples', collisions, '| longest stop while own light green (s)', maxStuck.toFixed(1), '| a right-turner completed the turn:', turned > 0);
