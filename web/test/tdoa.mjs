import assert from 'node:assert/strict';
import { Scene } from 'three';
import { Simulation } from '../public/sim.js';
import { microphoneFrames, sirenWave } from '../public/police.js';

const sim = new Simulation(new Scene(), () => {});
const wave = sirenWave();
const directions = new Set();
const random = Math.random;
for (const draw of [0.1, 0.3, 0.6, 0.9]) {
  sim.clear();
  Math.random = () => draw;
  const car = sim.spawnPolice();
  Math.random = random;
  directions.add(car.k);
  for (const position of [0, 45, 80]) {
    car.s = position;
    sim.pose(car);
    const packets = Array.from({length: 12}, (_, i) =>
      microphoneFrames(wave, 1550 + 3200*i, car.x, car.z));
    console.log(JSON.stringify([car.k, packets]));
  }
}
assert.equal(directions.size, 4);
sim.clear();
for (const k of ['N','E','S']) sim.spawnCar(k);
assert.equal(sim.spawnPolice().k, 'W');
assert.equal(sim.spawnPolice(), null);
