import assert from 'node:assert/strict';
import { Scene } from 'three';
import { Simulation } from '../public/sim.js';
const events = [];
const sim = new Simulation(new Scene(), e => events.push(e));
sim.rates = {A:0,B:0,P:0};
const sig = {signals:{A:'red',B:'red'},ped:{A:'dont_walk',B:'dont_walk'}};
const advance = n => { for(let i=0;i<n;i++) sim.step(0.1,sig); };
for(const k of ['N','S','W','E']){
  sim.spawnCar(k);
  sim.spawnPed(k,true);
}
advance(10);
for (const f of Object.values(sim.sensors.frame)) assert.equal(f.radar.length,0);
advance(130);
for(const k of ['N','S','W','E']){
  const [[id,d,v,speed]] = sim.sensors.frame[k].radar;
  assert.equal(id,sim.cars[k][0].id);
  assert(Math.abs(d)<40 && Math.abs(v-200)<=10 && Math.abs(speed)<=8);
  assert.equal(sim.sensors.frame[k].tof.filter(d=>d<2300).length,1);
}
assert.equal(events.length,4);
assert(events.every(e=>e.type==='ped'));
sig.signals.A='green';
sig.ped.B='walk';
advance(100);
for(const k of ['N','S']) assert(!sim.sensors.frame[k].radar.some(r=>r[2]>30 && r[2]<370));
for(const k of ['E','W']) {
  assert(sim.sensors.frame[k].radar.some(r=>r[0]===sim.cars[k][0].id));
  assert(sim.sensors.frame[k].tof.every(d=>d===3000));
}
sim.clear();
for(const frame of Object.values(sim.sensors.frame)){
  assert.deepEqual(frame.radar,[]);
  assert(frame.tof.every(d=>d===3000));
}
console.log('Four approaches, red stop, green release, pedestrian sensing and reset passed');
