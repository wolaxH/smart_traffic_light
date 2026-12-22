import * as THREE from 'three';
import { APPROACHES, CROSSWALKS, CURB, STOP, rightOf } from './world.js';
import { RADAR, ENTRIES, roadPoint } from './sensors.js';

const names = { N: 'North', S: 'South', E: 'East', W: 'West' };
const $ = id => document.getElementById(id);
const BLUE = '#58d6ff', TOF = '#c5a0ff', HIT = '#ffbb42';

function row(table, name) {
  const tr = $(table).insertRow();
  tr.insertCell().textContent = name;
  return [tr.insertCell(), tr.insertCell(), tr.insertCell()];
}

export function setupDevices(host, scene, camera, sim, pico) {
  const inLane = ([,d,v,speed]) => d >= -10 && v >= 30 && v <= 370 && speed >= -25;
  const group = new THREE.Group();
  scene.add(group);
  const overlay = document.createElement('div');
  overlay.className = 'device-layer';
  host.appendChild(overlay);
  const chart = {}, compare = {}, tags = [], lamps = [];
  const toggle = $('toggle-devices');
  toggle.onclick = () => {
    group.visible = !group.visible;
    overlay.hidden = !group.visible;
    toggle.textContent = group.visible ? 'Hide sensors' : 'Show sensors';
    toggle.setAttribute('aria-pressed', String(group.visible));
  };

  function box(x, y, z, width, height, depth, color, active, opacity = 1) {
    const mat = new THREE.MeshBasicMaterial({ color, transparent: opacity < 1, opacity });
    const obj = new THREE.Mesh(new THREE.BoxGeometry(width, height, depth), mat);
    obj.position.set(x, y, z);
    group.add(obj);
    lamps.push({mat, active, color});
  }

  function tag(k, text, x, y, z, color, active, type) {
    const node = document.createElement(type === 'ped' ? 'button' : 'span');
    node.className = 'device-tag';
    node.textContent = text;
    node.style.setProperty('--tint', color);
    const line = document.createElement('i');
    node.appendChild(line);
    if (type === 'ped') {
      node.title = names[k] + ' crossing. Click to add a pedestrian and request a crossing.';
      const [rx,rz] = rightOf(APPROACHES[k].dir);
      node.onclick = () => sim.spawnPed(k, true, -(rx || rz));
    }
    overlay.appendChild(node);
    tags.push({node, line, origin: new THREE.Vector3(x,y,z), active, type, k});
  }

  for (const k of ENTRIES) {
    chart[k] = row('detector-rows', names[k]);
    const {dir} = APPROACHES[k];
    const [dx,dz] = dir, [rx,rz] = rightOf(dir);
    const [mx,mz] = roadPoint(k,RADAR.upstream,RADAR.lateral);
    const active = () => sim.sensors.frame[k].radar.some(inLane);
    box(mx,2.1,mz,0.16,4.2,0.16,'#303d48',()=>false);
    box(mx,4.25,mz,0.78,0.75,0.78,'#132636',()=>false);
    box(mx-dx*0.41,4.25,mz-dz*0.41,dx ? 0.09 : 0.64,0.52,dz ? 0.09 : 0.64,BLUE,active);
    tag(k,k + ' Radar',mx,4.25,mz,BLUE,active,'radar');

    // The plotted sector and detection gate use the same mounting geometry.
    const apex = new THREE.Vector3(mx,0.27,mz);
    const arc = [];
    for (let i=0; i<=36; i++) {
      const theta = (RADAR.min+(RADAR.max-RADAR.min)*i/36)*Math.PI/180;
      const [x,z] = roadPoint(k,RADAR.upstream + RADAR.range*Math.cos(theta),
                              RADAR.lateral + RADAR.range*Math.sin(theta));
      arc.push(new THREE.Vector3(x,0.27,z));
    }
    const vertices = [];
    for (let i=1; i<arc.length; i++) vertices.push(apex,arc[i-1],arc[i]);
    group.add(new THREE.Mesh(new THREE.BufferGeometry().setFromPoints(vertices),
      new THREE.MeshBasicMaterial({color:BLUE,transparent:true,opacity:0.12,
        side:THREE.DoubleSide,depthWrite:false})));
    group.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints([apex,...arc,apex]),
      new THREE.LineBasicMaterial({color:BLUE,transparent:true,opacity:0.7})));

    const cw = CROSSWALKS[k];
    const x = cw.at[0] - dx*0.65, z = cw.at[1] - dz*0.65;
    for (const side of [-1,1]) {
      const a = x + side*rx*CURB, b = z + side*rz*CURB;
      const start = (rx || rz)*side > 0 ? 3 : 0;
      for (let j=0; j<3; j++) {
        const cell = start+j;
        box(a-dx*(j-1)*0.65,0.23,b-dz*(j-1)*0.65,0.58,0.08,0.58,TOF,
          () => sim.sensors.frame[k].tof[cell] < 3000,0.88);
      }
      box(a,3.05,b,0.45,0.3,0.45,TOF,() => sim.sensors.frame[k].tof.slice(start,start+3).some(v=>v<3000));
      box(a-dx*1.16,1.59,b-dz*1.16,0.12,2.92,0.12,'#394456',()=>false);
      box(a-dx*0.58,3.05,b-dz*0.58,dx ? 1.2 : 0.12,0.12,dz ? 1.2 : 0.12,'#394456',()=>false);
    }
    tag(k,k + ' ToF · Walk',x-rx*CURB,3.05,z-rz*CURB,TOF,
      () => sim.sensors.live[k].pressed > 0 || sim.sensors.frame[k].tof.some(v=>v<3000),'ped');
  }
  for (const ph of ['A','B']) {
    compare[ph] = row('compare-rows', 'Cars ' + ph);
    compare['p'+ph] = row('compare-rows', 'People ' + ph);
  }

  // Project device anchors every frame. Spread labels outwards and keep the
  // centre clear for the magnified microphone triangle.
  const point = new THREE.Vector3(), centre = new THREE.Vector3();
  const trackLabels = [];
  function drawTracks(w,h,occupied) {
    let used = 0;
    if ($('show-tracks').checked) for (const k of ENTRIES) {
      for (const row of sim.sensors.frame[k].radar) {
        if (!inLane(row)) continue;
        const [id,d,v,speed] = row;
        const [worldX,worldZ] = roadPoint(k,STOP+2.1+d/100,v/100);
        point.set(worldX,2.6,worldZ).project(camera);
        if (point.z > 1 || point.z < -1) continue;
        if (!trackLabels[used]) {
          const label = document.createElement('span');
          label.className = 'radar-track';
          overlay.appendChild(label);
          trackLabels.push(label);
        }
        const x = (point.x+1)*w/2, y = (1-point.y)*h/2;
        const top = [y-9,y-30,y+14,y-51].find(cy => cy>8 && cy<h-8 &&
          !occupied.some(o=>Math.abs(o.left-x)<o.half+36 && Math.abs(o.top-cy)<20));
        if (top === undefined) continue;
        occupied.push({left:x,top,half:36});
        const label = trackLabels[used++];
        label.hidden = false;
        label.textContent = '#' + id + '  ' + Math.round(Math.max(0,speed)*0.036) + ' km/h';
        label.style.left = x + 'px';
        label.style.top = (top+8) + 'px';
      }
    }
    for (; used<trackLabels.length; used++) trackLabels[used].hidden = true;
  }

  function draw() {
    if (!group.visible) return;
    for (const lamp of lamps) lamp.mat.color.set(lamp.active() ? HIT : lamp.color);
    const w = host.clientWidth, h = host.clientHeight;
    centre.set(0,0,0).project(camera);
    const occupied = [];
    for (const {node,line,origin,active,type} of tags) {
      point.copy(origin).project(camera);
      const x = (point.x+1)*w/2, y = (1-point.y)*h/2;
      node.hidden = point.z > 1 || point.z < -1 || x < 0 || x > w || y < 0 || y > h;
      if (node.hidden) continue;
      node.classList.toggle('triggered',active());
      const vx = (point.x-centre.x)*w/2, vy = (centre.y-point.y)*h/2;
      const dist = Math.hypot(vx,vy) || 1;
      const half = type === 'ped' ? 48 : 33;
      const radius = Math.max(dist + 30, type === 'ped' ? 144 : 105);
      let left, top;
      for (let n=0;n<10;n++) {
        const shift = Math.ceil(n/2)*(n%2 ? -30 : 30);
        left = Math.max(half+3, Math.min(w-half-3,x+((radius-dist)*vx-shift*vy)/dist));
        top = Math.max(15, Math.min(h-15,y+((radius-dist)*vy+shift*vx)/dist));
        if (!occupied.some(o=>Math.abs(o.left-left)<o.half+half && Math.abs(o.top-top)<28)) break;
      }
      occupied.push({left,top,half});
      node.style.transform = 'translate(' + left + 'px,' + top + 'px) translate(-50%,-50%)';
      const length = Math.hypot(x-left,y-top);
      const edge = Math.min((half-3)*length/Math.abs(x-left),11*length/Math.abs(y-top));
      line.style.clipPath = 'inset(0 0 0 ' + edge + 'px)';
      line.style.width = length + 'px';
      line.style.transform = 'rotate(' + Math.atan2(y-top,x-left) + 'rad)';
    }
    drawTracks(w,h,occupied);
  }

  function panel() {
    const state = pico.online && pico.state?.sensors_online ? pico.state : null;
    for (const k of ENTRIES) {
      const {radar,tof} = sim.sensors.frame[k];
      const vehicles = radar.filter(inLane);
      const values = [vehicles.length,state?.radar_passed?.[k] ?? '—',tof.filter(v=>v<3000).length];
      chart[k].forEach((cell,i) => {
        cell.textContent = values[i] + (i===2 ? ' / 6' : '');
        cell.classList.toggle('hit', i!==1 && values[i]>0);
      });
    }
    $('sensor-link').textContent = state ? 'Receiving data' : 'Not synced';
    function update(cells,real,estimate) {
      cells[0].textContent = real;
      cells[1].textContent = estimate ?? '—';
      const diff = estimate - real;
      cells[2].textContent = estimate == null ? '—' : (diff>0 ? '+' : '') + diff;
      cells[2].classList.toggle('hit', estimate != null && diff !== 0);
    }
    for (const ph of ['A','B']) {
      update(compare[ph],sim.waiting(ph),state?.queue[ph]);
      update(compare['p'+ph],sim.peds.filter(p=>p.road===ph && p.stage==='waiting').length,state?.ped_count[ph]);
    }
  }
  return { draw, panel };
}
