const RATE = 16000;
const STEP = 6400;
const SIDE = 0.14;
const R = SIDE / Math.sqrt(3);
// North, southwest, southeast. Coordinates are metres in the scene's X/Z plane.
export const MICS = [[0, -R], [-SIDE / 2, R / 2], [SIDE / 2, R / 2]];
const NAMES = { N: 'North', S: 'South', E: 'East', W: 'West' };

export function arrivalTimes(x, z) {
  const distances = MICS.map(([mx, mz]) => Math.hypot(x - mx, z - mz));
  const nearest = Math.min(...distances);
  return distances.map(distance => ({ distance, seconds: (distance - nearest) / 343 }));
}

export function microphoneFrames(wave, end, x, z, arrivals = arrivalTimes(x, z)) {
  return arrivals.map(({distance, seconds}) => {
    // Remove common propagation time, retaining fractional inter-mic delays.
    const delay = seconds * RATE;
    const gain = 100 * Math.min(1, 35 / Math.max(distance, 1));
    let bytes = '';
    for (let i = end - 256; i < end; i++) {
      const t = i - delay;
      const j = Math.floor(t);
      const v = wave[j] + (t - j) * ((wave[j + 1] ?? 0) - wave[j]);
      bytes += String.fromCharCode(128 + Math.round(v * gain));
    }
    return btoa(bytes);
  });
}

export function sirenWave() {
  const samples = new Float32Array(STEP * 20);
  for (let i = 0; i < samples.length; i++) {
    const hz = Math.floor(i / STEP) % 2 ? 1000 : 750;
    const t = i % STEP;
    const envelope = Math.min(1, t / 160, (STEP - t) / 160);
    samples[i] = envelope * Math.sin(2 * Math.PI * hz * t / RATE);
  }
  return samples;
}

export function setupPolice(sim, pico, log) {
  const button = document.getElementById('police');
  const status = document.getElementById('siren-status');
  const source = document.getElementById('siren-source');
  const priority = document.getElementById('priority');
  const result = document.getElementById('localization');
  const stats = document.getElementById('accuracy');
  const canvas = document.getElementById('mic-traces');
  const ctx = canvas.getContext('2d');
  const values = document.querySelectorAll('#mic-values b');
  const readings = document.getElementById('mic-readings');
  const marker = document.getElementById('mic-marker');
  const caption = document.getElementById('mic-caption');
  const pins = marker.querySelectorAll('span');
  const times = document.querySelectorAll('#mic-times b');
  const title = document.getElementById('arrival');
  const mode = document.getElementById('trace-mode');
  const freeze = document.getElementById('freeze');
  const colors = ['#64beff', '#ffca67', '#59ddae'];
  let pending, latest, frozen = false;

  function drawFrames(sample) {
    const delays = sample?.arrivals.map(a => Math.round(a.seconds * 1e6));
    const first = delays?.findIndex(t => t === 0);
    const data = sample?.frames.map(frame => atob(frame));
    // Align the display window to one crest on the earliest channel. All
    // channels retain the same time base, so the offset remains visible.
    let peak = 96;
    if (data) {
      for (let i = 97; i < 120; i++) {
        if (data[first].charCodeAt(i) > data[first].charCodeAt(peak)) peak = i;
      }
    }
    const names = delays?.flatMap((us, i) => us === 0 ? ['M' + (i + 1)] : []);
    title.textContent = data ? 'First signal at ' + names.join(' & ') : 'Waiting for siren';
    freeze.disabled = !sample;
    freeze.textContent = frozen ? 'Resume traces' : 'Freeze traces';
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    const scale = canvas.width / 20;
    ctx.strokeStyle = '#53647a';
    ctx.setLineDash([4, 5]);
    ctx.beginPath();
    ctx.moveTo(7 * scale, 0);
    ctx.lineTo(7 * scale, canvas.height);
    ctx.stroke();
    ctx.setLineDash([]);
    values.forEach((value, i) => {
      const color = colors[i];
      const early = delays?.[i] === 0;
      pins[i].style.color = times[i].style.color = value.parentElement.style.color = color;
      pins[i].classList.toggle('first', early);
      value.textContent = (sample?.hz[i] || '—') + ' Hz';
      times[i].textContent = !data ? '— μs' : early ? '0 μs' : '+' + delays[i] + ' μs';
      const y = 36 + i * 72;
      const pixels = data ? 25 / Math.max(1, data[i].charCodeAt(peak + Math.round(sample.arrivals[i].seconds * RATE)) - 128) : 0;
      ctx.strokeStyle = color;
      ctx.globalAlpha = data ? 1 : 0.25;
      ctx.lineWidth = 3;
      ctx.beginPath();
      for (let j = 0; j <= 20; j++) {
        const amplitude = data ? data[i].charCodeAt(peak - 7 + j) - 128 : 0;
        ctx.lineTo(j * scale, y - amplitude * pixels);
      }
      ctx.stroke();
      if (data) {
        ctx.fillStyle = color;
        ctx.beginPath();
        ctx.arc((7 + sample.arrivals[i].seconds * RATE) * scale, y - 25, 6, 0, Math.PI * 2);
        ctx.fill();
      }
    });
    ctx.globalAlpha = 1;
  }

  function clearTraces() {
    pending = latest = null;
    frozen = false;
    drawFrames(null);
  }
  clearTraces();
  freeze.onclick = () => {
    frozen = !frozen;
    if (frozen) freeze.textContent = 'Resume traces';
    else drawFrames(latest);
  };
  // The client serializes sync calls. Pair the returned frequencies with
  // exactly the frame that was sent, including when a request is delayed.
  pico.onState(({siren}) => {
    if (!pending || siren?.vehicle !== pending.id || !siren.mic_hz?.every(Boolean)) return;
    latest = { ...pending, hz: siren.mic_hz, received: performance.now() };
    if (!frozen) drawFrames(latest);
  });
  let total = 0, correct = 0, scored = false;
  pico.policeReport = () => {
    const car = sim.activePolice();
    if (!car) return null;
    const report = { id: car.id, crossing: sim.peds.some(p => p.stage === 'crossing') };
    // Only the physical single-mic demo needs external direction confirmation.
    if (pico.state?.siren?.source === 'adc') report.phase = car.a.phase;
    return report;
  };
  const wave = sirenWave();
  let context, player, start, detected = false;

  function stop() {
    if (player) {
      player.onended = null;
      player.stop();
      player.disconnect();
      player = null;
    }
    button.textContent = 'Dispatch from a random approach';
  }

  pico.audioFrame = () => {
    pending = null;
    if (!player || pico.state?.siren?.source !== 'pcm') return;
    const end = Math.floor((context.currentTime - start) * RATE);
    const car = sim.activePolice();
    if (!car || car.passed || end < 264 || end > wave.length) return;
    const arrivals = arrivalTimes(car.x, car.z);
    const frames = microphoneFrames(wave, end, car.x, car.z, arrivals);
    pending = { frames, arrivals, id: car.id };
    return frames;
  };

  button.onclick = async () => {
    if (player) return stop();
    button.disabled = true;
    try {
      context ??= new AudioContext();
      await context.resume();
      const existing = sim.activePolice();
      const car = existing || sim.spawnPolice();
      if (!car) {
        button.textContent = 'All approaches busy. Try again.';
        return;
      }
      if (!existing) {
        clearTraces();
        scored = false;
        if (pico.state?.siren?.source === 'pcm') total++;
        result.textContent = 'From ' + NAMES[car.k];
      }
      const buffer = context.createBuffer(1, wave.length, RATE);
      buffer.copyToChannel(wave, 0);
      const volume = context.createGain();
      volume.gain.value = 0.08;
      volume.connect(context.destination);
      player = context.createBufferSource();
      player.buffer = buffer;
      player.connect(volume);
      player.onended = stop;
      start = context.currentTime;
      player.start(start);
      button.textContent = 'Stop siren';
      log(existing ? 'Siren replay' : 'Police car from ' + car.k + ' / siren 8 s');
    } catch (error) {
      stop();
      button.textContent = 'Audio blocked. Check browser permissions.';
      log(error.message);
    } finally {
      button.disabled = false;
    }
  };

  function refresh() {
    const s = pico.online && pico.state?.siren;
    const single = s?.source === 'adc';
    readings.classList.toggle('hidden', single);
    marker.classList.toggle('hidden', single);
    caption.classList.toggle('hidden', single);
    const state = frozen ? 'Frozen' : !latest ? 'Idle' :
      performance.now() - latest.received > 600 ? 'Last frame' : 'Live';
    mode.textContent = state + ' · 1.25 ms window · Simulated delays at right';
    source.textContent = !pico.online ? 'Controller offline' : !s ? 'Waiting for a siren-enabled controller'
      : s.source === 'adc' ? 'GP26 microphone · ADC + DMA · 16 kHz'
      : '3 virtual mics · 16 kHz per channel · TDOA';
    status.textContent = !s ? 'No data' : (s.detected ? 'Siren detected' : 'Listening')
      + (s.hz ? ' · ' + s.hz + ' Hz' : '');
    status.classList.toggle('hit', !!s?.detected);
    const phase = pico.online && pico.state?.priority;
    const report = sim.activePolice();
    const direction = report && s?.vehicle === report.id && s.direction;
    if (report && s?.source === 'pcm') {
      if (direction && !scored) {
        scored = true;
        if (direction === report.k) correct++;
      }
      result.textContent = 'From ' + NAMES[report.k] + ' · Estimated ' +
        (direction ? NAMES[direction] + ' · ' + (direction === report.k ? 'Correct' : 'Incorrect')
          : player && !report.passed ? 'Analyzing…' : 'Unknown');
    }
    stats.textContent = s?.source === 'adc' ? 'Single mic · Direction supplied by the simulator'
      : total ? 'Correct estimates ' + correct + ' / ' + total + ' (' + Math.round(100 * correct / total) + '%)' : '';
    const name = p => p === 'A' ? 'North–south A' : 'East–west B';
    priority.textContent = phase
      ? name(phase) + (pico.state.signals[phase] === 'green' ? ' · Priority green' : ' · Waiting for clearance')
      : report ? 'Confirming siren and direction' : 'Adaptive control';
    priority.style.color = phase ? 'var(--yellow)' : '';
    if (!player && !button.disabled && report) button.textContent = 'Replay siren';
    if (!report && !player && button.textContent === 'Replay siren') stop();
    if (s?.detected && !detected) log('Siren detected');
    detected = !!s?.detected;
  }
  setInterval(refresh, 200);
  return () => {
    stop();
    total = correct = 0;
    clearTraces();
    result.textContent = stats.textContent = '';
  };
}
