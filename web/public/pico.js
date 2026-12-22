// Client for the Pico signal controller (through the local Node proxy).
// Events are queued and sent in one POST /api/sync, which returns the latest
// signal state. If nothing happens we still sync every POLL_MS so the UI
// sees time-based changes (T_keep, w_t, p_t, phase switches).

const POLL_MS = 200;
const OFFLINE_AFTER_MS = 2000;

export class PicoClient {
  constructor() {
    this.pending = [];
    this.state = null;
    this.inFlight = false;
    this.lastOk = 0;
    this.lastAttempt = 0;
    this.lastError = '';
    this.rtt = 0;
    this.listeners = [];
  }

  get online() { return this.state !== null && performance.now() - this.lastOk < OFFLINE_AFTER_MS; }

  onState(fn) { this.listeners.push(fn); }

  send(event) {
    this.pending.push(event);
    this.flush();
  }

  tick() {
    if (performance.now() - this.lastAttempt >= POLL_MS) this.flush();
  }

  async flush() {
    if (this.inFlight) return;
    this.inFlight = true;
    this.lastAttempt = performance.now();
    const events = this.pending.splice(0);
    const t0 = performance.now();
    try {
      const r = await fetch('/api/sync', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ events, sensors: this.sensorFrame?.(),
          pcm: this.audioFrame?.(), police: this.policeReport?.() }),
      });
      const json = await r.json();
      if (!r.ok) {
        if (r.status === 503) this.state = null;
        throw new Error(json.error || `HTTP ${r.status}`);
      }
      this.state = json;
      this.lastOk = performance.now();
      this.rtt = this.lastOk - t0;
      this.lastError = '';
      for (const fn of this.listeners) fn(json);
    } catch (err) {
      // keep the events so the Pico's counters stay in sync once it is back
      this.pending.unshift(...events);
      if (this.pending.length > 500) this.pending.splice(0, this.pending.length - 500);
      this.lastError = err.message;
    } finally {
      this.inFlight = false;
      if (this.pending.length) setTimeout(() => this.flush(), this.lastError ? 500 : 0);
    }
  }

  async reset() {
    this.pending = [];
    try { await fetch('/api/reset', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: '{}' }); }
    catch { /* shown as offline by the next sync */ }
  }

  async getTarget() {
    return (await (await fetch('/local/target')).json()).target;
  }

  async transport(mode) {
    const r = await fetch('/api/transport', mode ? {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ mode }),
    } : {});
    const data = await r.json();
    if (!r.ok) throw new Error(data.error || 'USB bridge unavailable');
    return data;
  }

  async setTarget(target) {
    const r = await fetch('/local/target', {
      method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ target }),
    });
    this.state = null;
    this.lastOk = 0;
    return (await r.json()).target;
  }

  async getConfig() {
    const r = await fetch('/api/config');
    if (!r.ok) throw new Error('config not supported');
    return r.json();
  }

  async setConfig(params) {
    const r = await fetch('/api/config', {
      method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(params),
    });
    return r.json();
  }

  // Signal states the simulation should obey. Fail safe: all red when offline.
  signals() {
    if (!this.online || !this.state) {
      return { signals: { A: 'red', B: 'red' }, ped: { A: 'dont_walk', B: 'dont_walk' } };
    }
    return this.state;
  }
}
