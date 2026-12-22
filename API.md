# Pico signal controller API

The web app talks to the controller through the Node server (`/api/*` is forwarded).
The controller is `pico/Final/main.py`. The same code runs on the laptop (`python main.py`, port 8080)
and on the Pico 2 W (port 80). All bodies are JSON.

In network mode the optional `pcm` field on `POST /api/sync` contains three base64 strings, one per virtual microphone (north, southwest, southeast). Each contains 256 unsigned 8-bit samples at 16 kHz. A legacy mono string supports tone detection only. ADC mode ignores PCM. State responses include `siren` with `source` (`pcm` or `adc`), `vehicle`, `direction` (N/S/E/W or null), `frames` analysed during the current session, `hz` (0, 750 or 1000), and `detected` (boolean, held for 1.3 seconds after a qualifying transition).

Phase **A** = north–south, phase **B** = east–west.

`siren.mic_hz` lists the most recent detected tone for M1, M2 and M3 in Hz. Each value is 750, 1000 or 0 for no match or no fresh sample within 600 ms. ADC mode uses M1 only.

Send `"police":{"id":123,"crossing":false}` on every sync until the rear clears the far crosswalk, then send `"police":null`. Set `crossing` while any pedestrian is crossing. PCM mode derives the phase from audio and ignores any supplied phase. Only single-microphone ADC mode requires an additional `phase` field. A positive siren detection and a valid phase start priority. Matching reports renew it for 3 seconds even after playback ends. State field `priority` is `"A"`, `"B"` or `null`. The normal adaptive `t_sw` estimate does not govern priority operation.

## Endpoints

The laptop bridge supports `GET /api/transport` and `POST /api/transport` with a JSON `mode` of `auto`, `usb` or `local`. The same status is included in state responses as `transport`. Check `active` for the processor currently in use and `port` for the USB device. USB-only mode returns HTTP 503 when disconnected.

USB uses the Pico's CDC console. After a `SMART-TRAFFIC-USB/1` beacon the host sends newline-delimited ASCII JSON arrays of the form `[requestId,route,body]`. The board replies with `[requestId,status,result]`. The host verifies `hello`, sends `handoff` for a fresh all-red transition and then forwards the five controller endpoints below. Each request is limited to 8192 bytes. This protocol carries simulated data and does not exercise physical ADC, UART or I²C inputs.

| Method | Path          | Body                       | Returns                    |
|--------|---------------|----------------------------|----------------------------|
| GET    | `/api/state`  | –                          | state                      |
| POST   | `/api/sync`   | `{"events": [...]}`        | state (after applying events) |
| POST   | `/api/reset`  | `{}`                       | state (counters cleared, A green) |
| GET    | `/api/config` | –                          | tuning parameters          |
| POST   | `/api/config` | `{"K_WC": 2, ...}`         | tuning parameters          |

The web app calls `/api/sync` every 200 ms, and right away when an event happens.
Several events can arrive in one request.

## Virtual sensor snapshots

`POST /api/sync` accepts a `sensors` object keyed by N, S, E and W. Each arm carries a snapshot like `{"radar":[[7,1250,200,800]],"tof":[3000,1400,3000,3000,3000,3000]}`. Each radar row contains an ID, signed bumper distance to the stop line in cm (positive upstream), lateral position from the road centre in cm (positive on the inbound side), and signed approach speed in cm/s (positive toward the intersection). Send at most 16 tracked objects per arm. An empty array means no detections. This is a simulation format, independent of vendor UART protocols.

The controller counts a tracked approach crossing once when the bumper advances more than 10 cm beyond the line. Tracks expire after 0.8 s. State field `radar_passed` contains cumulative counts keyed by arm. ToF values are overhead distances in mm for three cells per curb. A cell at 400–2300 mm for at least 0.5 s counts as occupied. Reset clears the counters. After a 3 s gap the controller discards stale estimates.

The browser sends button events alongside these snapshots. Legacy `arrive` and `depart` events are ignored when a sensor snapshot is present.

## Events

| Event | Meaning |
|-------|---------|
| `{"type":"arrive","phase":"B"}` | A car stopped at a red/yellow light. Increments the queue. The first car starts `w_t`. |
| `{"type":"depart","phase":"A","waited":true}` | A car crossed the stop line. If `waited`, decrements the queue. Every departure counts toward flow `f`. |
| `{"type":"ped","road":"A"}` | Crossing button pressed for a crosswalk that crosses road A. Starts `p_t` only if road A is green (or about to turn green). Otherwise it is ignored. |

## State

```json
{
  "state": "A_GREEN",                 // A_GREEN | A_YELLOW | A_ALL_RED | B_GREEN | ...
  "green": "A",                       // null during all-red
  "signals": {"A": "green", "B": "red"},          // green | yellow | red
  "ped": {"A": "dont_walk", "B": "walk"},         // crosswalks crossing road X: walk | flash | dont_walk
  "ped_request": {"A": false, "B": false},
  "t_keep": 5.2, "t_stage": 5.2, "t_sw": 16.9,
  "t_keep_min": 7, "t_keep_max": 45,
  "f": 10.6, "w_t": 3.2, "w_c": 2, "p_t": 3.2,
  "queue": {"A": 0, "B": 2},
  "ped_count": {"A": 1, "B": 0},
  "p_c": 1, "sensors_online": true,
  "uptime": 125.4
}
```

## Switching logic (current formula, all values tunable)

```
T_sw = clamp(T_DEFAULT + K_F·f − K_WC·w_c − K_WT·w_t − K_PT·p_t − K_PC·p_c,  T_KEEP_MIN, T_KEEP_MAX)
```

| Param | Default | Meaning |
|-------|---------|---------|
| T_DEFAULT | 20 s | T_sw with no traffic |
| T_KEEP_MIN | 7 s | minimum green |
| T_KEEP_MAX | 45 s | maximum green (anti-starvation) |
| K_F | 0.3 s per car/min | flow on green extends green |
| K_WC | 1.5 s / car | cars waiting at red shorten green |
| K_WT | 0.4 s / s | waiting time of the first red car shortens green |
| K_PT | 0.6 s / s | pedestrian waiting time shortens green |
| K_PC | 0.5 s / occupied cell | waiting pedestrians crossing the current green road shorten green |
| FLOW_WINDOW | 30 s | sliding window for f (unit: **cars/min**). Measured over at least 10 s and at most the time since the green started |
| CLEAR_QUEUE | 1 | 1 = green also waits until `queue` of the green phase is 0 (see below); 0 = switch at T_sw only |

The green ends when `t_keep ≥ t_sw` **and**, with CLEAR_QUEUE = 1, the cars that stopped at red for this
phase have all departed (`queue[green] == 0`). T_KEEP_MAX still ends it in any case. So `t_keep` can pass `t_sw`
while a queue is being served. Without this rule, heavy traffic on both roads keeps pushing T_sw down to
T_KEEP_MIN before the queue clears. The time lost at every switch then makes the queues grow without bound
(see `compare/results/summary.md`).

The sequence is green → yellow (3 s) → all red (2 s) → the other phase goes green.
T_sw is recalculated 10× per second and after every `/api/sync`.
