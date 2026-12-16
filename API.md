# Pico signal controller API

The web app talks to the controller through the Node server (`/api/*` is forwarded).
The controller is `pico/Final/main.py`. The same code runs on the laptop (`python main.py`, port 8080)
and on the Pico 2 W (port 80). All bodies are JSON.

Phase **A** = north–south, phase **B** = east–west.

## Endpoints

| Method | Path          | Body                       | Returns                    |
|--------|---------------|----------------------------|----------------------------|
| GET    | `/api/state`  | –                          | state                      |
| POST   | `/api/sync`   | `{"events": [...]}`        | state (after applying events) |
| POST   | `/api/reset`  | `{}`                       | state (counters cleared, A green) |
| GET    | `/api/config` | –                          | tuning parameters          |
| POST   | `/api/config` | `{"K_WC": 2, ...}`         | tuning parameters          |

The web app calls `/api/sync` every 200 ms, and right away when an event happens.
Several events can arrive in one request.

## Events (sent by the simulation)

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
  "uptime": 125.4
}
```

## Switching logic (current formula, all values tunable)

```
T_sw = clamp(T_DEFAULT + K_F·f − K_WC·w_c − K_WT·w_t − K_PT·p_t,  T_KEEP_MIN, T_KEEP_MAX)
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
| FLOW_WINDOW | 30 s | sliding window for f (unit: **cars/min**). Measured over at least 10 s and at most the time since the green started |
| CLEAR_QUEUE | 1 | 1 = green also waits until `queue` of the green phase is 0 (see below); 0 = switch at T_sw only |

The green ends when `t_keep ≥ t_sw` **and**, with CLEAR_QUEUE = 1, the cars that stopped at red for this
phase have all departed (`queue[green] == 0`). T_KEEP_MAX still ends it in any case. So `t_keep` can pass `t_sw`
while a queue is being served. Without this rule, heavy traffic on both roads keeps pushing T_sw down to
T_KEEP_MIN before the queue clears. The time lost at every switch then makes the queues grow without bound
(see `compare/results/summary.md`).

The sequence is green → yellow (3 s) → all red (2 s) → the other phase goes green.
T_sw is recalculated 10× per second and after every `/api/sync`.
