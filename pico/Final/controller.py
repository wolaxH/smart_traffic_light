# Traffic signal controller logic (2 phases, adaptive switching time).
# Pure Python, compatible with MicroPython (Pico 2 W) and CPython (laptop).
#
#   Phase A = north-south, phase B = east-west. They just swap.
#   T_keep = time the current green has lasted.
#   T_sw   = F(f, w_t, w_c, p_t), clamped to [T_KEEP_MIN, T_KEEP_MAX].
#   When T_keep >= T_sw: green -> yellow -> all red -> other phase green.
#   CLEAR_QUEUE: the green also waits until the cars that stopped at red for
#   it have crossed (never past T_KEEP_MAX). Without it, heavy traffic on both
#   roads keeps cutting greens to T_KEEP_MIN before the queue clears, and the
#   time lost at every switch makes the queues grow without bound.

import time

try:  # MicroPython
    from time import ticks_ms, ticks_diff
except ImportError:  # CPython
    ticks_ms = None

DEFAULT_PARAMS = {
    "T_DEFAULT": 20.0,    # s   T_sw when there is no traffic
    "T_KEEP_MIN": 7.0,    # s   lower clamp (prevents flipping too fast)
    "T_KEEP_MAX": 45.0,   # s   upper clamp (prevents starvation)
    "T_YELLOW": 3.0,      # s
    "T_ALL_RED": 2.0,     # s   clearance between phases
    "K_F": 0.3,           # s per (car/min) of flow on green   -> extends green
    "K_WC": 1.5,          # s per car waiting at red            -> shortens green
    "K_WT": 0.4,          # s per s since 1st car hit red       -> shortens green
    "K_PT": 0.6,          # s per s since 1st pedestrian press  -> shortens green
    "K_PC": 0.5,          # s per occupied waiting cell on the blocked crossing
    "FLOW_WINDOW": 30.0,  # s   sliding window used to measure f
    "UPDATE_HZ": 10.0,    # fixed-frequency recalculation
    "CLEAR_QUEUE": 1.0,   # 1 = hold green until its waiting queue is served; 0 = off
}

OTHER = {"A": "B", "B": "A"}
ROADS = {"N": "A", "S": "A", "E": "B", "W": "B"}


class Clock:
    """Monotonic seconds that survive ticks_ms() wrap-around on the Pico."""

    def __init__(self):
        if ticks_ms:
            self._last = ticks_ms()
            self._acc = 0
        else:
            self._t0 = time.monotonic()

    def now(self):
        if ticks_ms:
            t = ticks_ms()
            self._acc += ticks_diff(t, self._last)
            self._last = t
            return self._acc / 1000
        return time.monotonic() - self._t0


class Controller:
    def __init__(self, params=None, on_change=None):
        self.params = dict(DEFAULT_PARAMS)
        if params:
            self.set_params(params)
        self.clock = Clock()
        self.on_change = on_change  # called with (signals, ped) when lights change
        self.reset()

    # ---------------------------------------------------------------- state --
    def reset(self, clearance=False):
        t = self.clock.now()
        self.green = "B" if clearance else "A"  # phase that has / is losing / is gaining right of way
        self.stage = "ALL_RED" if clearance else "GREEN"  # GREEN | YELLOW | ALL_RED
        self.stage_start = t
        self.priority = None
        self.priority_until = 0
        self.crossing = False
        self.queue = {"A": 0, "B": 0}           # cars waiting at the light
        self.sensor_time = None
        self.ped_count = {"A": 0, "B": 0}
        self.lanes = {k: {"tracks": {}, "queued": 0, "passed": 0,
                          "since": [None] * 6, "people": 0} for k in ROADS}
        self.w_start = {"A": None, "B": None}   # first car arrived at red
        self.p_start = {"A": None, "B": None}   # first ped asked to cross road X
        self.departures = {"A": [], "B": []}    # stop-line crossing timestamps
        self.t_sw = self.params["T_DEFAULT"]
        self.vars = {"f": 0.0, "w_t": 0.0, "w_c": 0, "p_t": 0.0}
        self._notify()

    def signal(self, phase):
        if self.stage == "ALL_RED" or phase != self.green:
            return "red"
        return "green" if self.stage == "GREEN" else "yellow"

    def ped_signal(self, road):
        # Pedestrians crossing road X walk alongside the OTHER phase's green.
        if self.green == OTHER[road]:
            if self.stage == "GREEN":
                return "walk"
            if self.stage == "YELLOW":
                return "flash"
        return "dont_walk"

    # --------------------------------------------------------------- events --
    def read_radar(self, lane, phase, targets, now):
        # Rows contain track ID, bumper distance to stop line, lateral position
        # and approach speed. All distances are in cm and speed is in cm/s.
        tracks = lane["tracks"]
        for key in list(tracks):
            if now - tracks[key]["seen"] > 0.8:
                del tracks[key]
        for row in targets[:16]:
            if not isinstance(row, list) or len(row) != 4 or not all(isinstance(v, int) for v in row):
                continue
            key, distance, lateral, speed = row
            if not (30 <= lateral <= 370 and -400 <= distance <= 4050 and speed >= -25):
                continue
            track = tracks.get(key)
            if track is None:
                if distance < 0:
                    continue
                track = tracks[key] = {"queued": False, "slow": None, "passed": False}
            track["seen"] = now
            if track["passed"]:
                continue
            # The margin is larger than the simulated position jitter.
            if distance < -10:
                self.departures[phase].append(now)
                lane["passed"] += 1
                track["passed"] = True
                track["queued"] = False
            elif not track["queued"]:
                if abs(speed) > 50 or self.signal(phase) == "green":
                    track["slow"] = None
                elif track["slow"] is None:
                    track["slow"] = now
                elif now - track["slow"] >= 0.6:
                    track["queued"] = True
        lane["queued"] = sum(1 for track in tracks.values() if track["queued"])

    def read_sensors(self, readings):
        """Process tracked objects and overhead range cells independently."""
        now = self.clock.now()
        for k, phase in ROADS.items():
            sample = readings.get(k)
            lane = self.lanes[k]
            if not isinstance(sample, dict):
                self.read_radar(lane, phase, [], now)
                continue
            radar, tof = sample.get("radar"), sample.get("tof")
            if not isinstance(radar, list) or not isinstance(tof, list) or len(tof) != 6:
                continue
            if any(not isinstance(n, int) or n < 0 for n in tof):
                continue
            self.sensor_time = now
            self.read_radar(lane, phase, radar, now)
            since = lane["since"]
            for i, mm in enumerate(tof):
                if not 400 <= mm <= 2300:
                    since[i] = None
                elif since[i] is None:
                    since[i] = now
            lane["people"] = sum(1 for start in since if start is not None and now - start >= 0.5)
        for phase, arms in (("A", "NS"), ("B", "EW")):
            self.queue[phase] = sum(self.lanes[k]["queued"] for k in arms)
            if not self.queue[phase]:
                self.w_start[phase] = None
            elif self.signal(phase) != "green" and self.w_start[phase] is None:
                self.w_start[phase] = now
            self.ped_count[phase] = sum(self.lanes[k]["people"] for k in arms)
            if self.ped_count[phase]:
                self.ped_press(phase)

    def handle_event(self, e):
        t = self.clock.now()
        kind = e.get("type")
        if kind == "arrive":            # car stopped at a red / yellow light
            p = e.get("phase")
            if p not in self.queue:
                return
            self.queue[p] += 1
            if self.queue[p] == 1 and self.w_start[p] is None and self.signal(p) != "green":
                self.w_start[p] = t
        elif kind == "depart":          # car crossed the stop line
            p = e.get("phase")
            if p not in self.queue:
                return
            if e.get("waited"):
                self.queue[p] = max(0, self.queue[p] - 1)
            self.departures[p].append(t)
        elif kind == "ped":             # crossing button for road X
            self.ped_press(e.get("road"))

    def ped_press(self, road):
        if road not in self.p_start:
            return
        # Only crossing the green road (or the road about to turn green) has
        # to wait. Crossing the red road is already allowed -> ignored.
        o = OTHER[road]
        must_wait = (self.green == road and self.stage == "GREEN") or \
                    (self.green == o and self.stage != "GREEN")
        if must_wait and self.p_start[road] is None:
            self.p_start[road] = self.clock.now()

    # ------------------------------------------------- T_sw = F(f,w_t,w_c,p_t)
    def compute_t_sw(self, t):
        P = self.params
        g = self.green
        r = OTHER[g]
        t_keep = t - self.stage_start

        cutoff = t - P["FLOW_WINDOW"]
        for ph in ("A", "B"):
            d = self.departures[ph]
            while d and d[0] < cutoff:
                d.pop(0)
        window = max(10.0, min(P["FLOW_WINDOW"], t_keep))
        n = 0
        for ts in self.departures[g]:
            if ts >= t - window:
                n += 1
        f = n / window * 60                     # cars / min on the green phase

        w_c = self.queue[r]
        w_t = 0.0 if self.w_start[r] is None else t - self.w_start[r]
        p_t = 0.0 if self.p_start[g] is None else t - self.p_start[g]

        raw = P["T_DEFAULT"] + P["K_F"] * f - P["K_WC"] * w_c \
            - P["K_WT"] * w_t - P["K_PT"] * p_t - P["K_PC"] * self.ped_count[g]
        self.vars = {"f": f, "w_t": w_t, "w_c": w_c, "p_t": p_t}
        return min(P["T_KEEP_MAX"], max(P["T_KEEP_MIN"], raw))

    def police_report(self, report, detected):
        # Only a matching live simulation report can renew an accepted request.
        if report is None:
            self.priority = None
            return
        if not isinstance(report, dict):
            return
        phase = report.get("phase")
        if phase not in ("A", "B"):
            return
        now = self.clock.now()
        if now >= self.priority_until:
            self.priority = None
        if self.priority is None and detected:
            self.priority = phase
        if self.priority == phase:
            self.priority_until = now + 3
            self.crossing = report.get("crossing", True)

    # --------------------------------------------------------- state machine
    def update(self):
        """Call at UPDATE_HZ and after every batch of events (hybrid update)."""
        P = self.params
        t = self.clock.now()
        in_stage = t - self.stage_start
        if self.sensor_time is not None and t - self.sensor_time > 3:
            self.sensor_time = None
            for phase in OTHER:
                self.queue[phase] = self.ped_count[phase] = 0
                self.w_start[phase] = None
            for lane in self.lanes.values():
                lane["tracks"] = {}
                lane["since"] = [None] * 6
                lane["queued"] = lane["people"] = 0
        if t >= self.priority_until:
            self.priority = None
        if self.stage == "GREEN":
            self.t_sw = self.compute_t_sw(t)
            if self.priority == self.green:
                return
            served = not P["CLEAR_QUEUE"] or self.queue[self.green] == 0 \
                or in_stage >= P["T_KEEP_MAX"]
            switch = (in_stage >= P["T_KEEP_MIN"] if self.priority
                      else in_stage >= self.t_sw and served)
            if switch:
                self._set_stage("YELLOW", t)
        elif self.stage == "YELLOW":
            if in_stage >= P["T_YELLOW"]:
                self._set_stage("ALL_RED", t)
        elif in_stage >= P["T_ALL_RED"]:
            if self.priority and self.crossing:
                return
            self.green = self.priority or OTHER[self.green]
            self.p_start[OTHER[self.green]] = None  # WALK actually begins
            self.w_start[self.green] = None       # this phase stops waiting
            self._set_stage("GREEN", t)
            self.t_sw = self.compute_t_sw(t)

    def _set_stage(self, stage, t):
        self.stage = stage
        self.stage_start = t
        self._notify()

    def _notify(self):
        if self.on_change:
            self.on_change(
                {"A": self.signal("A"), "B": self.signal("B")},
                {"A": self.ped_signal("A"), "B": self.ped_signal("B")},
            )

    # ------------------------------------------------------------------ API --
    def state(self):
        t = self.clock.now()

        def r2(v):
            return round(v * 100) / 100

        return {
            "state": self.green + "_" + self.stage,
            "priority": self.priority,
            "green": None if self.stage == "ALL_RED" else self.green,
            "signals": {"A": self.signal("A"), "B": self.signal("B")},
            "ped": {"A": self.ped_signal("A"), "B": self.ped_signal("B")},
            "ped_request": {"A": self.p_start["A"] is not None,
                            "B": self.p_start["B"] is not None},
            "t_keep": r2(t - self.stage_start) if self.stage == "GREEN" else 0,
            "t_stage": r2(t - self.stage_start),
            "t_sw": r2(self.t_sw),
            "t_keep_min": self.params["T_KEEP_MIN"],
            "t_keep_max": self.params["T_KEEP_MAX"],
            "f": r2(self.vars["f"]),
            "w_t": r2(self.vars["w_t"]),
            "w_c": self.vars["w_c"],
            "p_t": r2(self.vars["p_t"]),
            "queue": {"A": self.queue["A"], "B": self.queue["B"]},
            "ped_count": self.ped_count.copy(),
            "p_c": self.ped_count[self.green],
            "radar_passed": {k: lane["passed"] for k, lane in self.lanes.items()},
            "sensors_online": self.sensor_time is not None,
            "uptime": r2(t),
        }

    def sync(self, body):
        sensors = (body or {}).get("sensors")
        if isinstance(sensors, dict):
            self.read_sensors(sensors)
        for e in (body or {}).get("events", []):
            if isinstance(sensors, dict) and e.get("type") in ("arrive", "depart"):
                continue
            self.handle_event(e)
        self.update()  # event-driven recalculation
        return self.state()

    def set_params(self, p):
        for k in p:
            if k in DEFAULT_PARAMS:
                try:
                    self.params[k] = float(p[k])
                except (TypeError, ValueError):
                    pass
        return self.params
