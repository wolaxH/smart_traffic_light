#!/usr/bin/env python3
"""Adaptive vs. fixed-time signal comparison.

Runs identical simulated traffic (same random arrivals) through several signal
controllers and compares vehicle delay, queues and pedestrian waits.

  adaptive : the project's controller, pico/Final/controller.py, imported
             unchanged with its default parameters (CLEAR_QUEUE on) and
             driven by a simulated clock.
  original : the same controller with CLEAR_QUEUE = 0, i.e. the formula
             alone, as first written. Kept to show why the rule was added.
  min15    : original + T_KEEP_MIN = 15 s, the alternative fix that was tried.
  fixed    : a traditional fixed-time plan. It subclasses the same Controller,
             so the stage sequence (green -> yellow -> all red), the yellow /
             all-red times and the vehicle / pedestrian signal mapping are
             identical. Only the green time differs: a constant instead of
             T_sw = F(f, w_c, w_t, p_t), with CLEAR_QUEUE off. Button presses
             do not change it.

Traffic model (point queues, one lane per approach, 4 approaches):
  - cars arrive as Poisson streams; each approach gets half of its phase's
    rate, like the web simulation
  - a car passes without stopping if its light lets it go and the lane is free
  - a queue discharges at a saturation headway, after a start-up delay
  - cars keep crossing during the first YELLOW_USE seconds of yellow
  - pedestrians arrive at one of the 4 crosswalks; if the walk signal is not
    on, they press the button and wait for WALK
Events sent to the controller use its event interface (API.md):
  arrive {phase}          a car is held at a non-green light
  depart {phase, waited}  a car crosses the stop line
  ped {road}              a crossing button press
The web simulation no longer sends arrive / depart: it sends virtual radar and
ToF snapshots, from which the controller estimates the queue. This script
feeds exact counts instead, so it measures the timing logic with perfect
detection, not the sensor estimator.
The controller receives the events of every 0.1 s step through sync(), which
also runs its update(), i.e. the 10 Hz control loop of main.py.

Usage (from the project root):
  python compare/signal_compare.py            # full run -> compare/results/
  python compare/signal_compare.py --quick    # short smoke test
"""

import argparse
import hashlib
import json
import os
import random
import sys
import time
from collections import deque
from multiprocessing import Pool

sys.dont_write_bytecode = True  # keep __pycache__ out of the Pico project folder
HERE = os.path.dirname(os.path.abspath(__file__))
CONTROLLER_DIR = os.path.join(HERE, "..", "pico", "Final")
sys.path.insert(0, CONTROLLER_DIR)

from controller import DEFAULT_PARAMS, OTHER, Controller  # noqa: E402

# ------------------------------------------------------------------ model --
DT = 0.1            # s, simulation step (= the controller's UPDATE_HZ of 10)
HEADWAY = 2.0       # s, saturation headway per lane (about 1800 veh/h)
STARTUP = 2.0       # s, delay before the first queued car moves on green
YELLOW_USE = 2.0    # s, cars still cross during the first part of yellow
WASTE_GAP = 3.0     # s, no departure for this long = green serves nobody
WARMUP = 300.0      # s, statistics ignore arrivals before this
DURATION = 3600.0   # s, arrivals stop after this
DRAIN_MAX = 3600.0  # s, extra time allowed to empty the queues

APPROACH_PHASE = {"N": "A", "S": "A", "E": "B", "W": "B"}
CROSSWALK_ROAD = {"N": "A", "S": "A", "E": "B", "W": "B"}

# segments: (start time s, phase A cars/min, phase B cars/min); peds: per min
SCENARIOS = [
    {"key": "low", "name": "離峰（車少）", "name_en": "Off-peak",
     "segments": [(0, 4, 4)], "peds": 1},
    {"key": "balanced", "name": "平衡車流", "name_en": "Balanced",
     "segments": [(0, 10, 10)], "peds": 3},
    {"key": "rush", "name": "單向尖峰（A 多）", "name_en": "One-way rush (A heavy)",
     "segments": [(0, 30, 5)], "peds": 3},
    {"key": "heavy", "name": "雙向繁忙", "name_en": "Heavy both ways",
     "segments": [(0, 22, 22)], "peds": 4},
    {"key": "peds", "name": "行人多", "name_en": "Many pedestrians",
     "segments": [(0, 10, 10)], "peds": 12},
    {"key": "shift", "name": "尖峰轉移（時變）", "name_en": "Shifting peak (time-varying)",
     "segments": [(0, 28, 6), (1200, 10, 10), (2400, 6, 28)], "peds": 3},
]

BASELINE_GREEN = DEFAULT_PARAMS["T_DEFAULT"]       # fixed plan with the same default
GRID = [10, 15, 20, 25, 30, 35, 40, 45]           # fixed greens tried for "best fixed"
DEMAND_LEVELS = [2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26]   # cars/min per phase
DEMAND_PEDS = 3

# Controller specs: "adaptive", ("adaptive", ((param, value), ...)) or (green_a, green_b)
ADAPTIVE = "adaptive"
ORIGINAL = ("adaptive", (("CLEAR_QUEUE", 0.0),))
MIN15 = ("adaptive", (("CLEAR_QUEUE", 0.0), ("T_KEEP_MIN", 15.0)))
BASELINE = (BASELINE_GREEN, BASELINE_GREEN)
NAMES = {"fixed": "固定 %g 秒" % BASELINE_GREEN, "original": "自適應原版",
         "adaptive": "自適應改良版", "min15": "原版 + 最短綠燈 15 秒"}
NAMES_EN = {"fixed": "Fixed %g s" % BASELINE_GREEN, "original": "Original adaptive",
            "adaptive": "Improved adaptive", "min15": "Original + 15 s min green"}


class SimClock:
    """Replaces controller.Clock so the controller runs on simulated time."""

    def __init__(self):
        self.t = 0.0

    def now(self):
        return self.t


class FixedTimeController(Controller):
    """Traditional fixed-time plan built on the project's Controller."""

    def __init__(self, green_a, green_b):
        self.fixed = {"A": float(green_a), "B": float(green_b)}
        super().__init__(params={"CLEAR_QUEUE": 0.0})   # a fixed plan never extends green

    def compute_t_sw(self, t):
        return self.fixed[self.green]


def make_controller(spec, clock):
    if spec == ADAPTIVE:
        ctrl = Controller()
    elif spec[0] == "adaptive":
        ctrl = Controller(params=dict(spec[1]))
    else:
        ctrl = FixedTimeController(*spec)
    ctrl.clock = clock
    ctrl.reset()
    return ctrl


# ----------------------------------------------------------------- demand --
def poisson(rng, segments, rate_of, end):
    """Arrival times of a Poisson stream with piecewise-constant rate (per s)."""
    times = []
    for i, seg in enumerate(segments):
        s0 = seg[0]
        s1 = segments[i + 1][0] if i + 1 < len(segments) else end
        lam = rate_of(seg)
        t = s0
        while lam > 0:
            t += rng.expovariate(lam)
            if t >= s1:
                break
            times.append(t)
    return times


def make_demand(scn, seed):
    cars = {}
    for k, ph in APPROACH_PHASE.items():
        idx = 1 if ph == "A" else 2
        rng = random.Random("%d-car-%s" % (seed, k))
        cars[k] = poisson(rng, scn["segments"], lambda s, i=idx: s[i] / 2 / 60, DURATION)
    rng = random.Random("%d-ped" % seed)
    ped_times = poisson(rng, [(0,)], lambda s: scn["peds"] / 60, DURATION)
    peds = [(t, CROSSWALK_ROAD[rng.choice("NSEW")]) for t in ped_times]
    return cars, peds


# -------------------------------------------------------------- simulation --
class Car:
    __slots__ = ("arrival", "stopped")

    def __init__(self, arrival):
        self.arrival = arrival
        self.stopped = False


class Lane:
    def __init__(self, phase):
        self.phase = phase
        self.queue = deque()
        self.unmarked = 0         # cars at the tail not yet held at a red light
        self.next_free = 0.0      # earliest time the next car may cross
        self.prev_sig = None
        self.ai = 0               # index of the next arrival


def percentile(sorted_vals, q):
    if not sorted_vals:
        return 0.0
    i = min(len(sorted_vals) - 1, int(round(q * (len(sorted_vals) - 1))))
    return sorted_vals[i]


def simulate(scn, seed, spec, record=False):
    cars, peds = make_demand(scn, seed)
    clock = SimClock()
    ctrl = make_controller(spec, clock)
    lanes = {k: Lane(ph) for k, ph in APPROACH_PHASE.items()}
    ped_wait = {"A": deque(), "B": deque()}
    held = {"A": 0, "B": 0}       # mirror of the controller's queue counts
    last_dep = {"A": -1e9, "B": -1e9}
    pi = 0

    delays, stops, ped_waits = [], 0, []
    queue_area, queue_max, wasted = 0.0, 0, 0.0
    greens = {"A": [], "B": []}
    green_start, n_greens = 0.0, 0
    series = []
    n = 0

    while True:
        t = n * DT
        n += 1
        clock.t = t
        if t > DURATION and pi >= len(peds) and not ped_wait["A"] and not ped_wait["B"] \
                and all(not ln.queue and ln.ai >= len(cars[k]) for k, ln in lanes.items()):
            break
        if t > DURATION + DRAIN_MAX:
            break
        measuring = WARMUP <= t <= DURATION
        events = []
        in_stage = t - ctrl.stage_start
        qlen = {"A": 0, "B": 0}

        for k, ln in lanes.items():
            p = ln.phase
            sig = ctrl.signal(p)
            can_go = sig == "green" or (sig == "yellow" and in_stage < YELLOW_USE)
            if sig == "green" and ln.prev_sig != "green" and ln.queue:
                ln.next_free = max(ln.next_free, t + STARTUP)
            ln.prev_sig = sig

            arr = cars[k]
            while ln.ai < len(arr) and arr[ln.ai] <= t:
                ln.queue.append(Car(arr[ln.ai]))
                ln.unmarked += 1
                ln.ai += 1

            if can_go and ln.queue:       # HEADWAY > DT, so at most one per step
                car = ln.queue[0]
                dep = max(car.arrival, ln.next_free)
                if dep <= t:
                    ln.queue.popleft()
                    if car.stopped:
                        held[p] -= 1
                    else:
                        ln.unmarked -= 1
                    ln.next_free = dep + HEADWAY
                    last_dep[p] = dep
                    events.append({"type": "depart", "phase": p, "waited": car.stopped})
                    if WARMUP <= car.arrival <= DURATION:
                        delays.append(dep - car.arrival)
                        stops += car.stopped

            if not can_go and ln.unmarked:
                q = ln.queue
                for i in range(len(q) - ln.unmarked, len(q)):
                    q[i].stopped = True
                    events.append({"type": "arrive", "phase": p})
                held[p] += ln.unmarked
                ln.unmarked = 0
            qlen[p] += len(ln.queue)

        walk = {r: ctrl.ped_signal(r) for r in ("A", "B")}
        while pi < len(peds) and peds[pi][0] <= t:
            ta, road = peds[pi]
            pi += 1
            if walk[road] == "walk":
                if WARMUP <= ta <= DURATION:
                    ped_waits.append(0.0)
            else:
                ped_wait[road].append(ta)
                events.append({"type": "ped", "road": road})
        for road in ("A", "B"):
            if walk[road] == "walk":
                while ped_wait[road]:
                    ta = ped_wait[road].popleft()
                    if WARMUP <= ta <= DURATION:
                        ped_waits.append(t - ta)

        if measuring:
            queue_area += (qlen["A"] + qlen["B"]) * DT
            queue_max = max(queue_max, qlen["A"], qlen["B"])
            if ctrl.stage == "GREEN":
                g = ctrl.green
                if qlen[g] == 0 and t - last_dep[g] > WASTE_GAP and qlen[OTHER[g]] > 0:
                    wasted += DT
        if record and n % 50 == 1:
            series.append([round(t, 1), qlen["A"], qlen["B"],
                           ctrl.green if ctrl.stage == "GREEN" else "-", round(ctrl.t_sw, 2)])

        prev_stage, prev_green = ctrl.stage, ctrl.green
        ctrl.sync({"events": events})
        if ctrl.queue != held:
            raise AssertionError("controller queue %r != simulated %r at t=%.1f"
                                 % (ctrl.queue, held, t))
        if prev_stage == "GREEN" and ctrl.stage != "GREEN":
            if WARMUP <= green_start and t <= DURATION:
                greens[prev_green].append(t - green_start)
        if prev_stage != "GREEN" and ctrl.stage == "GREEN":
            green_start = t
            if measuring:
                n_greens += 1

    delays.sort()
    ped_waits.sort()
    hours = (DURATION - WARMUP) / 3600
    residual = sum(len(ln.queue) for ln in lanes.values())

    def mean(v):
        return sum(v) / len(v) if v else 0.0

    res = {
        "veh_count": len(delays),
        "veh_delay_mean": mean(delays),
        "veh_delay_p95": percentile(delays, 0.95),
        "veh_delay_max": delays[-1] if delays else 0.0,
        "stop_pct": 100.0 * stops / len(delays) if delays else 0.0,
        "queue_mean": queue_area / (DURATION - WARMUP),
        "queue_max": queue_max,
        "ped_count": len(ped_waits),
        "ped_wait_mean": mean(ped_waits),
        "ped_wait_max": ped_waits[-1] if ped_waits else 0.0,
        "greens_per_hour": n_greens / hours,
        "green_mean_A": mean(greens["A"]),
        "green_mean_B": mean(greens["B"]),
        "wasted_green_per_hour": wasted / hours,
        "residual": residual,
    }
    if record:
        res["series"] = series
    return res


def _init_worker(duration, warmup):
    # worker processes re-import this module, so pass the run length explicitly
    global DURATION, WARMUP
    DURATION, WARMUP = duration, warmup


def _job(args):
    tag, scn, seed, spec, record = args
    return tag, seed, spec, simulate(scn, seed, spec, record)


# ------------------------------------------------------------------ report --
METRICS = ["veh_delay_mean", "veh_delay_p95", "veh_delay_max", "stop_pct", "queue_mean",
           "queue_max", "ped_wait_mean", "ped_wait_max", "greens_per_hour",
           "green_mean_A", "green_mean_B", "wasted_green_per_hour", "residual", "veh_count"]


def aggregate(runs):
    out = {}
    for m in METRICS:
        vals = [r[m] for r in runs]
        mu = sum(vals) / len(vals)
        sd = (sum((v - mu) ** 2 for v in vals) / (len(vals) - 1)) ** 0.5 if len(vals) > 1 else 0.0
        out[m] = {"mean": mu, "std": sd}
    return out


def pct_change(new, old):
    return 100.0 * (new - old) / old if old else 0.0


# Text of summary.md ("zh") and summary_en.md ("en"). write_summary() %-formats
# every string with a dict of values, so a literal percent sign is written "%%".
SUMMARY_FILES = {"zh": "summary.md", "en": "summary_en.md"}
SUMMARY_TEXT = {
    "zh": {
        "title": "# 自適應號誌 vs 傳統固定秒數：模擬比較結果\n",
        "other": "[English version](summary_en.md)\n",
        "intro": "由 `compare/signal_compare.py` 自動產生。每個情境模擬 %(duration)d 秒（前 %(warmup)d 秒暖機不計），"
                 "共 %(nseeds)d 組亂數種子；表中數字為各種子的平均值。所有號誌看到的車流與行人完全相同。\n",
        "adaptive": "- **%(adaptive)s**：專案的 `pico/Final/controller.py`（未修改、預設參數，sha256 `%(sha)s…`）。"
                    "綠燈在 T_keep ≥ T_sw **且**紅燈時排隊的車都已通過時才結束（`CLEAR_QUEUE` = 1），最長仍為 T_KEEP_MAX。",
        "original": "- **%(original)s**：同一份程式但 `CLEAR_QUEUE` = 0，只依公式 T_sw 切換，也就是最初的版本。",
        "fixed": "- **%(fixed)s**：綠燈固定 %(base)g 秒（等於公式的 T_DEFAULT），黃燈 %(yellow)g 秒、全紅 %(allred)g 秒與自適應相同，"
                 "行人按鈕不影響秒數。",
        "figures": "\n圖表：[平均車輛延滯](fig1_vehicle_delay.png) · [車流量增加時](fig2_demand_sweep.png) · "
                   "[尖峰轉移排隊](fig3_peak_shift_queue.png) · [行人等待](fig4_ped_wait.png) · "
                   "[雙向繁忙排隊](fig5_heavy_queue.png)\n",
        "s1": "## 1. 車輛平均延滯（秒/輛）\n",
        "s1_head": "| 情境 | 車流 A/B（輛/分） | %(fixed)s | %(original)s | %(adaptive)s | 改良版相對固定 |",
        "s2": "## 2. 車輛細項（固定 / 原版 / 改良版）\n",
        "s2_head": "| 情境 | 95%% 延滯（秒） | 最長等待（秒） | 停車比例（%%） | 平均排隊（輛） | 單向最長排隊（輛） |",
        "s3": "## 3. 行人與號誌行為（固定 / 原版 / 改良版）\n",
        "s3_head": "| 情境 | 行人（人/分） | 行人平均等待（秒） | 行人最長等待（秒） | 每小時綠燈次數 | 改良版平均綠燈 A / B（秒） | 無效綠燈（秒/小時） |",
        "s4": "## 4. 與「事後調到最好」的固定秒數比較\n",
        "s4_intro": "對每個情境試遍 A、B 綠燈各 %(grid)s 秒的所有組合（%(ncombo)d 種），挑出平均延滯最低的一組。"
                    "這是知道車流後才調出來的理想固定時制，實際路口通常做不到；時變情境只能選一組固定秒數撐整個小時。\n",
        "s4_head": "| 情境 | 最佳固定 A / B（秒） | 最佳固定延滯 | 原版延滯 | 改良版延滯 | 改良版相對最佳固定 |",
        "s5": "## 5. 車流量增加時\n",
        "s5_intro": "A、B 兩向車流相同、行人 %(peds)g 人/分，逐步增加車流。延滯單位：秒/輛。\n",
        "s5_head": "| 車流 A/B（輛/分） | %(fixed)s | %(original)s | %(adaptive)s | 原版平均綠燈（秒） | 改良版平均綠燈（秒） |",
        "s6": "## 6. 為什麼用「放完排隊再切換」，而不是加長最短綠燈\n",
        "s6_intro": "原版在兩向車流都很大時，公式因為對向一直有很多車在等而把綠燈壓到最短的 %(tmin)g 秒；"
                    "每次換燈約浪費 %(lost)g 秒（起步 %(startup)g + 黃燈未用 %(unused)g + 全紅 %(allred)g），"
                    "路口每小時能放行的車變少，排隊越來越長，形成惡性循環。下表比較兩種修法（延滯，秒/輛）：\n",
        "s6_head": "| 情境 | %(original)s | %(min15)s | %(adaptive)s | %(fixed)s |",
        "model": "## 模型與指標說明\n",
        "notes": [
            "- 路口：4 個方向各 1 車道，A = 南北、B = 東西；每方向的車流為該相位車流的一半（同網頁模擬）。"
            "車輛以卜瓦松過程抵達，直行處理（不分轉向）。",
            "- 放行：綠燈且車道空出時直接通過不停車；排隊車輛在綠燈開始 %(startup)g 秒後起步，"
            "之後每 %(headway)g 秒放行一輛（飽和車流 1800 輛/小時/車道）；黃燈前 %(yuse)g 秒仍可通過。",
            "- 行人：隨機到 4 個行人穿越道之一；不是 WALK 就按按鈕並等待，WALK 時才過。",
            "- 控制器透過事件介面（arrive / depart / ped）取得精確的排隊數，每 0.1 秒以 `sync()` 送一次，"
            "並同時執行控制器的 10 Hz 更新。程式每一步都檢查控制器的排隊數與模擬一致。"
            "網頁模擬改送虛擬雷達與 ToF 感測資料，由控制器自行估算排隊；"
            "這裡比較的是偵測完全準確時的切換邏輯，不包含感測估算的誤差。",
            "- **平均延滯**：車輛抵達到通過停止線的時間（不停車通過為 0）。**停車比例**：在紅燈或黃燈前停下的車輛比例。",
            "- **平均排隊**：四個方向排隊車數總和的時間平均。**單向最長排隊**：A 或 B 相位排隊車數的最大值。",
            "- **無效綠燈**：綠燈這邊沒人排隊、%(gap)g 秒內沒有車通過，但對向有車在等的時間。",
            "- 模擬結束後停止產生車輛，直到所有車都通過為止，因此塞住的車也會計入延滯。",
        ],
        "repro": "\n重現：在專案根目錄執行 `python compare/signal_compare.py`；"
                 "圖表用 `uv run --with matplotlib python compare/plot_results.py`（或先 `pip install matplotlib`）。",
    },
    "en": {
        "title": "# Adaptive vs fixed-time signal: simulation results\n",
        "other": "[中文版](summary.md)\n",
        "intro": "Generated by `compare/signal_compare.py`. Each scenario is simulated for %(duration)d s "
                 "(the first %(warmup)d s are warm-up and not counted) with %(nseeds)d random seeds; "
                 "tables show the mean over the seeds. Every signal sees exactly the same cars and pedestrians.\n",
        "adaptive": "- **%(adaptive)s**: the project's `pico/Final/controller.py` (unmodified, default parameters, "
                    "sha256 `%(sha)s…`). Green ends once T_keep ≥ T_sw **and** every car that stopped at the red "
                    "light has crossed (`CLEAR_QUEUE` = 1), and never later than T_KEEP_MAX.",
        "original": "- **%(original)s**: the same code with `CLEAR_QUEUE` = 0, switching on the T_sw formula alone; "
                    "this is the first version.",
        "fixed": "- **%(fixed)s**: green always lasts %(base)g s (the formula's T_DEFAULT). The %(yellow)g s yellow "
                 "and %(allred)g s all-red match the adaptive controller, and pedestrian buttons do not change the timing.",
        "figures": "\nFigures: [mean vehicle delay](fig1_vehicle_delay.png) · [rising traffic](fig2_demand_sweep.png) · "
                   "[shifting-peak queues](fig3_peak_shift_queue.png) · [pedestrian wait](fig4_ped_wait.png) · "
                   "[heavy two-way queues](fig5_heavy_queue.png)\n",
        "s1": "## 1. Mean vehicle delay (s/veh)\n",
        "s1_head": "| Scenario | Traffic A/B (cars/min) | %(fixed)s | %(original)s | %(adaptive)s | Improved vs fixed |",
        "s2": "## 2. Vehicle details (fixed / original / improved)\n",
        "s2_head": "| Scenario | 95th percentile delay (s) | Longest wait (s) | Cars stopped (%%) | Mean queue (cars) "
                   "| Longest queue, one phase (cars) |",
        "s3": "## 3. Pedestrians and signal behaviour (fixed / original / improved)\n",
        "s3_head": "| Scenario | Pedestrians (/min) | Mean pedestrian wait (s) | Longest pedestrian wait (s) "
                   "| Greens per hour | Improved mean green A / B (s) | Wasted green (s/hour) |",
        "s4": "## 4. Against the best fixed plan in hindsight\n",
        "s4_intro": "For each scenario we tried every combination of %(grid)s s of green for A and B (%(ncombo)d plans) "
                    "and kept the one with the lowest mean delay. That is an ideal fixed plan, tuned after seeing the "
                    "traffic, which a real intersection usually cannot have. In the time-varying scenario one fixed "
                    "plan has to cover the whole hour.\n",
        "s4_head": "| Scenario | Best fixed A / B (s) | Best fixed delay | Original delay | Improved delay "
                   "| Improved vs best fixed |",
        "s5": "## 5. Rising traffic\n",
        "s5_intro": "Equal traffic on A and B and %(peds)g pedestrians/min, with traffic raised step by step. "
                    "Delay in s/veh.\n",
        "s5_head": "| Traffic A/B (cars/min) | %(fixed)s | %(original)s | %(adaptive)s | Original mean green (s) "
                   "| Improved mean green (s) |",
        "s6": "## 6. Why clear the queue instead of lengthening the minimum green\n",
        "s6_intro": "When both roads are busy, the original formula cuts green to the %(tmin)g s minimum, because many "
                    "cars are always waiting on the other road. Each switch loses about %(lost)g s (start-up "
                    "%(startup)g + unused yellow %(unused)g + all-red %(allred)g), so the intersection serves fewer "
                    "cars per hour, the queues grow and green gets shorter still: a vicious circle. The table compares "
                    "the two fixes (delay, s/veh):\n",
        "s6_head": "| Scenario | %(original)s | %(min15)s | %(adaptive)s | %(fixed)s |",
        "model": "## Model and metrics\n",
        "notes": [
            "- Intersection: 4 approaches with 1 lane each, A = north-south, B = east-west; each approach gets half "
            "of its phase's traffic (as in the web simulation). Cars arrive as Poisson processes and all go straight.",
            "- Discharge: a car crosses without stopping if its light is green and its lane is clear. Queued cars "
            "start %(startup)g s after green begins, then leave one every %(headway)g s (saturation flow "
            "1800 veh/h/lane); cars may still cross during the first %(yuse)g s of yellow.",
            "- Pedestrians: arrive at one of the 4 crosswalks at random; unless the signal shows WALK they press "
            "the button and wait, then cross on WALK.",
            "- The controller gets exact queue counts through its event interface (arrive / depart / ped), sent "
            "with `sync()` every 0.1 s, which also runs its 10 Hz update. Every step checks that the controller's "
            "queue count matches the simulation. The web simulation sends virtual radar and ToF readings instead "
            "and the controller estimates the queue from them; these results measure the switching logic with "
            "perfect detection and leave out sensor estimation error.",
            "- **Mean delay**: time from arrival to crossing the stop line (0 for a car that does not stop). "
            "**Cars stopped**: share of cars that stopped at a red or yellow light.",
            "- **Mean queue**: time average of the total queue over the four approaches. **Longest queue, one "
            "phase**: the largest queue of phase A or B.",
            "- **Wasted green**: time when the green side has no queue and no car has crossed for %(gap)g s, while "
            "cars wait on the other road.",
            "- After the simulated hour no new cars arrive, and the run continues until every car has crossed, so "
            "cars stuck in a queue still count toward delay.",
        ],
        "repro": "\nTo reproduce, run `python compare/signal_compare.py` from the project root, then draw the "
                 "figures with `uv run --with matplotlib python compare/plot_results.py` "
                 "(or `pip install matplotlib` first).",
    },
}


def write_summary(path, data, lang):
    meta = data["meta"]
    names = meta["names_en"] if lang == "en" else meta["names"]
    name = "name_en" if lang == "en" else "name"
    v = dict(names,
             duration=meta["duration"], warmup=meta["warmup"], nseeds=len(meta["seeds"]),
             sha=meta["controller_sha256"][:12], base=BASELINE_GREEN,
             yellow=DEFAULT_PARAMS["T_YELLOW"], allred=DEFAULT_PARAMS["T_ALL_RED"],
             grid="/".join("%g" % g for g in meta["grid"]), ncombo=len(meta["grid"]) ** 2,
             peds=DEMAND_PEDS, tmin=DEFAULT_PARAMS["T_KEEP_MIN"],
             lost=STARTUP + DEFAULT_PARAMS["T_YELLOW"] - YELLOW_USE + DEFAULT_PARAMS["T_ALL_RED"],
             startup=STARTUP, unused=DEFAULT_PARAMS["T_YELLOW"] - YELLOW_USE,
             headway=HEADWAY, yuse=YELLOW_USE, gap=WASTE_GAP)
    T = {k: [x % v for x in s] if isinstance(s, list) else s % v
         for k, s in SUMMARY_TEXT[lang].items()}
    L = []
    w = L.append

    def m(entry, key, metric):
        return entry[key][metric]["mean"]

    def trio(entry, metric, fmt):
        return " / ".join(fmt % m(entry, k, metric) for k in ("fixed", "original", "adaptive"))

    def green(entry, key):
        return (m(entry, key, "green_mean_A") + m(entry, key, "green_mean_B")) / 2

    w(T["title"])
    w(T["other"])
    w(T["intro"])
    w(T["adaptive"])
    w(T["original"])
    w(T["fixed"])
    w(T["figures"])

    w(T["s1"])
    w(T["s1_head"])
    w("|---|---|---|---|---|---|")
    for s in data["scenarios"]:
        f, o, a = (m(s, k, "veh_delay_mean") for k in ("fixed", "original", "adaptive"))
        w("| %s | %s | %.1f | %.1f | **%.1f** | %+.0f%% |"
          % (s[name], s["demand"], f, o, a, pct_change(a, f)))
    w("")

    w(T["s2"])
    w(T["s2_head"])
    w("|---|---|---|---|---|---|")
    for s in data["scenarios"]:
        w("| %s | %s | %s | %s | %s | %s |" % (
            s[name], trio(s, "veh_delay_p95", "%.0f"), trio(s, "veh_delay_max", "%.0f"),
            trio(s, "stop_pct", "%.0f"), trio(s, "queue_mean", "%.1f"),
            trio(s, "queue_max", "%.0f")))
    w("")

    w(T["s3"])
    w(T["s3_head"])
    w("|---|---|---|---|---|---|---|")
    for s in data["scenarios"]:
        w("| %s | %g | %s | %s | %s | %.1f / %.1f | %s |" % (
            s[name], s["peds"], trio(s, "ped_wait_mean", "%.1f"),
            trio(s, "ped_wait_max", "%.0f"), trio(s, "greens_per_hour", "%.0f"),
            m(s, "adaptive", "green_mean_A"), m(s, "adaptive", "green_mean_B"),
            trio(s, "wasted_green_per_hour", "%.0f")))
    w("")

    w(T["s4"])
    w(T["s4_intro"])
    w(T["s4_head"])
    w("|---|---|---|---|---|---|")
    for s in data["scenarios"]:
        b = s["best_fixed"]
        a = m(s, "adaptive", "veh_delay_mean")
        w("| %s | %g / %g | %.1f | %.1f | %.1f | %+.0f%% |" % (
            s[name], b["green_a"], b["green_b"], b["veh_delay_mean"],
            m(s, "original", "veh_delay_mean"), a, pct_change(a, b["veh_delay_mean"])))
    w("")

    w(T["s5"])
    w(T["s5_intro"])
    w(T["s5_head"])
    w("|---|---|---|---|---|---|")
    for d in data["demand_sweep"]:
        w("| %g/%g | %.1f | %.1f | **%.1f** | %.1f | %.1f |" % (
            d["rate"], d["rate"], m(d, "fixed", "veh_delay_mean"),
            m(d, "original", "veh_delay_mean"), m(d, "adaptive", "veh_delay_mean"),
            green(d, "original"), green(d, "adaptive")))
    w("")

    w(T["s6"])
    w(T["s6_intro"])
    w(T["s6_head"])
    w("|---|---|---|---|---|")
    for s in data["scenarios"]:
        w("| %s | %.1f | %.1f | **%.1f** | %.1f |" % (
            s[name], m(s, "original", "veh_delay_mean"), m(s, "min15", "veh_delay_mean"),
            m(s, "adaptive", "veh_delay_mean"), m(s, "fixed", "veh_delay_mean")))
    w("")

    w(T["model"])
    L.extend(T["notes"])
    w(T["repro"])
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(L) + "\n")


def main():
    global DURATION, WARMUP
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seeds", type=int, default=10, help="random seeds per scenario")
    ap.add_argument("--quick", action="store_true", help="2 seeds, 20 min, small grid")
    ap.add_argument("--out", default=os.path.join(HERE, "results"))
    args = ap.parse_args()

    grid = GRID
    if args.quick:
        args.seeds, DURATION, WARMUP = 2, 1200.0, 120.0
        grid = [10, 20, 30, 45]
    seeds = list(range(1, args.seeds + 1))
    fixed_specs = [(ga, gb) for ga in grid for gb in grid]
    if BASELINE not in fixed_specs:
        fixed_specs.append(BASELINE)
    recorded = (ADAPTIVE, ORIGINAL, BASELINE)

    jobs = []
    for scn in SCENARIOS:
        for seed in seeds:
            for spec in [ADAPTIVE, ORIGINAL, MIN15] + fixed_specs:
                jobs.append((scn["key"], scn, seed, spec, seed == 1 and spec in recorded))
    for rate in DEMAND_LEVELS:
        scn = {"segments": [(0, rate, rate)], "peds": DEMAND_PEDS}
        for seed in seeds:
            for spec in (ADAPTIVE, ORIGINAL, BASELINE):
                jobs.append(("demand_%g" % rate, scn, seed, spec, False))

    t0 = time.time()
    print("Running %d simulations..." % len(jobs))
    results = {}
    with Pool(initializer=_init_worker, initargs=(DURATION, WARMUP)) as pool:
        for i, (tag, seed, spec, res) in enumerate(pool.imap_unordered(_job, jobs, chunksize=4)):
            results[(tag, seed, spec)] = res
            if (i + 1) % 500 == 0:
                print("  %d / %d" % (i + 1, len(jobs)))
    print("Done in %.0f s" % (time.time() - t0))

    with open(os.path.join(CONTROLLER_DIR, "controller.py"), "rb") as fh:
        sha = hashlib.sha256(fh.read()).hexdigest()
    data = {
        "meta": {
            "duration": DURATION, "warmup": WARMUP, "seeds": seeds, "dt": DT,
            "headway": HEADWAY, "startup": STARTUP, "yellow_use": YELLOW_USE,
            "baseline_green": BASELINE_GREEN, "grid": grid, "names": NAMES,
            "names_en": NAMES_EN,
            "controller_params": DEFAULT_PARAMS, "controller_sha256": sha,
        },
        "scenarios": [],
        "demand_sweep": [],
    }

    def agg(tag, spec):
        return aggregate([results[(tag, s, spec)] for s in seeds])

    for scn in SCENARIOS:
        k, seg = scn["key"], scn["segments"]
        demand = " → ".join("%g/%g" % (s[1], s[2]) for s in seg)
        entry = {"key": k, "name": scn["name"], "name_en": scn["name_en"], "demand": demand,
                 "peds": scn["peds"], "segments": seg,
                 "fixed": agg(k, BASELINE), "original": agg(k, ORIGINAL),
                 "adaptive": agg(k, ADAPTIVE), "min15": agg(k, MIN15)}
        sweep = []
        for spec in fixed_specs:
            a = agg(k, spec)
            sweep.append({"green_a": spec[0], "green_b": spec[1],
                          "veh_delay_mean": a["veh_delay_mean"]["mean"],
                          "ped_wait_mean": a["ped_wait_mean"]["mean"]})
        entry["sweep"] = sweep
        entry["best_fixed"] = min(sweep, key=lambda r: r["veh_delay_mean"])
        entry["series"] = {"fixed": results[(k, 1, BASELINE)]["series"],
                           "original": results[(k, 1, ORIGINAL)]["series"],
                           "adaptive": results[(k, 1, ADAPTIVE)]["series"]}
        data["scenarios"].append(entry)
    for rate in DEMAND_LEVELS:
        tag = "demand_%g" % rate
        data["demand_sweep"].append({"rate": rate, "peds": DEMAND_PEDS,
                                     "fixed": agg(tag, BASELINE),
                                     "original": agg(tag, ORIGINAL),
                                     "adaptive": agg(tag, ADAPTIVE)})

    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, "results.json"), "w", encoding="utf-8") as fh:
        json.dump(data, fh, ensure_ascii=False, indent=1)
    for lang, fname in SUMMARY_FILES.items():
        write_summary(os.path.join(args.out, fname), data, lang)

    print("\nmean vehicle delay (s/veh)")
    print("%-10s %9s %9s %9s %9s %14s" % ("scenario", "fixed", "original", "adaptive", "min15",
                                          "best fixed"))
    for s in data["scenarios"]:
        b = s["best_fixed"]
        print("%-10s %9.1f %9.1f %9.1f %9.1f %6.1f (%g/%g)" % (
            s["key"], *(s[k]["veh_delay_mean"]["mean"]
                        for k in ("fixed", "original", "adaptive", "min15")),
            b["veh_delay_mean"], b["green_a"], b["green_b"]))
    print("\nWrote %s/results.json, %s" % (args.out, " and ".join(SUMMARY_FILES.values())))


if __name__ == "__main__":
    main()
