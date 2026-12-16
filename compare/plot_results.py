#!/usr/bin/env python3
"""Charts for compare/results/results.json (written by signal_compare.py).

Needs matplotlib, e.g.:
  uv run --with matplotlib python compare/plot_results.py
Writes fig1..fig5 PNGs next to results.json.
"""

import json
import logging
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import FixedLocator, NullLocator  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS = os.path.join(HERE, "results")

# Reference palette (dataviz skill), light mode, categorical slots 1-3 in order;
# validated all-pairs. Slots 2 and 3 are below 3:1 on white, so every chart
# carries direct labels (and summary_en.md is the table view).
COLOR = {"fixed": "#257de0", "adaptive": "#f47230", "original": "#00b894"}
INK = "#191919"
INK2 = "#666666"
GRID = "#e7e7e7"
AXIS = "#c2c2c2"
SURFACE = "#ffffff"
NAME = {}   # filled from results.json meta (English names)

logging.getLogger("matplotlib.font_manager").setLevel(logging.ERROR)
plt.rcParams.update({
    "font.family": ["Noto Sans", "Segoe UI", "Helvetica Neue", "Arial", "DejaVu Sans",
                    "sans-serif"],
    "axes.unicode_minus": False,
    "figure.facecolor": SURFACE,
    "axes.facecolor": SURFACE,
    "savefig.facecolor": SURFACE,
    "font.size": 10,
    "text.color": INK,
    "axes.labelcolor": INK2,
    "xtick.color": INK2,
    "ytick.color": INK2,
    "axes.edgecolor": AXIS,
    "axes.linewidth": 0.8,
    "grid.color": GRID,
    "grid.linewidth": 0.8,
    "grid.linestyle": "-",
})


def style(ax, grid_axis="y"):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.grid(True, axis=grid_axis)
    ax.set_axisbelow(True)
    ax.tick_params(length=0)


def titles(fig, title, subtitle):
    h = fig.get_figheight()
    fig.text(0.02, 1 - 0.14 / h, title, fontsize=14, fontweight="bold", color=INK, va="top")
    fig.text(0.02, 1 - 0.47 / h, subtitle, fontsize=9.5, color=INK2, va="top")


def legend(fig, keys, x, kind="dot"):
    if kind == "dot":
        h = [plt.Line2D([], [], marker="o", ls="", ms=9, color=COLOR[k]) for k in keys]
    elif kind == "line":
        h = [plt.Line2D([], [], color=COLOR[k], lw=2) for k in keys]
    else:
        h = [plt.Rectangle((0, 0), 1, 1, color=COLOR[k]) for k in keys]
    fig.legend(h, [NAME[k] for k in keys], loc="upper left",
               bbox_to_anchor=(x, 1 - 0.72 / fig.get_figheight()),
               ncol=len(keys), frameon=False, fontsize=9.5)


def log_ticks(ax, axis, ticks):
    getattr(ax, axis + "axis").set_major_locator(FixedLocator(ticks))
    getattr(ax, axis + "axis").set_minor_locator(NullLocator())
    getattr(ax, "set_%sticklabels" % axis)([("%g" % t) for t in ticks])


def save(fig, name):
    path = os.path.join(RESULTS, name)
    fig.savefig(path, dpi=200)
    plt.close(fig)
    print("wrote", path)


def mean(entry, key, metric):
    return entry[key][metric]["mean"]


def rolling(vals, w):
    out, s = [], 0.0
    for i, v in enumerate(vals):
        s += v
        if i >= w:
            s -= vals[i - w]
        out.append(s / min(i + 1, w))
    return out


# --------------------------------------------------------------- figure 1 --
def fig_delay(data):
    sc = data["scenarios"]
    n = len(sc)
    fig, ax = plt.subplots(figsize=(9, 5.2))
    fig.subplots_adjust(left=0.24, right=0.88, top=0.8, bottom=0.11)
    titles(fig, "Mean vehicle delay: %s vs %s" % (NAME["fixed"], NAME["adaptive"]),
           "Average time from arrival to crossing the stop line (s/veh, log scale); "
           "mean of %d random seeds, lower is better" % len(data["meta"]["seeds"]))
    for i, s in enumerate(sc):
        y = n - 1 - i
        f = mean(s, "fixed", "veh_delay_mean")
        a = mean(s, "adaptive", "veh_delay_mean")
        ax.plot([f, a], [y, y], color=AXIS, lw=2, zorder=1, solid_capstyle="round")
        ax.plot(f, y, "o", ms=10, color=COLOR["fixed"], mec=SURFACE, mew=2, zorder=3)
        ax.plot(a, y, "o", ms=10, color=COLOR["adaptive"], mec=SURFACE, mew=2, zorder=3)
        lo, hi = (a, f) if a < f else (f, a)
        ax.text(lo / 1.13, y, "%.1f" % lo, ha="right", va="center", fontsize=9, color=INK)
        ax.text(hi * 1.13, y, "%.1f" % hi, ha="left", va="center", fontsize=9, color=INK)
        ax.text(1.02, y, "%+.0f%%" % (100 * (a - f) / f), transform=ax.get_yaxis_transform(),
                ha="left", va="center", fontsize=10, fontweight="bold", color=INK)
    ax.text(1.02, n - 0.35, "Improved\nvs fixed", transform=ax.get_yaxis_transform(),
            ha="left", va="bottom", fontsize=8.5, color=INK2)
    ax.set_yticks(range(n))
    ax.set_yticklabels(["%s\n%s cars/min" % (s["name_en"], s["demand"]) for s in reversed(sc)],
                       fontsize=9)
    ax.set_xscale("log")
    ax.set_xlim(3, 1500)
    log_ticks(ax, "x", [5, 10, 20, 50, 100, 200, 500, 1000])
    ax.set_ylim(-0.6, n - 0.4)
    ax.set_xlabel("Mean delay (s/veh)")
    style(ax, "x")
    ax.spines["left"].set_visible(False)
    legend(fig, ["fixed", "adaptive"], 0.235)
    save(fig, "fig1_vehicle_delay.png")


# --------------------------------------------------------------- figure 2 --
def last_same(x, y):
    """Highest demand up to which original and improved differ by under 2%."""
    last = x[0]
    for xi, o, a in zip(x, y["original"], y["adaptive"]):
        if abs(o - a) > 0.02 * a:
            break
        last = xi
    return last


def fig_demand(data):
    d = data["demand_sweep"]
    x = [r["rate"] for r in d]
    y = {k: [mean(r, k, "veh_delay_mean") for r in d] for k in ("fixed", "original", "adaptive")}
    g = {k: [(mean(r, k, "green_mean_A") + mean(r, k, "green_mean_B")) / 2 for r in d]
         for k in ("original", "adaptive")}
    tmin = data["meta"]["controller_params"]["T_KEEP_MIN"]
    tmax = data["meta"]["controller_params"]["T_KEEP_MAX"]
    base = data["meta"]["baseline_green"]

    always = all(a < f for a, f in zip(y["adaptive"], y["fixed"]))
    title = ("Rising traffic: the original collapses, the improved version beats fixed time "
             "at every level" if always
             else "Rising traffic: the original collapses, the improved version holds up")
    fig, (ax, bx) = plt.subplots(2, 1, figsize=(9, 6.8), sharex=True,
                                 gridspec_kw={"height_ratios": [3, 1.7], "hspace": 0.12})
    fig.subplots_adjust(left=0.1, right=0.82, top=0.85, bottom=0.09)
    titles(fig, title, "Equal traffic on both roads, %g pedestrians/min. Top: mean delay (log scale); "
           "bottom: mean green length.\nThe two adaptive versions overlap up to %g cars/min"
           % (d[0]["peds"], last_same(x, y)))
    for k in ("fixed", "original", "adaptive"):
        ax.plot(x, y[k], "-o", color=COLOR[k], lw=2, ms=5, mec=SURFACE, mew=1.5)
        ax.text(x[-1] + 0.5, y[k][-1], "%s\n%.0f s" % (NAME[k], y[k][-1]), va="center",
                fontsize=9)
    ax.set_yscale("log")
    log_ticks(ax, "y", [5, 10, 20, 50, 100, 200, 500, 1000])
    ax.set_ylim(5, max(max(v) for v in y.values()) * 1.4)
    ax.set_ylabel("Mean delay (s/veh)")
    style(ax)

    for k in ("original", "adaptive"):
        bx.plot(x, g[k], "-o", color=COLOR[k], lw=2, ms=5, mec=SURFACE, mew=1.5)
        bx.text(x[-1] + 0.5, g[k][-1], "%s %.0f s" % (NAME[k], g[k][-1]), va="center",
                fontsize=9)
    bx.hlines(base, x[0] - 1, x[-1], color=COLOR["fixed"], lw=1.2)
    bx.text(x[0] - 0.8, base + 0.8, "Fixed %g s" % base, va="bottom", fontsize=8.5)
    bx.hlines(tmin, x[0] - 1, x[-1], color=INK2, lw=0.8)
    bx.text(x[0] - 0.8, tmin - 0.8, "Minimum green %g s" % tmin, va="top", fontsize=8.5, color=INK2)
    bx.set_ylim(0, tmax + 3)
    bx.set_ylabel("Mean green (s)")
    bx.set_xlabel("Traffic per phase (cars/min)")
    bx.set_xticks(x)
    bx.set_xlim(x[0] - 1, x[-1] + 1)
    style(bx)
    save(fig, "fig2_demand_sweep.png")


# --------------------------------------------------------------- figure 3 --
def fig_shift(data):
    s = next(x for x in data["scenarios"] if x["key"] == "shift")
    keys = ("fixed", "adaptive")
    fig, axes = plt.subplots(2, 1, figsize=(9, 5.8), sharex=True, gridspec_kw={"hspace": 0.18})
    fig.subplots_adjust(left=0.1, right=0.97, top=0.8, bottom=0.1)
    titles(fig, "Shifting peak: queue length over time",
           "Heavy on A for the first 20 min, balanced in the middle, heavy on B for the last 20 min; "
           "seed 1, queue as a 1-minute moving average")
    bounds = [seg[0] / 60 for seg in s["segments"]] + [data["meta"]["duration"] / 60]
    labels = ["A heavy (%g/%g)" % (g[1], g[2]) if g[1] > g[2] else
              "B heavy (%g/%g)" % (g[1], g[2]) if g[2] > g[1] else
              "Balanced (%g/%g)" % (g[1], g[2]) for g in s["segments"]]
    ymax = 0
    for ax, phase in zip(axes, ("A", "B")):
        col = 1 if phase == "A" else 2
        for k in keys:
            ser = s["series"][k]
            q = rolling([r[col] for r in ser], 12)
            ax.plot([r[0] / 60 for r in ser], q, color=COLOR[k], lw=2)
            ymax = max(ymax, max(q))
        for b in bounds[1:-1]:
            ax.axvline(b, color=AXIS, lw=0.8)
        ax.set_ylabel("Queue on %s (cars)" % phase)
        style(ax)
    for ax in axes:
        ax.set_ylim(0, ymax * 1.15)
    for i, lab in enumerate(labels):
        axes[0].text((bounds[i] + bounds[i + 1]) / 2, ymax * 1.15, lab, ha="center",
                     va="bottom", fontsize=9, color=INK2)
    axes[1].set_xlabel("Time (min)")
    axes[1].set_xlim(0, None)
    legend(fig, keys, 0.09, "line")
    save(fig, "fig3_peak_shift_queue.png")


# --------------------------------------------------------------- figure 4 --
def fig_peds(data):
    sc = data["scenarios"]
    keys = ("fixed", "original", "adaptive")
    fig, ax = plt.subplots(figsize=(9, 4.8))
    fig.subplots_adjust(left=0.08, right=0.98, top=0.78, bottom=0.17)
    titles(fig, "Mean pedestrian wait",
           "Average time from reaching the crossing until WALK (s); mean of %d random seeds, "
           "lower is better" % len(data["meta"]["seeds"]))
    w = 0.26
    top = 0
    for i, s in enumerate(sc):
        for j, k in enumerate(keys):
            v = mean(s, k, "ped_wait_mean")
            top = max(top, v)
            x = i + (j - 1) * (w + 0.02)
            ax.bar(x, v, width=w, color=COLOR[k], linewidth=0)
            ax.text(x, v + 0.15, "%.1f" % v, ha="center", va="bottom", fontsize=8, color=INK)
    ax.set_xticks(range(len(sc)))
    ax.set_xticklabels([s["name_en"].replace(" (", "\n(") for s in sc], fontsize=9)
    ax.set_ylabel("Mean wait (s)")
    ax.set_ylim(0, top * 1.2)
    style(ax)
    legend(fig, keys, 0.07, "box")
    save(fig, "fig4_ped_wait.png")


# --------------------------------------------------------------- figure 5 --
def fig_heavy(data):
    s = next(x for x in data["scenarios"] if x["key"] == "heavy")
    keys = ("fixed", "original", "adaptive")
    end = data["meta"]["duration"] / 60
    fig, ax = plt.subplots(figsize=(9, 4.8))
    fig.subplots_adjust(left=0.1, right=0.97, top=0.76, bottom=0.12)
    titles(fig, "Heavy both ways (%s cars/min): the original's queue keeps growing" % s["demand"],
           "Total queue over all four approaches, seed 1, 1-minute moving average; no new cars "
           "after %g min, plotted until the queues clear" % end)
    for k in keys:
        ser = s["series"][k]
        ax.plot([r[0] / 60 for r in ser], rolling([r[1] + r[2] for r in ser], 12),
                color=COLOR[k], lw=2)
    ax.axvline(end, color=AXIS, lw=0.8)
    ax.text(end + 0.8, ax.get_ylim()[1] * 0.97, "Arrivals stop", va="top", fontsize=9,
            color=INK2)
    ax.set_xlabel("Time (min)")
    ax.set_ylabel("Cars queued")
    ax.set_xlim(0, None)
    ax.set_ylim(0, None)
    style(ax)
    legend(fig, keys, 0.09, "line")
    save(fig, "fig5_heavy_queue.png")


def main():
    path = os.path.join(RESULTS, "results.json")
    if not os.path.exists(path):
        sys.exit("results.json not found; run compare/signal_compare.py first")
    with open(path, encoding="utf-8") as fh:
        data = json.load(fh)
    NAME.update(data["meta"]["names_en"])
    fig_delay(data)
    fig_demand(data)
    fig_shift(data)
    fig_peds(data)
    fig_heavy(data)


if __name__ == "__main__":
    main()
