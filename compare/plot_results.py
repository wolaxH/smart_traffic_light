#!/usr/bin/env python3
"""Charts for compare/results/results.json (written by signal_compare.py).

Needs matplotlib, e.g.:
  uv run --with matplotlib python compare/plot_results.py
Writes fig1..fig4 PNGs next to results.json.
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

# Reference palette (dataviz skill), light mode; validated as a pair.
FIXED = "#257de0"     # categorical slot 1: fixed-time
ADAPT = "#f47230"     # categorical slot 2: adaptive
INK = "#191919"
INK2 = "#666666"
GRID = "#e7e7e7"
AXIS = "#c2c2c2"
SURFACE = "#ffffff"

logging.getLogger("matplotlib.font_manager").setLevel(logging.ERROR)
plt.rcParams.update({
    "font.family": ["Noto Sans CJK TC", "Microsoft JhengHei", "PingFang TC",
                    "Heiti TC", "Noto Sans CJK JP", "sans-serif"],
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

LBL_FIXED = "固定 20 秒"
LBL_ADAPT = "自適應（本專題）"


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


def legend(fig, handles, x):
    fig.legend(handles, [LBL_FIXED, LBL_ADAPT], loc="upper left",
               bbox_to_anchor=(x, 1 - 0.72 / fig.get_figheight()),
               ncol=2, frameon=False, fontsize=9.5)


def log_ticks(ax, axis, ticks):
    loc = FixedLocator(ticks)
    getattr(ax, axis + "axis").set_major_locator(loc)
    getattr(ax, axis + "axis").set_minor_locator(NullLocator())
    getattr(ax, "set_%sticklabels" % axis)([("%g" % t) for t in ticks])


def save(fig, name):
    path = os.path.join(RESULTS, name)
    fig.savefig(path, dpi=200)
    plt.close(fig)
    print("wrote", path)


# --------------------------------------------------------------- figure 1 --
def fig_delay(data):
    sc = data["scenarios"]
    n = len(sc)
    fig, ax = plt.subplots(figsize=(9, 5.2))
    fig.subplots_adjust(left=0.24, right=0.88, top=0.8, bottom=0.11)
    titles(fig, "平均車輛延滯：固定 20 秒 vs 自適應",
           "每輛車從抵達到通過停止線的平均時間（秒/輛，對數刻度）；%d 組亂數種子平均，越低越好"
           % len(data["meta"]["seeds"]))
    for i, s in enumerate(sc):
        y = n - 1 - i
        f = s["fixed"]["veh_delay_mean"]["mean"]
        a = s["adaptive"]["veh_delay_mean"]["mean"]
        ax.plot([f, a], [y, y], color=AXIS, lw=2, zorder=1, solid_capstyle="round")
        ax.plot(f, y, "o", ms=10, color=FIXED, mec=SURFACE, mew=2, zorder=3)
        ax.plot(a, y, "o", ms=10, color=ADAPT, mec=SURFACE, mew=2, zorder=3)
        lo, hi = (a, f) if a < f else (f, a)
        ax.text(lo / 1.13, y, "%.1f" % lo, ha="right", va="center", fontsize=9, color=INK)
        ax.text(hi * 1.13, y, "%.1f" % hi, ha="left", va="center", fontsize=9, color=INK)
        ch = 100 * (a - f) / f
        ax.text(1.02, y, "%+.0f%%" % ch, transform=ax.get_yaxis_transform(), ha="left",
                va="center", fontsize=10, fontweight="bold", color=INK)
    ax.text(1.02, n - 0.35, "自適應\n相對變化", transform=ax.get_yaxis_transform(),
            ha="left", va="bottom", fontsize=8.5, color=INK2)
    ax.set_yticks(range(n))
    ax.set_yticklabels(["%s\n%s 輛/分" % (s["name"], s["demand"]) for s in reversed(sc)],
                       fontsize=9)
    ax.set_xscale("log")
    ax.set_xlim(3, 1500)
    log_ticks(ax, "x", [5, 10, 20, 50, 100, 200, 500, 1000])
    ax.set_ylim(-0.6, n - 0.4)
    ax.set_xlabel("平均延滯（秒/輛）")
    style(ax, "x")
    ax.spines["left"].set_visible(False)
    h = [plt.Line2D([], [], marker="o", ls="", ms=9, color=c) for c in (FIXED, ADAPT)]
    legend(fig, h, 0.235)
    save(fig, "fig1_vehicle_delay.png")


# --------------------------------------------------------------- figure 2 --
def fig_demand(data):
    d = data["demand_sweep"]
    x = [r["rate"] for r in d]
    yf = [r["fixed"]["veh_delay_mean"]["mean"] for r in d]
    ya = [r["adaptive"]["veh_delay_mean"]["mean"] for r in d]
    ga = [(r["adaptive"]["green_mean_A"]["mean"] + r["adaptive"]["green_mean_B"]["mean"]) / 2
          for r in d]
    tmin = data["meta"]["controller_params"]["T_KEEP_MIN"]
    base = data["meta"]["baseline_green"]

    # first pair of measured levels where adaptive goes from better to worse;
    # the divider is drawn at the interpolated crossing, the label names the pair
    cross = None
    for i in range(1, len(x)):
        d0, d1 = ya[i - 1] - yf[i - 1], ya[i] - yf[i]
        if d0 < 0 <= d1:
            cross = x[i - 1] + (x[i] - x[i - 1]) * (-d0) / (d1 - d0)
            between = (x[i - 1], x[i])
            break

    fig, (ax, bx) = plt.subplots(2, 1, figsize=(9, 6.6), sharex=True,
                                 gridspec_kw={"height_ratios": [3, 1.6], "hspace": 0.12})
    fig.subplots_adjust(left=0.1, right=0.84, top=0.85, bottom=0.09)
    titles(fig, "車流量增加時：自適應在中低車流較好，兩向都很多時反而變差",
           "兩向車流相同、行人 %g 人/分；上：平均延滯（對數刻度），下：自適應的平均綠燈長度"
           % d[0]["peds"])
    ax.plot(x, yf, "-o", color=FIXED, lw=2, ms=5, mec=SURFACE, mew=1.5)
    ax.plot(x, ya, "-o", color=ADAPT, lw=2, ms=5, mec=SURFACE, mew=1.5)
    ax.text(x[-1] + 0.5, yf[-1], "%s\n%.0f 秒" % (LBL_FIXED, yf[-1]), va="center", fontsize=9)
    ax.text(x[-1] + 0.5, ya[-1], "%s\n%.0f 秒" % (LBL_ADAPT, ya[-1]), va="center", fontsize=9)
    ax.set_yscale("log")
    log_ticks(ax, "y", [5, 10, 20, 50, 100, 200, 500])
    ax.set_ylim(5, 600)
    ax.set_ylabel("平均延滯（秒/輛）")
    style(ax)
    if cross:
        for a_ in (ax, bx):
            a_.axvline(cross, color=INK2, lw=0.8)
        ax.text(cross - 0.3, 300, "自適應較好", ha="right", va="center", fontsize=9, color=INK2)
        ax.text(cross + 0.3, 300, "固定較好", ha="left", va="center", fontsize=9, color=INK2)
        ax.text(cross, 600, "交叉點在 %g～%g 輛/分 之間" % between, ha="center", va="bottom",
                fontsize=9, color=INK)

    bx.plot(x, ga, "-o", color=ADAPT, lw=2, ms=5, mec=SURFACE, mew=1.5)
    bx.hlines(base, x[0] - 1, x[-1], color=FIXED, lw=1.2)
    bx.hlines(tmin, x[0] - 1, x[-1], color=INK2, lw=0.8)
    bx.text(x[-1] + 0.5, base, "固定 %g 秒" % base, va="center", fontsize=9)
    bx.text(x[-1] + 0.5, tmin, "最短綠燈 %g 秒" % tmin, va="center", fontsize=9, color=INK2)
    bx.set_ylim(0, 25)
    bx.set_ylabel("平均綠燈（秒）")
    bx.set_xlabel("每個相位的車流（輛/分）")
    bx.set_xticks(x)
    bx.set_xlim(x[0] - 1, x[-1] + 1)
    style(bx)
    save(fig, "fig2_demand_sweep.png")


# --------------------------------------------------------------- figure 3 --
def rolling(vals, w):
    out, s = [], 0.0
    for i, v in enumerate(vals):
        s += v
        if i >= w:
            s -= vals[i - w]
        out.append(s / min(i + 1, w))
    return out


def fig_shift(data):
    s = next(x for x in data["scenarios"] if x["key"] == "shift")
    fig, axes = plt.subplots(2, 1, figsize=(9, 5.8), sharex=True, gridspec_kw={"hspace": 0.18})
    fig.subplots_adjust(left=0.1, right=0.97, top=0.8, bottom=0.1)
    titles(fig, "尖峰轉移情境：排隊車數隨時間變化",
           "前 20 分鐘 A 向多、中間平衡、最後 20 分鐘 B 向多；種子 1，排隊車數取 1 分鐘移動平均")
    bounds = [seg[0] / 60 for seg in s["segments"]] + [data["meta"]["duration"] / 60]
    labels = ["A 多（%g/%g）" % (g[1], g[2]) if g[1] > g[2] else
              "B 多（%g/%g）" % (g[1], g[2]) if g[2] > g[1] else
              "平衡（%g/%g）" % (g[1], g[2]) for g in s["segments"]]
    ymax = 0
    for idx, (ax, phase) in enumerate(zip(axes, ("A", "B"))):
        col = 1 if phase == "A" else 2
        for key, color in (("fixed", FIXED), ("adaptive", ADAPT)):
            ser = s["series"][key]
            t = [r[0] / 60 for r in ser]
            q = rolling([r[col] for r in ser], 12)
            ax.plot(t, q, color=color, lw=2)
            ymax = max(ymax, max(q))
        for b in bounds[1:-1]:
            ax.axvline(b, color=AXIS, lw=0.8)
        ax.set_ylabel("%s 向排隊（輛）" % phase)
        style(ax)
    for ax in axes:
        ax.set_ylim(0, ymax * 1.15)
    for i, lab in enumerate(labels):
        axes[0].text((bounds[i] + bounds[i + 1]) / 2, ymax * 1.15, lab, ha="center",
                     va="bottom", fontsize=9, color=INK2)
    axes[1].set_xlabel("時間（分鐘）")
    axes[1].set_xlim(0, None)
    h = [plt.Line2D([], [], color=c, lw=2) for c in (FIXED, ADAPT)]
    legend(fig, h, 0.09)
    save(fig, "fig3_peak_shift_queue.png")


# --------------------------------------------------------------- figure 4 --
def fig_peds(data):
    sc = data["scenarios"]
    fig, ax = plt.subplots(figsize=(9, 4.6))
    fig.subplots_adjust(left=0.08, right=0.98, top=0.78, bottom=0.17)
    titles(fig, "行人平均等待時間",
           "行人抵達路口到可以通行（WALK）的平均時間（秒）；%d 組亂數種子平均，越低越好"
           % len(data["meta"]["seeds"]))
    w = 0.38
    for i, s in enumerate(sc):
        for j, (key, color) in enumerate((("fixed", FIXED), ("adaptive", ADAPT))):
            v = s[key]["ped_wait_mean"]["mean"]
            x = i + (j - 0.5) * (w + 0.02)
            ax.bar(x, v, width=w, color=color, edgecolor=SURFACE, linewidth=0)
            ax.text(x, v + 0.15, "%.1f" % v, ha="center", va="bottom", fontsize=9, color=INK)
    ax.set_xticks(range(len(sc)))
    ax.set_xticklabels([s["name"].replace("（", "\n（") for s in sc], fontsize=9)
    ax.set_ylabel("平均等待（秒）")
    ax.set_ylim(0, max(s["fixed"]["ped_wait_mean"]["mean"] for s in sc) * 1.2)
    style(ax)
    h = [plt.Rectangle((0, 0), 1, 1, color=c) for c in (FIXED, ADAPT)]
    legend(fig, h, 0.07)
    save(fig, "fig4_ped_wait.png")


def main():
    path = os.path.join(RESULTS, "results.json")
    if not os.path.exists(path):
        sys.exit("results.json not found; run compare/signal_compare.py first")
    with open(path, encoding="utf-8") as fh:
        data = json.load(fh)
    fig_delay(data)
    fig_demand(data)
    fig_shift(data)
    fig_peds(data)


if __name__ == "__main__":
    main()
