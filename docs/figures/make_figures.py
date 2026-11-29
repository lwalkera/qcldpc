#!/usr/bin/env python3
"""Figures for docs/architecture.md.

Every number below is a measurement quoted in README.md / architecture.md
(source noted per series). Zero-error points are drawn as hollow downward
triangles at the 95% upper bound 3/N. Each figure is written twice,
<name>-light.svg and <name>-dark.svg, for GitHub's <picture> theme switch.

    python3 docs/figures/make_figures.py      # writes docs/figures/*.svg
"""
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import FuncFormatter, LogLocator, NullFormatter  # noqa: E402

OUT = os.path.dirname(os.path.abspath(__file__))

# Validated categorical slots 1-4 (blue, orange, aqua, yellow), light and dark
# steps, plus chart chrome. Light aqua/yellow are below 3:1 on the surface, so
# every chart has a legend, distinct markers, and its numbers in a table in
# the document.
THEMES = {
    "light": dict(surface="#fcfcfb", ink="#0b0b0b", ink2="#52514e", muted="#898781", grid="#e1e0d9",
                  axis="#c3c2b7", s=["#2a78d6", "#eb6834", "#1baf7a", "#eda100"]),
    "dark": dict(surface="#1a1a19", ink="#f0efec", ink2="#c3c2b7", muted="#898781", grid="#2c2c2a",
                 axis="#383835", s=["#3987e5", "#d95926", "#199e70", "#c98500"]),
}
MARKERS = ["o", "s", "D", "^"]

plt.rcParams.update({
    "svg.fonttype": "none",  # keep text as text
    "svg.hashsalt": "qcldpc",  # deterministic element ids, so unchanged charts don't diff
    "font.family": "sans-serif",
    "font.sans-serif": ["system-ui", "Segoe UI", "Helvetica", "Arial", "DejaVu Sans"],
    "font.size": 11,
    "lines.linewidth": 2,
    "lines.solid_capstyle": "round",
    "lines.solid_joinstyle": "round",
})


def frame(t, title, xlabel, ylabel, w=7.2, h=4.2):
    fig, ax = plt.subplots(figsize=(w, h))
    fig.patch.set_facecolor(t["surface"])
    ax.set_facecolor(t["surface"])
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(t["axis"])
        ax.spines[side].set_linewidth(1)
    ax.tick_params(colors=t["muted"], labelcolor=t["ink2"], width=1)
    ax.grid(True, which="major", color=t["grid"], linewidth=1, linestyle="-")
    ax.set_axisbelow(True)
    ax.set_title(title, loc="left", color=t["ink"], fontsize=13, fontweight="semibold", pad=12)
    ax.set_xlabel(xlabel, color=t["ink2"])
    ax.set_ylabel(ylabel, color=t["ink2"])
    return fig, ax


def legend(ax, t, below=False, **kw):
    if below:  # outside the plot area, so it never covers data
        kw = dict(loc="upper center", bbox_to_anchor=(0.5, -0.17), ncol=2, **kw)
    return ax.legend(frameon=False, labelcolor=t["ink2"], fontsize=10, **kw)


def log_axis(ax, lo, hi):
    ax.set_yscale("log")
    ax.set_ylim(lo, hi)
    ax.yaxis.set_major_locator(LogLocator(base=10, numticks=12))
    ax.yaxis.set_minor_formatter(NullFormatter())
    ax.yaxis.set_major_formatter(FuncFormatter(lambda v, _: f"1e{int(round(__import__('math').log10(v)))}"
                                               if v < 1 else "1"))


PNG_DIR = None  # --png DIR: also write PNG previews there (for checking layout)


def save(fig, name, mode):
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, f"{name}-{mode}.svg"), facecolor=fig.get_facecolor(), metadata={"Date": None})
    if PNG_DIR:
        fig.savefig(os.path.join(PNG_DIR, f"{name}-{mode}.png"), facecolor=fig.get_facecolor(), dpi=100)
    plt.close(fig)


def series(ax, t, i, xs, ys, bounds, label):
    """Measured points joined by a line; zero-error bounds as hollow triangles."""
    c = t["s"][i]
    ax.plot(xs, ys, color=c, marker=MARKERS[i], markersize=8, markeredgecolor=t["surface"],
            markeredgewidth=2, label=label, zorder=3)
    if bounds:
        bx, by = zip(*bounds)
        ax.plot(bx, by, linestyle="none", marker="v", markersize=8, markerfacecolor="none",
                markeredgecolor=c, markeredgewidth=2, zorder=3)


# --------------------------------------------------------------------------
def fig_correctability(t, mode):
    fig, ax = frame(t, "Frame error rate vs raw bit error rate", "raw bit error rate (%)", "frame error rate",
                    h=5.0)
    log_axis(ax, 1e-8, 1)
    # Hard read, 4/8/6, max 30, chain fix. Current code: 0.75% 201/22 226,
    # 0.70% 1/300 000. Previous code (statistically equivalent): 0 in 1e6 at
    # 0.55/0.60/0.65%.
    series(ax, t, 0, [0.70, 0.75], [3.33e-6, 9.04e-3], [(0.55, 3e-6), (0.60, 3e-6), (0.65, 3e-6)],
           "hard read, 4/8/6 widths")
    # Hard read, 5/9/7 (default), current code: 0.75% 200/173 217, 0.70%
    # 1/1e6, 0 in 1e6 at 0.60/0.65%.
    series(ax, t, 1, [0.70, 0.75], [1e-6, 1.155e-3], [(0.60, 3e-6), (0.65, 3e-6)], "hard read, 5/9/7 widths (default)")
    # 3-bit soft read, 5/9/7, default thresholds 0.4 sigma and LUT 15,10,6,2,
    # max 30 (soft campaign): 1.94% 206/394, 1.88% 202/2 922, 1.83% 200/212 454,
    # 0 in 300 000 at 1.77% and 1.72%.
    series(ax, t, 2, [1.83, 1.88, 1.94], [9.41e-4, 6.91e-2, 0.523], [(1.72, 1e-5), (1.77, 1e-5)],
           "3-bit soft read, 5/9/7 (default settings)")
    # Parity-chain floor estimate without the post-processing (importance sampling).
    series(ax, t, 3, [0.40, 0.50, 0.60], [1.1e-7, 3.1e-7, 7.1e-7], None,
           "parity-chain floor, no chain fix (est.)")
    ax.plot([], [], linestyle="none", marker="v", markersize=8, markerfacecolor="none",
            markeredgecolor=t["muted"], markeredgewidth=2, label="0 errors: 95% upper bound")
    ax.set_xlim(0.35, 2.0)
    legend(ax, t, below=True)
    save(fig, "correctability", mode)


def fig_soft(t, mode):
    fig, ax = frame(t, "3-bit soft read: threshold spacing and LUT", "raw bit error rate (%)", "frame error rate",
                    h=4.8)
    log_axis(ax, 1e-6, 2)
    x = [1.83, 1.88, 1.94]
    # Soft campaign, 5/9/7, max 30, same frames for every configuration.
    series(ax, t, 1, [1.77, 1.83, 1.88, 1.94], [2.0e-5, 1.09e-2, 0.245, 0.853], [(1.72, 1e-5)],
           "0.5σ, 15,11,6,2 (previous default)")
    series(ax, t, 2, x, [8.80e-4, 7.31e-2, 0.535], None, "0.4σ, 15,9,5,2")
    series(ax, t, 3, x, [8.93e-4, 5.86e-2, 0.491], None, "0.35σ, 15,8,5,2")
    # The default is drawn last so it stays on top where the tuned curves coincide.
    series(ax, t, 0, x, [9.41e-4, 6.91e-2, 0.523], [(1.72, 1e-5), (1.77, 1e-5)], "0.4σ, 15,10,6,2 (default)")
    ax.plot([], [], linestyle="none", marker="v", markersize=8, markerfacecolor="none",
            markeredgecolor=t["muted"], markeredgewidth=2, label="0 errors in 300 000: 95% upper bound")
    ax.set_xlim(1.69, 1.97)
    legend(ax, t, below=True)
    save(fig, "soft_read", mode)


def fig_et(t, mode):
    fig, ax = frame(t, "Decoding cost per page by early-termination rule", "raw bit error rate (%)",
                    "average cost (iterations)")
    x = [0.05, 0.2, 0.4, 0.6, 0.7]
    data = [("sweep: 57 clean layers in a row (old default)", [2.38, 3.23, 4.34, 6.47, 8.74]),
            ("flags", [1.87, 2.66, 3.76, 5.87, 8.10]),
            ("flags + read-only check (default)", [1.74, 2.47, 3.54, 5.63, 7.88]),
            ("syndrome oracle (lower bound)", [1.38, 2.23, 3.34, 5.47, 7.74])]
    for i, (lab, y) in enumerate(data):
        series(ax, t, i, x, y, None, lab)
    ax.set_ylim(0, 9.5)
    legend(ax, t, loc="upper left")
    save(fig, "early_termination", mode)


def fig_throughput(t, mode):
    fig, ax = frame(t, "Iteration budget for 400 Mbit/s (Nh = 64)", "raw bit error rate (%)",
                    "iterations per page", h=4.6)
    x = [0.05, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.65, 0.7]
    y = [1.74, 1.95, 2.47, 2.96, 3.54, 4.34, 5.63, 6.49, 7.88]
    series(ax, t, 0, x, y, None, "4/8/6 widths, hard read")
    # 5/9/7 (default), current code, Windows confirmation campaign (cost_it).
    series(ax, t, 1, [0.6, 0.65, 0.7, 0.75], [5.24, 6.05, 7.24, 9.48], None, "5/9/7 widths (default), hard read")
    for mhz, b in [(150, 5.63), (180, 6.75), (200, 7.50)]:
        ax.axhline(b, color=t["muted"], linewidth=1, zorder=1)
        ax.text(0.06, b + 0.12, f"budget at {mhz} MHz: {b:.1f}", color=t["ink2"], fontsize=10)
    ax.set_ylim(0, 10)
    ax.set_xlim(0, 0.78)
    legend(ax, t, below=True)
    save(fig, "throughput_budget", mode)


def fig_maxiter(t, mode):
    fig, ax = frame(t, "Iteration limit vs failures at RBER 0.7%", "maximum iterations",
                    "frames with data errors per million", w=6.4, h=3.8)
    xs = ["20", "30 (default)", "40", "60"]
    ys = [21, 4, 3, 2]
    bars = ax.bar(xs, ys, width=0.45, color=t["s"][0], zorder=3)
    for b, v in zip(bars, ys):
        ax.text(b.get_x() + b.get_width() / 2, v + 0.5, str(v), ha="center", va="bottom", color=t["ink"],
                fontsize=11)
    ax.set_ylim(0, 25)
    ax.grid(False, axis="x")
    save(fig, "max_iterations", mode)


def fig_chains(t, mode):
    fig, ax = frame(t, "Planted parity chains at RBER 0.6%", "chain length k", "P(fail | k)", h=4.8)
    log_axis(ax, 1e-5, 2)
    k = [3, 4, 5, 6, 7, 8]
    series(ax, t, 1, k, [5e-5, 2.63e-2, 1, 1, 1, 1], None, "plain min-sum")
    series(ax, t, 0, [5, 7], [5e-5, 1e-4], [(3, 1.5e-4), (4, 1.5e-4), (6, 1.5e-4), (8, 1.5e-4)],
           "with chain fix (default)")
    ax.plot([], [], linestyle="none", marker="v", markersize=8, markerfacecolor="none",
            markeredgecolor=t["muted"], markeredgewidth=2, label="0 failures in 20 000: 95% upper bound")
    legend(ax, t, below=True)
    save(fig, "parity_chains", mode)


def fig_tsearch(t, mode):
    fig, ax = frame(t, "Trapping-set search: clusters the decoder cannot clear", "cluster size a (bits)",
                    "fraction of planted clusters failing", h=5.0)
    log_axis(ax, 1e-4, 2)
    a = [5, 6, 7, 8, 9, 10]
    series(ax, t, 1, a, [56 / 574, 56 / 574, 59 / 574, 87 / 574, 473 / 574, 573 / 574], None,
           "previous code, no chain fix")
    series(ax, t, 0, [7, 8, 9, 10], [1 / 1148, 3 / 1148, 124 / 1148, 781 / 1148], [(5, 3 / 1148), (6, 3 / 1148)],
           "previous code, chain fix")
    series(ax, t, 2, [8, 9, 10], [3 / 4592, 17 / 4592, 2581 / 4592],
           [(5, 3 / 4592), (6, 3 / 4592), (7, 3 / 4592)], "current code (distinct shifts), chain fix")
    ax.plot([], [], linestyle="none", marker="v", markersize=8, markerfacecolor="none",
            markeredgecolor=t["muted"], markeredgewidth=2, label="0 failures: 95% upper bound")
    legend(ax, t, below=True)
    save(fig, "trapping_sets", mode)


def fig_bram(t, mode):
    fig, ax = frame(t, "Decoder block RAM by memory (Nh = 64, hard read)", "RAMB36 (7-series)", "", w=7.2, h=4.0)
    mem = ["APP", "C2V signs", "Q FIFO", "C2V records", "input FIFO (page)", "output FIFO (page)", "schedule ROM"]
    w597 = [40, 18, 9, 8, 5, 5, 2.5]
    w486 = [37.5, 18, 8, 7, 5, 5, 2.5]
    ypos = list(range(len(mem)))[::-1]
    hgt = 0.34
    ax.barh([y + hgt / 2 + 0.02 for y in ypos], w597, height=hgt, color=t["s"][0], label="5/9/7 widths (default): 87.5",
            zorder=3)
    ax.barh([y - hgt / 2 - 0.02 for y in ypos], w486, height=hgt, color=t["s"][1], label="4/8/6 widths: 83",
            zorder=3)
    for y, v in zip(ypos, w597):
        ax.text(v + 0.5, y + hgt / 2 + 0.02, f"{v:g}", va="center", color=t["ink2"], fontsize=9)
    ax.set_yticks(ypos)
    ax.set_yticklabels(mem)
    ax.grid(False, axis="y")
    ax.set_xlim(0, 46)
    legend(ax, t, loc="lower right")
    save(fig, "block_ram", mode)


if __name__ == "__main__":
    import sys
    if "--png" in sys.argv:
        PNG_DIR = sys.argv[sys.argv.index("--png") + 1]
        os.makedirs(PNG_DIR, exist_ok=True)
    for mode, t in THEMES.items():
        for f in (fig_correctability, fig_soft, fig_et, fig_throughput, fig_maxiter, fig_chains, fig_tsearch, fig_bram):
            f(t, mode)
    print("wrote", sorted(n for n in os.listdir(OUT) if n.endswith(".svg")))
