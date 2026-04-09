#!/usr/bin/env python3
"""
TCP Variant Comparison Plotter — NS-3 Results
Compares: NewReno vs TCPW-Agile vs TCPW-Kalman
"""

import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
from matplotlib.ticker import MaxNLocator
import warnings
warnings.filterwarnings("ignore")

# ── Style ─────────────────────────────────────────────────────────────────────
plt.rcParams.update({
    "font.family":        "DejaVu Sans",
    "font.size":          10,
    "axes.titlesize":     11,
    "axes.titleweight":   "bold",
    "axes.labelsize":     10,
    "axes.spines.top":    False,
    "axes.spines.right":  False,
    "axes.grid":          True,
    "grid.linestyle":     "--",
    "grid.linewidth":     0.4,
    "grid.alpha":         0.5,
    "legend.fontsize":    9,
    "legend.framealpha":  0.85,
    "legend.edgecolor":   "#cccccc",
    "xtick.labelsize":    9,
    "ytick.labelsize":    9,
    "figure.dpi":         150,
    "savefig.dpi":        180,
    "savefig.bbox":       "tight",
    "savefig.facecolor":  "white",
})

# ── Palette ───────────────────────────────────────────────────────────────────
PALETTE = {
    "Reno":   {"color": "#E07B39", "ls": "-",  "lw": 1.2, "alpha": 0.9},
    "Agile":  {"color": "#D62839", "ls": "-",  "lw": 1.2, "alpha": 0.9},
    "Kalman": {"color": "#1A1A2E", "ls": "-",  "lw": 1.2, "alpha": 0.9},
}
LABELS   = {"Reno": "TCP NewReno", "Agile": "TCPW-Agile", "Kalman": "TCPW-Kalman"}
PREFIXES = {"Reno": "Reno",        "Agile": "Agile",       "Kalman": "Kalman"}

# ── Per-variant data directories ──────────────────────────────────────────────
DATA_DIRS = {
    "Reno":   "reno_files",
    "Agile":  "agile_files",
    "Kalman": "kalman_files",
}

MSS = 1448   # bytes per segment

# ── Loaders ───────────────────────────────────────────────────────────────────
def load(prefix, metric):
    data_dir = DATA_DIRS[prefix]
    fname = os.path.join(data_dir, f"{PREFIXES[prefix]}-{metric}.data")
    if not os.path.exists(fname):
        print(f"    [WARN] File not found: {fname}")
        return None, None
    rows = []
    with open(fname) as f:
        for line in f:
            p = line.strip().split()
            if len(p) == 2:
                try:
                    rows.append((float(p[0]), float(p[1])))
                except ValueError:
                    pass
    if not rows:
        return None, None
    arr = np.array(rows)
    return arr[:, 0], arr[:, 1]


def throughput_series(prefix, duration=200.0, bin_size=2.0):
    t, rx = load(prefix, "next-rx")
    if t is None:
        return None, None
    edges   = np.arange(0, duration + bin_size, bin_size)
    centers = (edges[:-1] + edges[1:]) / 2
    tput    = np.zeros(len(centers))
    for i, (lo, hi) in enumerate(zip(edges[:-1], edges[1:])):
        mask = (t >= lo) & (t < hi)
        if mask.sum() >= 2:
            tput[i] = (rx[mask][-1] - rx[mask][0]) * 8 / 1e6 / bin_size
    return centers, tput


def scalar_stats(prefix, metric, to_pkts=False):
    t, v = load(prefix, metric)
    if v is None:
        return None, None
    if to_pkts:
        v = v / MSS
    return float(np.mean(v)), float(np.var(v, ddof=1))


def final_throughput(prefix, duration=200.0):
    t, rx = load(prefix, "next-rx")
    if rx is None:
        return None
    return (rx[-1] - rx[0]) * 8 / 1e6 / duration

# ── Axes helpers ──────────────────────────────────────────────────────────────
def tidy(ax, xlabel="Time (s)", ylabel="", title=""):
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    ax.set_title(title, pad=8)
    ax.xaxis.set_major_locator(MaxNLocator(8, integer=True))


def plot_line(ax, keys, metric, ylabel, title,
              to_pkts=False, smooth=0, ymin=None):
    any_plotted = False
    for k in keys:
        t, v = load(k, metric)
        if t is None:
            continue
        if to_pkts:
            v = v / MSS
        if smooth > 1:
            kernel = np.ones(smooth) / smooth
            v = np.convolve(v, kernel, mode="same")
        s = PALETTE[k]
        ax.plot(t, v, color=s["color"], ls=s["ls"],
                lw=s["lw"], alpha=s["alpha"], label=LABELS[k])
        any_plotted = True
    if ymin is not None:
        ax.set_ylim(bottom=ymin)
    tidy(ax, ylabel=ylabel, title=title)
    if any_plotted:
        ax.legend()


def plot_tput(ax, keys, title, smooth=5):
    for k in keys:
        t, v = throughput_series(k)
        if t is None:
            continue
        if smooth > 1:
            kernel = np.ones(smooth) / smooth
            v = np.convolve(v, kernel, mode="same")
        s = PALETTE[k]
        ax.plot(t, v, color=s["color"], ls=s["ls"],
                lw=s["lw"], alpha=s["alpha"], label=LABELS[k])
    ax.set_ylim(bottom=0)
    tidy(ax, ylabel="Throughput (Mbps)", title=title)
    ax.legend()

# ── Figure builder ────────────────────────────────────────────────────────────
def make_comparison(keys, tag, suptitle):
    print(f"  Plotting: {suptitle}")
    fig = plt.figure(figsize=(15, 11))
    fig.suptitle(suptitle, fontsize=13, fontweight="bold", y=1.01)

    gs = gridspec.GridSpec(3, 2, figure=fig, hspace=0.55, wspace=0.35)

    plot_line(fig.add_subplot(gs[0, 0]), keys,
              "cwnd",     "cwnd (packets)",    "Congestion Window",
              to_pkts=True, smooth=3, ymin=0)

    plot_line(fig.add_subplot(gs[0, 1]), keys,
              "ssth",     "ssth (packets)",    "Slow-Start Threshold",
              to_pkts=True, smooth=3, ymin=0)

    plot_tput(fig.add_subplot(gs[1, 0]), keys,
              "Throughput over Time", smooth=7)

    plot_line(fig.add_subplot(gs[1, 1]), keys,
              "rtt",      "RTT (s)",           "Round-Trip Time",
              smooth=5, ymin=0)

    plot_line(fig.add_subplot(gs[2, 0]), keys,
              "rto",      "RTO (s)",           "Retransmission Timeout",
              smooth=3, ymin=0)

    plot_line(fig.add_subplot(gs[2, 1]), keys,
              "inflight", "Packets in flight", "Bytes in Flight",
              to_pkts=True, smooth=3, ymin=0)

    out = f"comparison_{tag}.png"
    fig.savefig(out)
    plt.close(fig)
    print(f"    Saved → {out}")


# ── Summary bar charts ────────────────────────────────────────────────────────
def make_summary():
    print("  Plotting: Summary bar charts")
    all_keys = ["Reno", "Agile", "Kalman"]
    colors   = [PALETTE[k]["color"] for k in all_keys]
    xlabels  = [LABELS[k] for k in all_keys]

    tput  = [final_throughput(k) or 0 for k in all_keys]
    rtt_m = [(scalar_stats(k, "rtt")[0] or 0) * 1000 for k in all_keys]
    rtt_v = [scalar_stats(k, "rtt")[1] or 0 for k in all_keys]
    cw_m  = [scalar_stats(k, "cwnd", to_pkts=True)[0] or 0 for k in all_keys]

    fig, axes = plt.subplots(1, 4, figsize=(16, 5))
    fig.suptitle("Summary Comparison — NS-3 Simulation Results",
                 fontsize=13, fontweight="bold")

    datasets = [
        (tput,  "Throughput (Mbps)",       "Throughput"),
        (rtt_m, "Avg RTT (ms)",            "Average RTT"),
        (rtt_v, "RTT Variance (s\u00b2)",  "RTT Variance"),
        (cw_m,  "Avg cwnd (packets)",      "Average Congestion Window"),
    ]

    for ax, (vals, ylabel, title) in zip(axes, datasets):
        bars = ax.bar(xlabels, vals, color=colors,
                      edgecolor="white", linewidth=0.8, width=0.55)
        for bar, val in zip(bars, vals):
            ax.text(bar.get_x() + bar.get_width() / 2,
                    bar.get_height() * 1.02,
                    f"{val:.3f}" if val < 1 else f"{val:.2f}",
                    ha="center", va="bottom", fontsize=8.5, fontweight="bold")
        ax.set_title(title, pad=8)
        ax.set_ylabel(ylabel)
        ax.set_ylim(bottom=0, top=max(vals) * 1.2 if max(vals) > 0 else 1)
        ax.tick_params(axis="x", labelsize=9)
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)
        ax.grid(axis="y", linestyle="--", linewidth=0.4, alpha=0.5)

    ax_var  = axes[2]
    y_agile  = rtt_v[1]
    y_kalman = rtt_v[2]
    if y_agile > 0 and y_kalman > 0:
        reduction = (1 - y_kalman / y_agile) * 100
        ax_var.annotate(
            f"-{reduction:.0f}%",
            xy=(2, y_kalman),
            xytext=(1, (y_agile + y_kalman) / 2),
            fontsize=9, color="#1A1A2E", fontweight="bold",
            arrowprops=dict(arrowstyle="->", color="#1A1A2E", lw=1.2)
        )

    plt.tight_layout()
    out = "summary_bar_charts.png"
    fig.savefig(out)
    plt.close(fig)
    print(f"    Saved → {out}")


# ── RTT detail ────────────────────────────────────────────────────────────────
def make_rtt_detail():
    print("  Plotting: RTT detail comparison")
    fig, axes = plt.subplots(1, 2, figsize=(14, 5))
    fig.suptitle("RTT Analysis — Agile vs Kalman",
                 fontsize=13, fontweight="bold")

    ax = axes[0]
    for k in ["Agile", "Kalman"]:
        t, v = load(k, "rtt")
        if t is None:
            continue
        s = PALETTE[k]
        kernel   = np.ones(9) / 9
        v_smooth = np.convolve(v * 1000, kernel, mode="same")
        ax.plot(t, v_smooth, color=s["color"], lw=1.3,
                alpha=0.9, label=LABELS[k])
    tidy(ax, ylabel="RTT (ms)", title="RTT over Time (smoothed)")
    ax.legend()
    ax.set_ylim(bottom=0)

    ax = axes[1]
    for k in ["Agile", "Kalman"]:
        t, v = load(k, "rtt")
        if v is None:
            continue
        s = PALETTE[k]
        ax.hist(v * 1000, bins=60, density=True,
                color=s["color"], alpha=0.55, label=LABELS[k])
        ax.axvline(np.mean(v) * 1000, color=s["color"],
                   ls="--", lw=1.5, alpha=0.9)
    ax.set_xlabel("RTT (ms)")
    ax.set_ylabel("Density")
    ax.set_title("RTT Distribution")
    ax.legend()
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.grid(linestyle="--", linewidth=0.4, alpha=0.5)

    plt.tight_layout()
    out = "rtt_detail.png"
    fig.savefig(out)
    plt.close(fig)
    print(f"    Saved → {out}")


# ── Main ──────────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    print("\n=== TCP Variant Comparison Plotter ===\n")

    # Verify all data directories exist before starting
    for variant, path in DATA_DIRS.items():
        if not os.path.isdir(path):
            print(f"[ERROR] Directory not found for {variant}: '{path}'")
            print("        Run this script from ~/ns3/ns-allinone-3.45/ns-3.45/")
            raise SystemExit(1)

    make_comparison(["Reno", "Agile"],          "reno_vs_agile",
                    "TCP NewReno vs TCPW-Agile — NS-3 Simulation")
    make_comparison(["Agile", "Kalman"],         "agile_vs_kalman",
                    "TCPW-Agile vs TCPW-Kalman — NS-3 Simulation")
    make_comparison(["Reno", "Agile", "Kalman"], "all_three",
                    "TCP NewReno vs TCPW-Agile vs TCPW-Kalman — NS-3 Simulation")
    make_summary()
    make_rtt_detail()

    print("\n=== Done. Files generated: ===")
    for f in ["comparison_reno_vs_agile.png",
              "comparison_agile_vs_kalman.png",
              "comparison_all_three.png",
              "summary_bar_charts.png",
              "rtt_detail.png"]:
        status = "OK" if os.path.exists(f) else "MISSING"
        print(f"  {status:6s}  {f}")
    print()