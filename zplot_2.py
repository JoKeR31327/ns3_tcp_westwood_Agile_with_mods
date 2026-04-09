#!/usr/bin/env python3
"""
TCP Westwood Agile vs WestwoodPlus vs NewReno vs Kalman — Comparison Plotter

Usage examples:
    python3 tcp_compare.py --agile-vs-plus
    python3 tcp_compare.py --agile-vs-kalman
    python3 tcp_compare.py --all
    python3 tcp_compare.py --all-with-kalman
    python3 tcp_compare.py --all-four
"""

import os
import argparse
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
from matplotlib.ticker import MaxNLocator

# ─── Colour palette ───────────────────────────────────────────────────────────
COLORS = {
    "agile":  "#e63946",   # red
    "plus":   "#2a9d8f",   # teal
    "reno":   "#f4a261",   # amber
    "kalman": "#000000",   # black
}

LABELS = {
    "agile":  "TCPW-Agile",
    "plus":   "TCPW+",
    "reno":   "NewReno",
    "kalman": "TCPW-Kalman",
}

PREFIXES = {
    "agile":  "WestAgile",
    "plus":   "WestWood",
    "reno":   "NewReno",
    "kalman": "WestAgileKalman",
}

# ─── Data loading ─────────────────────────────────────────────────────────────

def load(prefix, metric):
    fname = f"{prefix}-{metric}.data"
    if not os.path.exists(fname):
        print(f"  [warn] {fname} not found — skipping.")
        return None, None

    times, values = [], []
    with open(fname) as f:
        for line in f:
            parts = line.strip().split()
            if len(parts) == 2:
                try:
                    times.append(float(parts[0]))
                    values.append(float(parts[1]))
                except ValueError:
                    pass

    if not times:
        return None, None

    return np.array(times), np.array(values)


def throughput(prefix, duration=200.0, bin_size=1.0):
    times, rxseq = load(prefix, "next-rx")
    if times is None:
        return None, None

    bins = np.arange(0, duration + bin_size, bin_size)
    tput, centers = [], []

    for i in range(len(bins) - 1):
        mask = (times >= bins[i]) & (times < bins[i + 1])
        if mask.sum() >= 2:
            delta = rxseq[mask][-1] - rxseq[mask][0]
            tput.append((delta * 8) / 1e6 / bin_size)
        else:
            tput.append(0.0)
        centers.append((bins[i] + bins[i + 1]) / 2)

    return np.array(centers), np.array(tput)


def bytes_to_pkts(values, mtu=1448):
    return values / mtu


# ─── Plot helpers ─────────────────────────────────────────────────────────────

def style_ax(ax, xlabel="Time (s)", ylabel="", title=""):
    ax.set_xlabel(xlabel, fontsize=9)
    ax.set_ylabel(ylabel, fontsize=9)
    ax.set_title(title, fontsize=10, fontweight="bold", pad=6)

    ax.tick_params(labelsize=8)
    ax.grid(True, linestyle="--", linewidth=0.4, alpha=0.5)

    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)

    ax.xaxis.set_major_locator(MaxNLocator(10))


def plot_metric(ax, keys, metric, ylabel, title, to_pkts=False):
    plotted = False

    for key in keys:
        t, v = load(PREFIXES[key], metric)
        if t is None:
            continue

        if to_pkts:
            v = bytes_to_pkts(v)

        ax.plot(t, v, label=LABELS[key], color=COLORS[key], linewidth=1.0)
        plotted = True

    style_ax(ax, ylabel=ylabel, title=title)

    if plotted:
        ax.legend(fontsize=8)

    return plotted


def plot_throughput(ax, keys, title):
    for key in keys:
        t, v = throughput(PREFIXES[key])
        if t is None:
            continue

        ax.plot(t, v, label=LABELS[key], color=COLORS[key], linewidth=1.0)

    style_ax(ax, ylabel="Throughput (Mbps)", title=title)
    ax.legend(fontsize=8)


# ─── Summary stats ────────────────────────────────────────────────────────────

def summary_stats(keys):
    print("\n" + "=" * 60)
    print(f"{'Metric':<22}", end="")
    for k in keys:
        print(f"{LABELS[k]:>14}", end="")
    print("\n" + "-" * 60)

    metrics = [
        ("cwnd", "AvgCwnd (pkts)", True),
        ("ssth", "AvgSsThresh (pkts)", True),
        ("rtt",  "AvgRTT (ms)", False),
        ("rto",  "AvgRTO (ms)", False),
    ]

    for metric, label, to_pkts in metrics:
        print(f"{label:<22}", end="")
        for k in keys:
            t, v = load(PREFIXES[k], metric)
            if v is None:
                print(f"{'N/A':>14}", end="")
                continue

            if to_pkts:
                v = bytes_to_pkts(v)

            if metric in ("rtt", "rto"):
                v = v * 1000

            print(f"{np.mean(v):>14.2f}", end="")
        print()

    print(f"{'AvgThroughput (Mbps)':<22}", end="")
    for k in keys:
        t, v = throughput(PREFIXES[k])
        if v is None:
            print(f"{'N/A':>14}", end="")
        else:
            print(f"{np.mean(v):>14.2f}", end="")
    print("\n" + "=" * 60 + "\n")


# ─── Comparison ───────────────────────────────────────────────────────────────

def compare(keys, tag):
    label = " vs ".join(LABELS[k] for k in keys)

    print(f"\n{'─'*50}")
    print(f"  Comparing: {label}")
    print(f"{'─'*50}")

    fig = plt.figure(figsize=(14, 10))
    fig.suptitle(
        f"{label}\n100 Mbps · 100 ms RTT · 0.1% loss · 200 s",
        fontsize=12, fontweight="bold"
    )

    gs = gridspec.GridSpec(3, 2, figure=fig)

    plot_metric(fig.add_subplot(gs[0, 0]), keys, "cwnd", "cwnd (pkts)", "Congestion Window", True)
    plot_metric(fig.add_subplot(gs[0, 1]), keys, "ssth", "ssth (pkts)", "Slow Start Threshold", True)
    plot_throughput(fig.add_subplot(gs[1, 0]), keys, "Throughput")
    plot_metric(fig.add_subplot(gs[1, 1]), keys, "rtt", "RTT (s)", "RTT")
    plot_metric(fig.add_subplot(gs[2, 0]), keys, "rto", "RTO (s)", "RTO")
    plot_metric(fig.add_subplot(gs[2, 1]), keys, "inflight", "Packets", "In Flight", True)

    out = f"comparison_{tag}.png"
    fig.savefig(out, dpi=150, bbox_inches="tight")
    plt.close(fig)

    print(f"  Saved → {out}")
    summary_stats(keys)


# ─── Main ─────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser()

    # basic
    parser.add_argument("--agile-vs-plus", action="store_true")
    parser.add_argument("--plus-vs-reno", action="store_true")
    parser.add_argument("--agile-vs-reno", action="store_true")

    # kalman
    parser.add_argument("--agile-vs-kalman", action="store_true")
    parser.add_argument("--plus-vs-kalman", action="store_true")
    parser.add_argument("--reno-vs-kalman", action="store_true")

    # modes
    parser.add_argument("--all", action="store_true")
    parser.add_argument("--all-with-kalman", action="store_true")
    parser.add_argument("--all-four", action="store_true")

    args = parser.parse_args()

    run_basic = args.all or not any([
        args.agile_vs_plus,
        args.plus_vs_reno,
        args.agile_vs_reno,
        args.agile_vs_kalman,
        args.plus_vs_kalman,
        args.reno_vs_kalman,
        args.all_with_kalman,
        args.all_four
    ])

    if args.agile_vs_plus or run_basic:
        compare(["agile", "plus"], "agile_vs_plus")

    if args.plus_vs_reno or run_basic:
        compare(["plus", "reno"], "plus_vs_reno")

    if args.agile_vs_reno or run_basic:
        compare(["agile", "reno"], "agile_vs_reno")

    if args.agile_vs_kalman or args.all_with_kalman:
        compare(["agile", "kalman"], "agile_vs_kalman")

    if args.plus_vs_kalman or args.all_with_kalman:
        compare(["plus", "kalman"], "plus_vs_kalman")

    if args.reno_vs_kalman or args.all_with_kalman:
        compare(["reno", "kalman"], "reno_vs_kalman")

    if args.all_four:
        compare(["agile", "plus", "reno", "kalman"], "all_four")

    print("\nDone.\n")


if __name__ == "__main__":
    main()