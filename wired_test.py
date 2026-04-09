#!/usr/bin/env python3
"""
Wired Simulation Sweep — TcpWestwoodAgileKalman (or any TCP variant)

Varies ONE parameter at a time, keeping all others fixed:
  - num_nodes   : 20, 40, 60, 80, 100
  - num_flows   : 10, 20, 30, 40, 50
  - pkt_per_sec : 100, 200, 300, 400, 500
  - coverage    : 1, 2, 3, 4, 5  (bottleneck delay multiplier)

Fixed values while sweeping other axes:
  FIXED_NODES    = 20
  FIXED_FLOWS    = 10
  FIXED_PPS      = 100
  FIXED_COVERAGE = 1

Usage:
  python3 run_wired.py                          # default: TcpWestwoodAgileKalman
  python3 run_wired.py --tcp TcpNewReno
  python3 run_wired.py --tcp TcpWestwoodPlus
  python3 run_wired.py --tcp TcpWestwoodAgile
  python3 run_wired.py --tcp TcpWestwoodAgileKalman
  python3 run_wired.py --runs 3                 # average over 3 RNG seeds
  python3 run_wired.py --duration 60
  python3 run_wired.py --outdir results/wired
"""

import argparse
import subprocess
import os
import xml.etree.ElementTree as ET
import csv
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# ── Fixed parameters (held constant while one axis varies) ────────────────────
FIXED_NODES    = 20
FIXED_FLOWS    = 10
FIXED_PPS      = 100
FIXED_COVERAGE = 1

# ── Sweep axes ────────────────────────────────────────────────────────────────
NODES_VALS    = [20, 40, 60, 80, 100]
FLOWS_VALS    = [10, 20, 30, 40, 50]
PPS_VALS      = [100, 200, 300, 400, 500]
COVERAGE_VALS = [1, 2, 3, 4, 5]

# ── ns3 paths ─────────────────────────────────────────────────────────────────
NS3_DIR    = os.path.expanduser("~/ns3/ns-allinone-3.45/ns-3.45")
NS3_BIN    = os.path.join(NS3_DIR, "ns3")
SCRIPT     = "scratch/wired_test"   # change if your file has a different name


# ─────────────────────────────────────────────────────────────────────────────
# FlowMonitor parser
# ─────────────────────────────────────────────────────────────────────────────

def parse_flowmonitor(xml_path, duration):
    """
    Returns aggregated metrics from a FlowMonitor XML file.
    Only counts flows that actually sent packets (tx > 0) and
    skips reverse ACK flows by requiring rx_bytes > 0.
    """
    if not os.path.exists(xml_path):
        return dict(throughput=0, delay=0, pdr=0, drop_ratio=0)

    tree = ET.parse(xml_path)
    root = tree.getroot()

    total_tx      = 0
    total_rx      = 0
    total_rx_bytes= 0
    total_lost    = 0
    total_delay_s = 0.0
    flow_count    = 0

    for flow in root.iter("Flow"):
        tx   = int(flow.get("txPackets",  0))
        rx   = int(flow.get("rxPackets",  0))
        rxb  = int(flow.get("rxBytes",    0))
        lost = int(flow.get("lostPackets",0))

        # Skip empty flows and pure ACK reverse flows (tiny rxBytes)
        if tx == 0 or rxb == 0:
            continue

        delay_ns_str = flow.get("delaySum", "0ns").replace("ns", "")
        delay_s      = float(delay_ns_str) * 1e-9

        total_tx       += tx
        total_rx       += rx
        total_rx_bytes += rxb
        total_lost     += lost
        total_delay_s  += delay_s
        flow_count     += 1

    if flow_count == 0 or total_tx == 0:
        return dict(throughput=0, delay=0, pdr=0, drop_ratio=0)

    throughput_mbps = (total_rx_bytes * 8) / duration / 1e6
    avg_delay_ms    = (total_delay_s / total_rx * 1000) if total_rx > 0 else 0
    pdr             = total_rx / total_tx
    drop_ratio      = total_lost / total_tx

    return dict(
        throughput = throughput_mbps,
        delay      = avg_delay_ms,
        pdr        = pdr,
        drop_ratio = drop_ratio,
    )


# ─────────────────────────────────────────────────────────────────────────────
# Single run
# ─────────────────────────────────────────────────────────────────────────────

def run_one(tcp, num_nodes, num_flows, pkt_per_sec, coverage,
            duration, run_id, outdir):
    prefix = os.path.join(
        outdir,
        f"wired_{tcp}_n{num_nodes}_f{num_flows}_p{pkt_per_sec}_c{coverage}_r{run_id}"
    )
    cmd = (
        f'{NS3_BIN} run "{SCRIPT} '
        f'--transport_prot={tcp} '
        f'--num_nodes={num_nodes} '
        f'--num_flows={num_flows} '
        f'--pkt_per_sec={pkt_per_sec} '
        f'--coverage={coverage} '
        f'--bandwidth=100Mbps '
        f'--base_delay=10ms '
        f'--error_p=0.001 '
        f'--duration={duration} '
        f'--flow_monitor=true '
        f'--tracing=false '
        f'--prefix_name={prefix} '
        f'--run={run_id}"'
    )
    print(f"  [run {run_id}] {cmd}")
    result = subprocess.run(cmd, shell=True, cwd=NS3_DIR,
                            capture_output=True, text=True)
    if result.returncode != 0:
        print(f"  ERROR: {result.stderr[-500:]}")
        return None

    return parse_flowmonitor(prefix + ".flowmonitor", duration)


# ─────────────────────────────────────────────────────────────────────────────
# Average over multiple runs
# ─────────────────────────────────────────────────────────────────────────────

def run_avg(tcp, num_nodes, num_flows, pkt_per_sec, coverage,
            duration, num_runs, outdir):
    results = []
    for r in range(num_runs):
        m = run_one(tcp, num_nodes, num_flows, pkt_per_sec,
                    coverage, duration, r, outdir)
        if m:
            results.append(m)

    if not results:
        return dict(throughput=0, delay=0, pdr=0, drop_ratio=0)

    keys = results[0].keys()
    return {k: sum(d[k] for d in results) / len(results) for k in keys}


# ─────────────────────────────────────────────────────────────────────────────
# Plot helpers
# ─────────────────────────────────────────────────────────────────────────────

METRICS = {
    "throughput": ("Network Throughput",        "Throughput (Mbps)"),
    "delay":      ("End-to-End Delay",          "Avg Delay (ms)"),
    "pdr":        ("Packet Delivery Ratio",     "PDR"),
    "drop_ratio": ("Packet Drop Ratio",         "Drop Ratio"),
}

def plot_sweep(x_vals, metrics_list, xlabel, title_suffix,
               tcp, outdir, sweep_name):
    fig, axes = plt.subplots(2, 2, figsize=(12, 9))
    axes = axes.flatten()

    for ax, (key, (title, ylabel)) in zip(axes, METRICS.items()):
        y = [m[key] for m in metrics_list]
        ax.plot(x_vals, y, marker="o", linewidth=2, markersize=6)
        ax.set_title(f"{title}\n({title_suffix})", fontsize=11)
        ax.set_xlabel(xlabel)
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3)
        ax.set_xticks(x_vals)

    fig.suptitle(f"Wired — {tcp} — vary {sweep_name}", fontsize=13, fontweight="bold")
    plt.tight_layout()
    fname = os.path.join(outdir, f"wired_{tcp}_{sweep_name}.png")
    plt.savefig(fname, dpi=150)
    plt.close()
    print(f"  Saved plot: {fname}")


def save_csv(x_vals, x_label, metrics_list, tcp, outdir, sweep_name):
    fname = os.path.join(outdir, f"wired_{tcp}_{sweep_name}.csv")
    with open(fname, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([x_label, "throughput_mbps", "delay_ms",
                         "pdr", "drop_ratio"])
        for x, m in zip(x_vals, metrics_list):
            writer.writerow([x, round(m["throughput"], 4),
                             round(m["delay"], 4),
                             round(m["pdr"], 4),
                             round(m["drop_ratio"], 4)])
    print(f"  Saved CSV:  {fname}")


# ─────────────────────────────────────────────────────────────────────────────
# Sweep functions  (one axis at a time)
# ─────────────────────────────────────────────────────────────────────────────

def sweep_nodes(tcp, duration, num_runs, outdir):
    print("\n── Sweep: num_nodes ──────────────────────────────────────────")
    metrics_list = []
    for n in NODES_VALS:
        print(f" nodes={n}  flows={FIXED_FLOWS}  pps={FIXED_PPS}  cov={FIXED_COVERAGE}")
        m = run_avg(tcp, n, FIXED_FLOWS, FIXED_PPS,
                    FIXED_COVERAGE, duration, num_runs, outdir)
        metrics_list.append(m)
        print(f"   → {m}")

    fixed_str = f"flows={FIXED_FLOWS}, pps={FIXED_PPS}, cov={FIXED_COVERAGE}"
    plot_sweep(NODES_VALS, metrics_list, "Number of Nodes",
               fixed_str, tcp, outdir, "nodes")
    save_csv(NODES_VALS, "num_nodes", metrics_list, tcp, outdir, "nodes")


def sweep_flows(tcp, duration, num_runs, outdir):
    print("\n── Sweep: num_flows ──────────────────────────────────────────")
    metrics_list = []
    for f in FLOWS_VALS:
        nodes = min(FIXED_NODES, f)   # flows can't exceed nodes
        print(f" nodes={nodes}  flows={f}  pps={FIXED_PPS}  cov={FIXED_COVERAGE}")
        m = run_avg(tcp, nodes, f, FIXED_PPS,
                    FIXED_COVERAGE, duration, num_runs, outdir)
        metrics_list.append(m)
        print(f"   → {m}")

    fixed_str = f"nodes={FIXED_NODES}, pps={FIXED_PPS}, cov={FIXED_COVERAGE}"
    plot_sweep(FLOWS_VALS, metrics_list, "Number of Flows",
               fixed_str, tcp, outdir, "flows")
    save_csv(FLOWS_VALS, "num_flows", metrics_list, tcp, outdir, "flows")


def sweep_pps(tcp, duration, num_runs, outdir):
    print("\n── Sweep: pkt_per_sec ───────────────────────────────────────")
    metrics_list = []
    for p in PPS_VALS:
        print(f" nodes={FIXED_NODES}  flows={FIXED_FLOWS}  pps={p}  cov={FIXED_COVERAGE}")
        m = run_avg(tcp, FIXED_NODES, FIXED_FLOWS, p,
                    FIXED_COVERAGE, duration, num_runs, outdir)
        metrics_list.append(m)
        print(f"   → {m}")

    fixed_str = f"nodes={FIXED_NODES}, flows={FIXED_FLOWS}, cov={FIXED_COVERAGE}"
    plot_sweep(PPS_VALS, metrics_list, "Packets per Second",
               fixed_str, tcp, outdir, "pps")
    save_csv(PPS_VALS, "pkt_per_sec", metrics_list, tcp, outdir, "pps")


def sweep_coverage(tcp, duration, num_runs, outdir):
    print("\n── Sweep: coverage (delay multiplier) ───────────────────────")
    metrics_list = []
    x_labels = [f"{c}×Tx" for c in COVERAGE_VALS]
    for c in COVERAGE_VALS:
        print(f" nodes={FIXED_NODES}  flows={FIXED_FLOWS}  pps={FIXED_PPS}  cov={c}")
        m = run_avg(tcp, FIXED_NODES, FIXED_FLOWS, FIXED_PPS,
                    c, duration, num_runs, outdir)
        metrics_list.append(m)
        print(f"   → {m}")

    fixed_str = f"nodes={FIXED_NODES}, flows={FIXED_FLOWS}, pps={FIXED_PPS}"

    # Plot with integer x-axis but label as Tx multiples
    fig, axes = plt.subplots(2, 2, figsize=(12, 9))
    axes = axes.flatten()
    for ax, (key, (title, ylabel)) in zip(axes, METRICS.items()):
        y = [m[key] for m in metrics_list]
        ax.plot(COVERAGE_VALS, y, marker="o", linewidth=2, markersize=6)
        ax.set_title(f"{title}\n({fixed_str})", fontsize=11)
        ax.set_xlabel("Coverage Area")
        ax.set_ylabel(ylabel)
        ax.set_xticks(COVERAGE_VALS)
        ax.set_xticklabels(x_labels)
        ax.grid(True, alpha=0.3)
    fig.suptitle(f"Wired — {tcp} — vary coverage", fontsize=13, fontweight="bold")
    plt.tight_layout()
    fname = os.path.join(outdir, f"wired_{tcp}_coverage.png")
    plt.savefig(fname, dpi=150)
    plt.close()
    print(f"  Saved plot: {fname}")

    save_csv(COVERAGE_VALS, "coverage_mult", metrics_list, tcp, outdir, "coverage")


# ─────────────────────────────────────────────────────────────────────────────
# Main
# ─────────────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(
        description="Wired ns3 sweep for TCP Westwood Agile Kalman (or any variant)")
    parser.add_argument("--tcp",      default="TcpWestwoodAgileKalman",
                        help="TCP variant TypeId (without ns3:: prefix)")
    parser.add_argument("--runs",     type=int, default=1,
                        help="Number of RNG runs to average over")
    parser.add_argument("--duration", type=float, default=50.0,
                        help="Simulation duration per run (s)")
    parser.add_argument("--outdir",   default="results_wired",
                        help="Output directory for plots and CSVs")
    parser.add_argument("--sweep",    nargs="+",
                        choices=["nodes", "flows", "pps", "coverage", "all"],
                        default=["all"],
                        help="Which sweeps to run")
    args = parser.parse_args()

    os.makedirs(args.outdir, exist_ok=True)

    sweeps = args.sweep
    if "all" in sweeps:
        sweeps = ["nodes", "flows", "pps", "coverage"]

    print(f"TCP variant : {args.tcp}")
    print(f"Runs/point  : {args.runs}")
    print(f"Duration    : {args.duration}s")
    print(f"Output dir  : {args.outdir}")
    print(f"Sweeps      : {sweeps}")
    print(f"NS3 dir     : {NS3_DIR}")

    if "nodes"    in sweeps: sweep_nodes(args.tcp,    args.duration, args.runs, args.outdir)
    if "flows"    in sweeps: sweep_flows(args.tcp,    args.duration, args.runs, args.outdir)
    if "pps"      in sweeps: sweep_pps(args.tcp,      args.duration, args.runs, args.outdir)
    if "coverage" in sweeps: sweep_coverage(args.tcp, args.duration, args.runs, args.outdir)

    print("\nAll wired sweeps complete.")


if __name__ == "__main__":
    main()