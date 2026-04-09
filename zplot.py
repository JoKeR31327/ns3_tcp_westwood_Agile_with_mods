#!/usr/bin/env python3
"""
NS-3 Results Graph Generator

For each scenario (FlowMonitor ± Energy files), computes:
  - Throughput (Mbps)
  - Avg End-to-End Delay (ms)
  - Packet Delivery Ratio (PDR)
  - Packet Drop Ratio
  - Energy Consumption (if available)

Saves one bar chart per scenario in `graphs/` folder.
"""

import os
import xml.etree.ElementTree as ET
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# ------------------------
DATA_DIR = "results_wired"  # folder with flowmonitor/energy files
GRAPH_DIR = "graphs"
SIM_DURATION = 200.0  # seconds
PKT_SIZE_BYTES = 1500  # assume default NS-3 packet size
os.makedirs(GRAPH_DIR, exist_ok=True)

# ------------------------
def parse_flowmonitor(file):
    """Parse NS-3 .flowmonitor XML and return throughput, delay, PDR, drop ratio."""
    tree = ET.parse(file)
    root = tree.getroot()
    total_tx, total_rx, total_lost = 0, 0, 0
    total_delay, total_rx_packets = 0.0, 0

    for flow in root.findall('FlowStats/Flow'):
        tx = int(flow.attrib.get('txPackets', 0))
        rx = int(flow.attrib.get('rxPackets', 0))
        lost = int(flow.attrib.get('lostPackets', 0))
        delay_str = flow.attrib.get('delaySum', '0ns')  # e.g., '+7.67231e+11ns'
        # Remove 'ns' and convert to seconds
        delay = float(delay_str.replace('ns','').replace('+','')) * 1e-9

        total_tx += tx
        total_rx += rx
        total_lost += lost
        total_delay += delay
        total_rx_packets += rx

    throughput_mbps = (total_rx * PKT_SIZE_BYTES * 8) / 1e6 / SIM_DURATION
    avg_delay_ms = (total_delay / total_rx_packets * 1000) if total_rx_packets > 0 else 0
    pdr = (total_rx / total_tx) if total_tx > 0 else 0
    drop_ratio = (total_lost / total_tx) if total_tx > 0 else 0

    return throughput_mbps, avg_delay_ms, pdr, drop_ratio

def parse_energy(file):
    """Parse wireless .energy.data file and return total energy."""
    df = pd.read_csv(file, delim_whitespace=True, header=None, names=['node','time','energy'])
    return df['energy'].sum()

# ------------------------
def process_scenario(flow_file, energy_file=None):
    throughput, delay, pdr, drop_ratio = parse_flowmonitor(flow_file)
    energy = parse_energy(energy_file) if energy_file and os.path.exists(energy_file) else None
    return {
        "Throughput (Mbps)": throughput,
        "Avg Delay (ms)": delay,
        "PDR": pdr,
        "Drop Ratio": drop_ratio,
        "Energy (J)": energy
    }

# ------------------------
def plot_scenario(metrics, scenario_name, save_path):
    """Create bar chart for a single scenario."""
    labels = list(metrics.keys())
    values = [v if v is not None else 0 for v in metrics.values()]

    plt.figure(figsize=(8,5))
    bars = plt.bar(labels, values, color="#1f77b4", alpha=0.85, edgecolor="white")
    
    # Add value labels on top
    for bar, val in zip(bars, values):
        plt.text(bar.get_x() + bar.get_width()/2, bar.get_height()*1.01,
                 f"{val:.2f}" if val >= 1 else f"{val:.3f}",
                 ha="center", va="bottom", fontsize=9, fontweight="bold")

    plt.title(f"Scenario: {scenario_name}", fontsize=12, fontweight="bold")
    plt.ylabel("Metric Value")
    plt.ylim(bottom=0)
    plt.grid(axis="y", linestyle="--", alpha=0.5, linewidth=0.5)
    plt.tight_layout()
    plt.savefig(save_path)
    plt.close()
    print(f"Saved graph → {save_path}")

# ------------------------
if __name__ == "__main__":
    # Scan directory for flowmonitor files
    files = [f for f in os.listdir(DATA_DIR) if f.endswith(".flowmonitor")]

    for f in files:
        scenario_name = os.path.splitext(f)[0]  # short name from filename
        flow_file = os.path.join(DATA_DIR, f)
        # Try to find a matching energy file (wireless)
        energy_file = os.path.join(DATA_DIR, f.replace(".flowmonitor", "-energy.data"))

        metrics = process_scenario(flow_file, energy_file if os.path.exists(energy_file) else None)
        save_path = os.path.join(GRAPH_DIR, f"{scenario_name}.png")
        plot_scenario(metrics, scenario_name, save_path)