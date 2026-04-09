TCP Westwood Agile + Kalman for ns-3.45

This repository contains custom TCP congestion control variants:
- TCP Westwood Agile
- TCP Westwood Agile + Kalman
- Modified TCP Westwood Plus

Based on ns-3.45.

Setup Instructions:
1. Install ns-3.45
2. Copy files from src_mods/ into:
   ns-3/src/internet/model/

3. Copy scratch/ into:
   ns-3/scratch/

4. Build ns-3:
   ./ns3 build

5. Run simulations:
   python3 wired_test.py

6. Plot results:
   python3 zplot.py
