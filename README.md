# Safety Envelope Auditor (C++17 + Eigen)

[![C++](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)](https://isocpp.org/)
[![Eigen](https://img.shields.io/badge/Linear%20Algebra-Eigen-3B82F6)](https://eigen.tuxfamily.org/)
[![Python](https://img.shields.io/badge/Plotting-Matplotlib%20%7C%20Pandas-3776AB?logo=python&logoColor=white)](https://matplotlib.org/)

Audit harness comparing a baseline PD controller against an invariant-inspired braking envelope under sensor delay and IMU drift over a 2D clearance grid.

## Visual Diagnostics

| Delay × Drift Collision Map |
| :---: |
| ![Envelope Heatmap](results/envelope_heatmap.png) |

## Repository Layout

```text
safety-envelope-auditor-cpp/
├── include/
│   └── envelope_auditor.hpp        # Parameters, results & episode API
├── src/
│   ├── envelope_auditor.cpp        # Delayed measurement buffer & braking rule
│   └── main.cpp                    # Grid sweep & CSV exporter
├── scripts/
│   └── plot_envelope.py            # Side-by-side collision heatmap
└── results/
    ├── envelope_grid.csv           # Per-episode clearance & collision log
    └── envelope_heatmap.png        # Rendered audit map
```

## Build & Reproduction

```powershell
g++ -O3 -std=c++17 -Iinclude -Ithird_party src/main.cpp src/envelope_auditor.cpp -o safety_audit.exe
if ($LASTEXITCODE -eq 0) { .\safety_audit.exe }
python scripts/plot_envelope.py
```

## Scope & Limitations

- **1D-in-2D proxy dynamics:** Models longitudinal clearance to a static boundary with semi-implicit Euler integration rather than full 6-DOF UAV/manipulator dynamics or hardware-in-the-loop timing.
- **Heuristic margin:** The braking threshold encodes worst-case delay/drift scaling empirically rather than formal Hamilton-Jacobi reachability proofs.