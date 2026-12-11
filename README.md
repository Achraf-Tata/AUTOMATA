<p align="center">
  <img src="report/logos/um6p_cc_logo.png" alt="UM6P College of Computing" width="380">
</p>

<h1 align="center">AUTOMATA — Symbolic Control in C++20</h1>

<p align="center">
  <strong>UM6P &middot; College of Computing &middot; Computation Theory (Fall 2026)</strong><br>
  Formal symbolic controller synthesis, assume&ndash;guarantee safety contracts, desktop simulators, and hardware benchmarks.
</p>

<p align="center">
  <a href="https://github.com/Achraf-Tata/AUTOMATA/actions/workflows/ci.yml"><img src="https://github.com/Achraf-Tata/AUTOMATA/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
  <a href="https://github.com/Achraf-Tata/AUTOMATA/releases/tag/v1.0.0"><img src="https://img.shields.io/badge/release-v1.0.0-1B365D.svg" alt="Release v1.0.0"></a>
  <img src="https://img.shields.io/badge/C%2B%2B-20-C4451D.svg" alt="C++20">
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-MIT-1E6B52.svg" alt="MIT License"></a>
</p>

## Deliverables

| Deliverable | Access |
| :--- | :--- |
| **Final Report** (12 pages, thermal model, contract proofs &amp; 3-way benchmarks) | [**Read PDF**](report/Thermostat_Project_Report.pdf) &middot; [LaTeX](report/Thermostat_Project_Report.tex) |
| **Presentation** (22 slides, both projects &amp; comparative benchmarks) | [**View PDF**](report/Automata_Presentation.pdf) &middot; [LaTeX](report/Automata_Presentation.tex) |
| **Release `v1.0.0`** (Windows x64 Release binaries, PDFs &amp; CSVs) | [**Download Package**](https://github.com/Achraf-Tata/AUTOMATA/releases/tag/v1.0.0) |
| **Raw Benchmark Data** | [Robot CSV](1_robot_navigation/benchmark_results.csv) &middot; [Thermostat CSV](2_thermostat/benchmark_comparison.csv) |

## Projects & Benchmark Summary

| Project | Folder | Baseline | Optimized / Decentralized | Key Result |
| :--- | :--- | :--- | :--- | :--- |
| **1. Mobile Robot Navigation** | [`1_robot_navigation/`](1_robot_navigation/README.md) | Naive explicit graph (`148.02 s`, `789.5 MB`) | Factored OpenMP 4T (`1.50 s`, `0.81 MB`) | **98.6&times; faster**, **970&times; smaller**; bit-identical `623,272` winning states |
| **2. Circular Building Thermostat** | [`2_thermostat/`](2_thermostat/README.md) | Monolithic at $N=6$ (`164.09 s`, `2.72 GiB`; OOM at $N\ge 7$) | **TD** (`0.139 µs`, `72 B`, main focus) &amp; **PD** (`13.74 µs`, `6.84 KiB`, 1-hop) | **$1.2\times10^9\times$** (TD) / **$1.2\times10^7\times$** (PD) faster at $N=6$; $\mathcal{O}(1)$ in $N$; PD matches exact monolithic action set |

## Quick Build & Test

Requires a **C++20** compiler and **CMake 3.20+** (pass `-DROBOT_BUILD_GUI=OFF` or `-DTHERMOSTAT_BUILD_GUI=OFF` for headless builds):

```bash
# Project 1 — Mobile Robot Navigation
cmake -S 1_robot_navigation -B 1_robot_navigation/build -DCMAKE_BUILD_TYPE=Release
cmake --build 1_robot_navigation/build --config Release --parallel
ctest --test-dir 1_robot_navigation/build -C Release --output-on-failure

# Project 2 — Circular Building Thermostat
cmake -S 2_thermostat -B 2_thermostat/build -DCMAKE_BUILD_TYPE=Release
cmake --build 2_thermostat/build --config Release --parallel
ctest --test-dir 2_thermostat/build -C Release --output-on-failure
```

See [`1_robot_navigation/README.md`](1_robot_navigation/README.md) and [`2_thermostat/README.md`](2_thermostat/README.md) for CLI/GUI usage.

## Team

[Achraf Tata](https://github.com/Achraf-Tata) &middot; [Zakarya Aze-Dine](https://github.com/zakaryaazedine) &middot; [El Mehdi Regagui](https://github.com/Merega1) &middot; [Adam Yassine](https://github.com/deejavuuu) &middot; [Mohammed Boukham](https://github.com/mohammedboukhammail-png)

Licensed under the [MIT License](LICENSE). Citation metadata available in [`CITATION.cff`](CITATION.cff).
