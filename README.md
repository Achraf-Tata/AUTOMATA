<p align="center">
  <img src="report/logos/um6p_cc_logo.png" alt="UM6P College of Computing" width="440">
</p>

<h1 align="center">AUTOMATA — Symbolic Control in C++20</h1>

<p align="center">
  <strong>Mohammed VI Polytechnic University (UM6P) &middot; College of Computing &middot; Computation Theory (Fall 2026)</strong><br>
  Formal symbolic controller synthesis, assume&ndash;guarantee safety contracts, interactive desktop simulators, and reproducible hardware benchmarks for two nonlinear continuous control problems.
</p>

<p align="center">
  <a href="https://github.com/Achraf-Tata/AUTOMATA/actions/workflows/ci.yml"><img src="https://github.com/Achraf-Tata/AUTOMATA/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
  <a href="https://github.com/Achraf-Tata/AUTOMATA/releases/tag/v1.0.0"><img src="https://img.shields.io/badge/release-v1.0.0-1B365D.svg" alt="Release v1.0.0"></a>
  <img src="https://img.shields.io/badge/C%2B%2B-20-C4451D.svg" alt="C++20">
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-MIT-1E6B52.svg" alt="MIT License"></a>
</p>

---

## Project Deliverables

| Deliverable | Description | Direct Access |
| :--- | :--- | :--- |
| **Final Project Report** | 12-page formal report covering the circular building thermal model, contract assumptions (Assumptions 1&ndash;3), safety fixed point, intersample proof, C++20 implementation, and 3-way hardware benchmarks. | [**Read Report (PDF)**](report/Thermostat_Project_Report.pdf) &middot; [LaTeX source](report/Thermostat_Project_Report.tex) |
| **Defense Presentation** | 26-slide widescreen deck covering both projects (Mobile Robot &amp; Circular Building) with full comparative benchmark tables and scaling plots. | [**View Slides (PDF)**](report/Automata_Presentation.pdf) &middot; [LaTeX source](report/Automata_Presentation.tex) |
| **Release Package (`v1.0.0`)** | Prebuilt Windows x64 binaries (`thermostat_gui`, `thermostat_cli`, `robot_optimized`, `robot_naive`, `robot_benchmark`), both PDFs, and raw benchmark CSVs. | [**Download Release `v1.0.0`**](https://github.com/Achraf-Tata/AUTOMATA/releases/tag/v1.0.0) |
| **Benchmark Datasets** | Raw, reproducible C++20 hardware measurements across all variants and room counts. | [Robot CSV](1_robot_navigation/benchmark_results.csv) &middot; [Thermostat CSV](thermostat/benchmark_comparison.csv) |

---

## Overview

This repository contains two independent, self-contained C++20 symbolic control projects with their own `CMakeLists.txt`, automated CTest verification suites, and Dear ImGui + OpenGL desktop applications:

| Project | Folder | Control Objective | Implemented Approaches |
| :--- | :--- | :--- | :--- |
| **1. Mobile Robot Navigation** | [`1_robot_navigation/`](1_robot_navigation/README.md) | Visit **exactly one** waypoint (`R1` or `R2`), reach goal `R3`, and avoid obstacle `R4` under bounded disturbances on a $100 \times 100 \times 30$ grid ($1.5\text{M}$ product states). | **Naive** explicit 3D graph vs. **Optimized** factored coordinate tables (`AbstractionTables`), bitmask observations, and 4-thread OpenMP synthesis. |
| **2. Circular Building Thermostat** | [`thermostat/`](thermostat/README.md) | Maintain all $N$ thermally coupled rooms in a ring inside $[17, 22]\,^\circ\text{C}$ at every discrete tick. | **Contract TD** (primary focus, zero communication), **Contract PD** (most refined/optimized, 1-hop neighbor-aware), and **Naive Monolithic** centralized baseline. |

---

## Measured Benchmark Highlights

### Part I &mdash; Mobile Robot Navigation

Measured on Intel Core i7-8850H, GCC 13.2.0 (`-O3 -march=native`), median of 3 fresh Release runs ([raw data](1_robot_navigation/benchmark_results.csv)). Exhaustive verification confirmed bit-identical winning sets (`623,272` nonterminal product states, 36 iterations, identical rank and control hashes).

| Implementation | Threads | Abstraction | Synthesis | Total Median | Abstraction Storage | Speed-up |
| :--- | :---: | ---: | ---: | ---: | ---: | :---: |
| Naive (explicit graph) | 1 | 3.676 s | 144.155 s | **148.024 s** | 789.54 MB (197.4M IDs) | 1&times; |
| Optimized (sequential) | 1 | 0.0012 s | 3.491 s | **3.493 s** | 0.81 MB (90,450 ranges) | **42.4&times;** |
| **Optimized (OpenMP)** | **4** | **0.0012 s** | **1.500 s** | **1.501 s** | **0.81 MB (970&times; smaller)** | **98.6&times;** |

<p align="center">
  <img src="report/pres_assets/fig_robot_bench.png" alt="Mobile Robot Benchmark" width="760">
</p>

### Part II &mdash; Circular Building Thermostat

Measured in Release mode (MSVC 17.14 `/O2`), exact integer fixed-point enclosures ($\times 2000$ scaling), live up to $N=6$ for Monolithic and $N=1{,}000{,}000$ for TD/PD ([raw data](thermostat/benchmark_comparison.csv)).

- **Contract TD (Primary Focus):** `0.139 µs` synthesis, `72 B` controller, zero inter-room communication, constant $\mathcal{O}(1)$ in $N$, certified across $100\%$ of safe states with continuous-time strong contract satisfaction.
- **Contract PD (Most Refined &amp; Optimized):** `13.74 µs` synthesis, `6.84 KiB` controller, 1-hop neighbor cell sensing, constant $\mathcal{O}(1)$ in $N$, recovering the **exact maximal safe action set** (`2.86 / 3` actions per room; `193.15 / 243` at $N=5$) of the centralized monolithic optimum.
- **Naive Monolithic (Baseline):** Compact 32-bit packed joint synthesis ($30^N$ pairs); live at $N=6$ (`164.09 s`, `2.72 GiB`), hits the RAM wall at $N \ge 7$.

| Rooms $N$ | Monolithic Pairs ($30^N$) | Monolithic Time | Monolithic Size | TD Speed-up (`0.139 µs` / `72 B`) | PD Speed-up (`13.74 µs` / `6.84 KiB`) |
| :---: | ---: | ---: | ---: | ---: | ---: |
| 3 | 27,000 | 1.02 ms | 110.4 KiB | 7,362&times; | 74.4&times; |
| 4 | 810,000 | 51.00 ms | 3.14 MiB | 367,162&times; | 3,711&times; |
| 5 | 24,300,000 | 2.80 s | 93.17 MiB | $2.0 \times 10^7\times$ | 203,736&times; |
| **6** | **729,000,000** | **164.09 s** | **2.72 GiB** | **$1.2 \times 10^9\times$** | **$1.2 \times 10^7\times$** |
| **7** | **$2.19 \times 10^{10}$** | **Intractable** | **81.52 GiB (OOM)** | **$\infty$ (`0.139 µs`)** | **$\infty$ (`13.74 µs`)** |
| **10** | **$5.90 \times 10^{14}$** | **Intractable** | **2.10 PiB (OOM)** | **$\infty$ (`0.139 µs`)** | **$\infty$ (`13.74 µs`)** |

<p align="center">
  <img src="report/pres_assets/fig_scaling_sharp.png" alt="Thermostat Scaling Benchmark" width="760">
</p>

---

## Build, Test, and Run

### Prerequisites

- C++20 compiler (MSVC 2022 / GCC 13+ / Clang 16+)
- CMake 3.20 or later
- OpenGL + Git (only needed when building the desktop GUI frontends, which fetch GLFW 3.4 and Dear ImGui 1.91.5 via `FetchContent`)

### 1. Mobile Robot Navigation

```bash
cmake -S 1_robot_navigation -B 1_robot_navigation/build -DCMAKE_BUILD_TYPE=Release
cmake --build 1_robot_navigation/build --config Release --parallel
ctest --test-dir 1_robot_navigation/build -C Release --output-on-failure
```

Pass `-DROBOT_BUILD_GUI=OFF` for headless CLI/benchmark builds. See [`1_robot_navigation/README.md`](1_robot_navigation/README.md) for benchmark flags (`robot_benchmark`) and GUI usage.

### 2. Circular Building Thermostat

```bash
cmake -S thermostat -B thermostat/build -DCMAKE_BUILD_TYPE=Release
cmake --build thermostat/build --config Release --parallel
ctest --test-dir thermostat/build -C Release --output-on-failure
```

Pass `-DTHERMOSTAT_BUILD_GUI=OFF` for headless builds. On Windows (Visual Studio):

```powershell
.\thermostat\build\Release\thermostat_gui.exe
.\thermostat\build\Release\thermostat_cli.exe 5 100 --approach all --profile warm
```

See [`thermostat/README.md`](thermostat/README.md) for full CLI options and architecture notes.

---

## Repository Structure

```text
AUTOMATA/
├── report/
│   ├── Thermostat_Project_Report.pdf    # Final project report (12 pages)
│   ├── Thermostat_Project_Report.tex    # Report LaTeX source
│   ├── Automata_Presentation.pdf        # Defense presentation (26 slides)
│   ├── Automata_Presentation.tex        # Presentation LaTeX source
│   ├── logos/                           # Official UM6P | College of Computing logo
│   ├── figures/                         # Report figures
│   └── pres_assets/                     # Presentation figures & schematics
├── 1_robot_navigation/
│   ├── naive/                           # Explicit baseline robot solver
│   ├── optimized/                       # Factored OpenMP solver & interactive GUI
│   ├── benchmark.cpp                    # Reproducible naive vs. optimized harness
│   ├── benchmark_results.csv            # Raw measured robot benchmark dataset
│   ├── test_robot_*.cpp                 # Equivalence, certificate & regression suites
│   └── CMakeLists.txt
├── thermostat/
│   ├── include/                         # TD, PD, Monolithic & building headers
│   ├── src/                             # C++20 synthesis engines, CLI & Dear ImGui GUI
│   ├── tests/                           # Automated safety & equivalence unit tests
│   ├── benchmark_comparison.csv         # Raw 123-row 3-way hardware benchmark dataset
│   └── CMakeLists.txt
├── .github/workflows/ci.yml             # Automated CMake + CTest CI for both projects
├── CITATION.cff                         # Repository citation metadata
├── LICENSE                              # MIT License
└── README.md
```

---

## Team

- [Achraf Tata](https://github.com/Achraf-Tata)
- [Zakarya Aze-Dine](https://github.com/zakaryaazedine)
- [El Mehdi Regagui](https://github.com/Merega1)
- [Adam Yassine](https://github.com/deejavuuu)
- [Mohammed Boukham](https://github.com/mohammedboukhammail-png)

---

## References

1. Adnane Saoud, *Project &mdash; Symbolic Control*, Computation Theory project specification, Mohammed VI Polytechnic University (UM6P), College of Computing, Fall 2026.
2. Adnane Saoud, Antoine Girard, and Laurent Fribourg, *Contract-Based Design of Symbolic Controllers for Safety in Distributed Multiperiodic Sampled-Data Systems*, IEEE Transactions on Automatic Control, 66(3), 1055&ndash;1070, 2021. [doi:10.1109/TAC.2020.2992446](https://doi.org/10.1109/TAC.2020.2992446)
3. Antoine Girard, Pierre-Jean Meyer, and Adnane Saoud, *Approches symboliques pour le contr&ocirc;le des syst&egrave;mes non lin&eacute;aires*, Techniques de l&rsquo;Ing&eacute;nieur, S7467, 2024. [doi:10.51257/a-v1-s7467](https://doi.org/10.51257/a-v1-s7467)
