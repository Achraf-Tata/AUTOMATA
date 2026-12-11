# AUTOMATA

Symbolic controller synthesis for robot navigation and building temperature control, implemented in C++20 for the Computation Theory course.

The project connects continuous physical models with finite-state automata. It builds symbolic abstractions, computes control policies with fixed-point algorithms, and simulates the resulting closed-loop systems under bounded disturbances.

## Contents

- [Overview](#overview)
- [Features](#features)
- [Synthesis pipeline](#synthesis-pipeline)
- [Build and run](#build-and-run)
- [Repository structure](#repository-structure)
- [Validation and current status](#validation-and-current-status)
- [Team](#team)
- [References](#references)

## Overview

The repository contains two independently buildable applications.

| Application | Control objective | Approach |
| --- | --- | --- |
| [Robot navigation](1_robot_navigation/README.md) | Visit either waypoint R1 or R2, then reach R3 while avoiding R4 and visiting only one waypoint before completion. | Naive explicit baseline vs. optimized OpenMP unicycle solver with interval reachability, a five-state mission automaton, and backward reachability on the product space. |
| [Circular building thermostat](thermostat/README.md) | Keep all rooms of an $N$-room circular building inside $[17, 22]\,^\circ\text{C}$ at every tick. | Three symbolic synthesis approaches: **Contract TD** (primary focus, zero comm., $0.139\,\mu\text{s}$, $72\text{ B}$), **Contract PD** (most affine & optimized, 1-hop neighbor-aware, exact maximal safe set in $13.74\,\mu\text{s}$), and **Naive Monolithic** centralized baseline (measured live up to $N=6$). |
| [Project report & slides](report/Thermostat_Project_Report.pdf) | Formal proofs, C++20 optimizations, and 3-way hardware benchmarks across both projects. | LaTeX report ([source](report/Thermostat_Project_Report.tex)) and 26-slide presentation ([PDF](report/Automata_Presentation.pdf), [source](report/Automata_Presentation.tex)) with UM6P & College of Computing branding and full comparative tables/figures. |

The robot application follows the numerical example in *Approches symboliques pour le contrôle des systèmes non linéaires*. The building application explores compositional control for a coupled thermal network. [Paper by Antoine Girard, Pierre-Jean Meyer and Adnane Saoud](https://doi.org/10.51257/a-v1-s7467)

## Features

### Robot navigation

- **Interactive arena** with draggable and resizable regions, robot position and heading controls, and trajectory visualization.
- **Shared symbolic model** over a 100 × 100 × 30 spatial grid with 15 discrete control inputs in the graphical application and default console demo.
- **Mission tracking** with a deterministic finite automaton that records the waypoint already visited.
- **Backward reachability** over 1.5 million combinations of spatial cells and automaton states, with optional OpenMP parallelism.
- **Simulation controls** for step-by-step and continuous execution, bounded disturbances, and bundles of perturbed trajectories.
- **Controller persistence** with model and arena matching, payload checksums, and atomic file replacement.
- **Console prototype** and tests for the model, abstraction, automaton, synthesis, and simulation.

### Circular building thermostat

- **Three benchmarked symbolic synthesis engines** in C++20:
  - **Contract TD (Main Focus):** Totally decentralized assume–guarantee contract (zero inter-room communication, $10$ states, $30$ transitions, $0.139\,\mu\text{s}$, $72\text{ B}$, continuous-time strong contract satisfaction).
  - **Contract PD (Most Affine & Optimized):** 1-hop neighbor-aware contract ($1{,}000$ triples, $13.74\,\mu\text{s}$, $6.84\text{ KiB}$, $\mathcal{O}(1)$ in $N$) recovering the exact maximal safe action set ($95.33\%$/room) and exact energy savings ($-3\%$ to $-12\%$) of the monolithic optimum.
  - **Naive Monolithic (Centralized Baseline):** Compact 32-bit packed joint synthesis ($10^N \times 3^N = 30^N$) measured live up to $N = 6$ ($164.09\text{ s}$, $2.72\text{ GiB}$).
- **Interactive Dear ImGui + OpenGL desktop app (`thermostat_gui`)** with centralized approach selector, controller inspection, high-$N$ warning dialog, live simulation across 4 initial profiles, and 3-way comparison charts.
- **Reproducible 123-row live hardware benchmark dataset** in [`thermostat/benchmark_comparison.csv`](thermostat/benchmark_comparison.csv) spanning $N = 3$ to $N = 1{,}000{,}000$.

## Synthesis pipeline

```mermaid
flowchart LR
    A[Physical model and specification] --> B[State and input discretization]
    B --> C[Reachable-set bounds and symbolic transitions]
    C --> D[Fixed-point controller synthesis]
    D --> E[Policy lookup and closed-loop simulation]
```

1. **Model the system.** Define the state, control inputs, disturbances, and desired behavior.
2. **Construct the abstraction.** Partition the state space and compute possible successors for each cell and input.
3. **Synthesize the policy.** Keep commands whose possible outcomes meet the safety or reachability conditions. The robot also tracks progress through its mission automaton.
4. **Apply the controller.** Quantize the measured state, select a command from the policy, and simulate the physical dynamics.

## Build and run

### Prerequisites

- A C++20 compiler, such as GCC 13 or Visual Studio 2022 with the C++ desktop tools.
- CMake 3.20 or later.
- Git, used by CMake to download the robot GUI dependencies on first configuration.
- OpenGL support for the robot application. Linux builds also require the development libraries for the selected GLFW window system.
- OpenMP support for the building application. The robot can also use OpenMP when available.

CMake downloads GLFW 3.4 and Dear ImGui 1.91.5 for the robot interface. These dependencies are configured for the whole robot project, including its console and test targets.

### Clone

```sh
git clone https://github.com/Achraf-Tata/AUTOMATA.git
cd AUTOMATA
```

Run the following commands from the repository root. The examples use Debug builds so the assertion-based tests remain active.

### Robot

```sh
cmake -S 1_robot_navigation -B build/robot -DCMAKE_BUILD_TYPE=Release
cmake --build build/robot --config Release --parallel 4
ctest --test-dir build/robot -C Release --output-on-failure
```

See [1_robot_navigation/README.md](1_robot_navigation/README.md) for naive vs. optimized benchmark commands (`robot_benchmark`) and GUI usage.

### Circular building thermostat

```sh
cmake -S thermostat -B thermostat/build -DCMAKE_BUILD_TYPE=Release
cmake --build thermostat/build --config Release --parallel 4
ctest --test-dir thermostat/build -C Release --output-on-failure
```

On Windows with Visual Studio, launch the desktop GUI or headless CLI with PowerShell:

```powershell
.\thermostat\build\Release\thermostat_gui.exe
.\thermostat\build\Release\thermostat_cli.exe --approach=contract_td --rooms=5
```

See [thermostat/README.md](thermostat/README.md) and [report/Thermostat_Project_Report.pdf](report/Thermostat_Project_Report.pdf) for full theory and benchmark results.

## Repository structure

```text
AUTOMATA/
├── 1_robot_navigation/
│   ├── naive/           Explicit baseline robot solver
│   ├── optimized/       Optimized OpenMP solver & interactive GUI
│   ├── benchmark.cpp    Headless naive vs. optimized benchmark harness
│   ├── benchmark_results.csv
│   ├── CMakeLists.txt
│   └── README.md
├── thermostat/
│   ├── include/         Core headers for TD, PD, Monolithic & simulation
│   ├── src/             C++20 synthesis engines, CLI, and Dear ImGui GUI
│   ├── tests/           Automated unit and safety verification tests
│   ├── benchmark_comparison.csv
│   ├── CMakeLists.txt
│   └── README.md
├── report/
│   ├── Thermostat_Project_Report.tex
│   ├── Thermostat_Project_Report.pdf
│   ├── logos/           UM6P & College of Computing logos
│   └── figures/         3-way scaling, architecture & energy charts
└── README.md
```

## Validation and current status

All five robot CTest groups and all four building test sections passed in a Windows GCC/OpenMP Debug build. The robot suite covers interval calculations, automaton transitions, safety invariance, full-resolution synthesis, persistence, worker lifetime, and closed-loop simulation.

- The robot console and GUI now use the same controls and default full-resolution solver. The default console mission succeeds in 22 steps without disturbances.
- Whole-cell observation sets account for regions crossing grid boundaries. Cells touching the closed obstacle are excluded, and commands with possible successors outside the workspace are rejected. Simulation reports actual exits without changing the trajectory.
- Every possible symbolic successor of the selected policy has a strictly decreasing reachability rank for all 623,272 nonterminal winning states on the default map and 627,871 on a map with shifted, off-grid region boundaries. Sequential and parallel tables match exactly.
- Each of the three reference starting poses reaches the goal, with 50/50 disturbed runs per pose. The GUI also passed synthesis, simulation, trajectory bundle, and region-edit checks.
- Controllers are published on the GUI thread from independent worker snapshots. Saved policies are checked against the current configuration; incompatible or damaged files leave active tables unchanged.
- The building suite still passes, including an eight-room simulation over 2,000 sampling steps. The building implementation is unchanged by the robot fixes.

The policy certificate checks the constructed symbolic transition relation. Sampled concrete cell and disturbance corners provide an additional check of the interval bounds. [Robot validation details](1_robot_navigation/README.md)

**Existing robot installations:** the `CTRL2.00` cache replaces the previous format. Select **Run solver** once to regenerate an old `controller.bin`.

## Team

- [Zakarya AZE-DINE](https://github.com/zakaryaazedine)
- [Achraf TATA](https://github.com/Achraf-Tata)
- [El Mehdi REGAGUI](https://github.com/Merega1)
- [Adam YASSINE](https://github.com/deejavuuu)
- [Mohamed BOUKHAM](https://github.com/mohammedboukhammail-png)

## References

- Antoine Girard, Pierre-Jean Meyer and Adnane Saoud. *Approches symboliques pour le contrôle des systèmes non linéaires*. Techniques de l’Ingénieur, 2024. [DOI](https://doi.org/10.51257/a-v1-s7467)
- [GLFW](https://www.glfw.org/) and [Dear ImGui](https://github.com/ocornut/imgui) provide the robot interface libraries.
