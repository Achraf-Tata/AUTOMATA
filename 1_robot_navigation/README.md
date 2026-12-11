# Project 1 — Mobile Robot Navigation

C++20 symbolic controller synthesis for a sampled unicycle robot on a $100 \times 100 \times 30$ grid ($1{,}500{,}000$ product states). The robot must visit **exactly one** waypoint (`R1` or `R2`), reach goal `R3`, and avoid obstacle `R4` under bounded disturbances $w \in [-0.05, 0.05]^3$.

Two implementations of the same mathematical problem are provided and benchmarked side by side:
- **`naive/`** — Explicit 3D reachable-box abstraction (`197.4M` stored successor IDs) and direct set-based backward reachability.
- **`optimized/`** — Factored coordinate tables (`AbstractionTables`, `90,450` ranges), cached observation bitmasks, rank-encoded winning sets, OpenMP parallelism, and a Dear ImGui + OpenGL desktop simulator.

## Build, Test & Run

Requires a **C++20** compiler, **CMake 3.20+**, and OpenMP (pass `-DROBOT_BUILD_GUI=OFF` for headless builds):

```bash
# From the repository root
cmake -S 1_robot_navigation -B 1_robot_navigation/build -DCMAKE_BUILD_TYPE=Release
cmake --build 1_robot_navigation/build --config Release --parallel
ctest --test-dir 1_robot_navigation/build -C Release --output-on-failure
```

### Run Executables

On Linux/macOS (or Ninja), binaries are directly under `1_robot_navigation/build/`; on Windows (Visual Studio), add `Release/` and `.exe`:

```bash
# Interactive desktop simulator (GUI)
./1_robot_navigation/build/optimized/robot_gui

# Standalone console runs (nominal 22-step mission)
./1_robot_navigation/build/optimized/robot_optimized
./1_robot_navigation/build/naive/robot_naive

# Reproducible naive vs. optimized benchmark
./1_robot_navigation/build/robot_benchmark --repeats 3 --warmups 1 --threads 4 --csv 1_robot_navigation/benchmark_results.csv
```

Use `--variant naive|sequential|parallel` to benchmark a single variant.

## Benchmark Summary

Measured on Intel Core i7-8850H (GCC 13.2.0, `-O3 -march=native`), median of 3 fresh Release runs ([`benchmark_results.csv`](benchmark_results.csv)). All variants produce bit-identical results (**`623,272`** nonterminal winning states, 36 fixed-point iterations, identical rank and control arrays).

| Implementation | Threads | Abstraction | Synthesis | Total Median | Abstraction Storage | Speed-up |
| :--- | :---: | ---: | ---: | ---: | ---: | :---: |
| Naive (explicit graph) | 1 | 3.676 s | 144.155 s | **148.024 s** | 789.54 MB (`197.4M` IDs) | 1&times; |
| Optimized (sequential) | 1 | 0.0012 s | 3.491 s | **3.493 s** | 0.81 MB (`90,450` ranges) | **42.4&times;** |
| **Optimized (OpenMP)** | **4** | **0.0012 s** | **1.500 s** | **1.501 s** | **0.81 MB (970&times; smaller)** | **98.6&times;** |

## Project Structure

| Path | Responsibility |
| :--- | :--- |
| `naive/` | Explicit 3D transition graph, set-based backward reachability, and console runner (`robot_naive`). |
| `optimized/` | Factored coordinate abstraction, OpenMP reachability, binary controller cache, console runner (`robot_optimized`), and desktop GUI (`robot_gui`). |
| `benchmark.cpp` | Reproducible timing harness with exhaustive abstraction and policy equality checks (`robot_benchmark`). |
| `benchmark_results.csv` | Raw measured timings and storage counts. |
| `test_robot_*.cpp` | Automated CTest suites (`robot_equivalence`, `robot_certificate`, `robot_regressions`). |

## Validation

All 5 CTest targets pass (`robot_equivalence`, `robot_certificate`, `robot_regressions`, `robot_optimized_console`, `robot_naive_console`), verifying model/DFA equivalence, strict rank decrease on every successor, boundary and obstacle safety, and nominal goal completion in 22 steps.

---

&larr; [Back to repository overview](../README.md) &middot; [Presentation PDF](../report/Automata_Presentation.pdf)
