# Project 2 — Circular Building Thermostat

C++20 contract-based symbolic safety control for a ring of $N \ge 3$ thermally coupled rooms that must remain inside $[17, 22]\,^\circ\text{C}$ at every discrete tick using heater inputs $U_d = \{0,\, 0.3,\, 0.6\}$.

Three controllers are implemented on the same exact-integer ($\times 2000$) enclosure engine and benchmarked side by side:
- **Contract TD (primary focus)** — Totally decentralized (0-hop): each room measures only its own bin and treats neighbors as an unknown disturbance in $[17, 22]\,^\circ\text{C}$ (`30` pairs, $\mathcal{O}(1)$ in $N$, zero communication).
- **Contract PD (most refined &amp; optimized)** — Partially decentralized (1-hop): each room reads $(q_{i-1}, q_i, q_{i+1})$ (`3,000` pairs, $\mathcal{O}(1)$ in $N$), recovering the exact maximal safe action set of the centralized optimum.
- **Monolithic (baseline)** — Centralized joint abstraction ($30^N$ pairs, compact 32-bit packing), live up to $N = 6$.

## Build, Test & Run

Requires a **C++20** compiler and **CMake 3.20+** (pass `-DTHERMOSTAT_BUILD_GUI=OFF` for headless builds):

```bash
# From the repository root
cmake -S 2_thermostat -B 2_thermostat/build -DCMAKE_BUILD_TYPE=Release
cmake --build 2_thermostat/build --config Release --parallel
ctest --test-dir 2_thermostat/build -C Release --output-on-failure
```

To reuse GLFW 3.4 and Dear ImGui 1.91.5 already fetched by Project 1, pass:
`-DFETCHCONTENT_SOURCE_DIR_GLFW="$PWD/1_robot_navigation/build/_deps/glfw-src" -DFETCHCONTENT_SOURCE_DIR_IMGUI="$PWD/1_robot_navigation/build/_deps/imgui-src"`.

### Run Executables

On Linux/macOS, binaries are under `2_thermostat/build/`; on Windows (Visual Studio), add `Release/` and `.exe`:

```bash
# Interactive desktop GUI (select TD, PD, or Monolithic; inspect policy & compare)
./2_thermostat/build/thermostat_gui

# Headless CLI certification, simulation, and 3-way comparison
./2_thermostat/build/thermostat_cli 1000000
./2_thermostat/build/thermostat_cli 5 100 --approach all --profile warm
./2_thermostat/build/thermostat_cli 1000000 50 --approach neighbor
```

CLI options: `--approach contract|neighbor|monolithic|both|all`, `--profile alternating|ramp|cold|warm`, `--repeats <K>`, `--benchmark`, `--allow-large-monolithic`.

## Benchmark Summary

Measured in Release mode (MSVC 17.14 `/O2`, [`benchmark_comparison.csv`](benchmark_comparison.csv)). All three approaches certify **100%** of initial comfort cells.

| Rooms $N$ | Monolithic Pairs ($30^N$) | Monolithic Time | Monolithic Size | TD Speed-up (`0.139 µs` / `72 B`) | PD Speed-up (`13.74 µs` / `6.84 KiB`) |
| :---: | ---: | ---: | ---: | ---: | ---: |
| 3 | 27,000 | 1.02 ms | 110.4 KiB | 7,362&times; | 74.4&times; |
| 4 | 810,000 | 51.00 ms | 3.14 MiB | 367,162&times; | 3,711&times; |
| 5 | 24,300,000 | 2.80 s | 93.17 MiB | $2.0 \times 10^7\times$ | 203,736&times; |
| **6** | **729,000,000** | **164.09 s** | **2.72 GiB** | **$1.2 \times 10^9\times$** | **$1.2 \times 10^7\times$** |
| **7** | **$2.19 \times 10^{10}$** | **Intractable** | **81.52 GiB (OOM)** | **$\infty$ (`0.139 µs`)** | **$\infty$ (`13.74 µs`)** |

## Code Structure

| File | Responsibility |
| :--- | :--- |
| `include/thermostat.hpp` | Shared parameters, bitmask types, and TD / PD / Monolithic interfaces. |
| `src/abstraction.cpp` | Exact integer quantization and 10 &times; 3 TD transition table. |
| `src/controller.cpp` | TD safety fixed point, policy selection, and certification metrics. |
| `src/neighbor_contract.cpp` | 1-hop partially decentralized (PD) contract abstraction and synthesis (`1,000` triples). |
| `src/monolithic.cpp` | Compact 32-bit packed centralized monolithic solver (up to $N = 6$). |
| `src/building.cpp` | Synchronous coupled thermal ring simulator ($\mathcal{O}(N)$ per tick). |
| `src/main.cpp` | Headless CLI and 3-way benchmark harness (`thermostat_cli`). |
| `src/gui.cpp` | Dear ImGui + OpenGL desktop simulator and comparator (`thermostat_gui`). |
| `tests/thermostat_tests.cpp` | Automated CTest safety and PD/Monolithic equivalence suite (`thermostat_core`). |

## Validation

CTest (`thermostat_core`) verifies exact integer enclosures, 100% safety invariance across all comfort bins, continuous-time contract bounds, and exact policy agreement between Contract PD and the Monolithic controller.

---

&larr; [Back to repository overview](../README.md) &middot; [Final Report PDF](../report/Thermostat_Project_Report.pdf) &middot; [Presentation PDF](../report/Automata_Presentation.pdf)
