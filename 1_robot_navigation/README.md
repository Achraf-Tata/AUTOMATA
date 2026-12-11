# Robot navigation: naive and optimized implementations

Two C++20 implementations of the same symbolic control problem, accompanied by a reproducible benchmark. The robot must visit **exactly one of R1 or R2**, then reach **R3**, while avoiding **R4** until the mission finishes.

The comparison follows Girard, Meyer and Saoud, [*Approches symboliques pour le contrôle des systèmes non linéaires*, S7467 (2024)](https://doi.org/10.51257/a-v1-s7467): bounded-derivative abstraction in section 1.1.3, the predecessor operator (8), Algorithm 2 in section 2.2.1, the automaton product (14)-(15), and the robot example in section 3. It compares our two C++ implementations on the same machine; it is not a comparison against the paper's MATLAB timings.

## Organization

```text
1_robot_navigation/
├── naive/                         Explicit abstraction and set-based synthesis
│   ├── include/naive_robot.hpp
│   ├── src/naive_robot.cpp
│   ├── src/main.cpp
│   └── CMakeLists.txt
├── optimized/                     Current implementation and interactive application
│   ├── include/
│   ├── src/
│   └── CMakeLists.txt
├── benchmark.cpp                  Timers, equality checks, and CSV output
├── benchmark_results.csv          Raw measured repetitions
├── test_robot_equivalence.cpp
├── test_robot_certificate.cpp
├── test_robot_regressions.cpp
├── CMakeLists.txt
└── README.md
```

There is one robot README. Benchmark instrumentation and recorded timings are outside both implementation folders. Neither robot executable prints elapsed times. The thermostat project is independent.

## The common mathematical problem

Both versions use the sampled unicycle model with sampling period tau = 1 s and disturbances in [-0.05, 0.05] on each component:

$$
x^+=x+\tau(v\cos\theta+w_x),\qquad
y^+=y+\tau(v\sin\theta+w_y),\qquad
\theta^+=\theta+\tau(\omega+w_\theta)\pmod{2\pi}.
$$

| Parameter | Both implementations |
| --- | --- |
| Workspace | [0, 10] x [0, 10] m; circular heading |
| Grid | 100 x 100 x 30 = 300,000 cells |
| Linear velocities | 0.25, 0.625, 1.0 m/s |
| Angular velocities | -1, -0.5, 0, 0.5, 1 rad/s |
| Commands | 15, in the same order |
| Mission memory | q1: no waypoint; q2: R1; q3: R2; q4: accepted; q5: rejected |
| Product states | 5 x 300,000 = 1,500,000 |
| R1 | [4, 5] x [8.5, 9.5] |
| R2 | [8.5, 9.5] x [2, 3] |
| R3 | [2, 3] x [0.5, 1.5] |
| R4 | [3, 7] x [3, 7] |

The same derivative bounds produce the same enclosing box in both versions:

$$
D_x=\begin{pmatrix}1&0&\tau|v|\\0&1&\tau|v|\\0&0&1\end{pmatrix},
\qquad D_w=\tau I,
\qquad \rho=D_x\begin{pmatrix}\Delta x/2\\\Delta y/2\\\Delta\theta/2\end{pmatrix}
+D_w\begin{pmatrix}0.05\\0.05\\0.05\end{pmatrix}.
$$

For a cell center c, the reachable image is enclosed by [f(c,u,0)-rho, f(c,u,0)+rho], with the heading treated cyclically. Inputs whose enclosure leaves the workspace are unavailable. This implements the same winning-state condition as an explicit outside sink that is never winning; the paper's additional outside state therefore need not be stored.

Both versions retain all possible waypoint/goal observations of a cell, and treat any contact with the closed obstacle as unsafe. The naive version stores observations as ordinary integer lists; the optimized version encodes the identical lists with bits. These shared boundary conventions preserve the behavior of the current project. A single-label interpretation of boundary cells would define a different benchmark problem.

The product uses the successor observation:

$$
p=(q-1)N+s,\qquad (s,q)\longrightarrow(s',\delta(q,\ell')),
\quad s'\in g(s,u),\ \ell'\in L(s').
$$

Safety is part of this reachability game through the rejecting state q5. A separate invariant-safety solver is not needed for this mission. Synthesis applies

$$
R_0=Q_a,\qquad R_{k+1}=Q_a\cup\operatorname{Pre}(R_k),
$$
$$
\operatorname{Pre}(R)=\{p:\exists u,\ \varnothing\ne g_{\rm product}(p,u)\subseteq R\}.
$$

The first iteration in which a product state becomes winning is its rank V(p). The stored command sends every possible outcome to a smaller rank. Both versions choose the first qualifying command in the same input order. They use a 100-iteration guard and reject incomplete synthesis rather than activating a partial controller.

## What each implementation does

| Step | `naive/` | `optimized/` |
| --- | --- | --- |
| Abstraction | Recompute a complete 3D reachable box for every cell/input pair; materialize the successor lists | Reuse coordinate ranges in `AbstractionTables`; enumerate successors when checking a command |
| Observations | Re-evaluate cell geometry and construct an integer list whenever needed | Cache one observation mask for each X/Y cell, independently of heading |
| Winning sets | Separate ordinary membership arrays for Q_a, R_k, and R_{k+1}, following Algorithm 2 | The rank array also encodes winning-set membership |
| Iteration | Recompute the predecessor over all five product layers, including previously winning states | Skip previously winning states and the terminal layers |
| Parallelism | Serial | Optional OpenMP over disjoint X rows |
| Application | Console synthesis and nominal closed-loop mission | Console mission and the existing GUI, animation, disturbances, editable regions, trajectory bundles, and controller cache |

Both implementations use normal short-circuit evaluation for existential/universal tests and indexed arrays for finite-set membership. The naive implementation converts each complete reachable interval directly to its overlapping grid cells. The paper specifies sets and algorithms rather than a particular C++ container or a requirement to test every unrelated grid cell. No artificial delays or extra fixed-point rounds are added to inflate the naive time.

The optimized mathematical core is limited to:

- `unicycle_model.hpp`: controls, kinematics, and angle normalization.
- `grid_quantizer.hpp/.cpp`: quantization, whole-cell observation masks, and coordinate abstraction tables.
- `product_automaton.hpp/.cpp`: mission transitions and product indexing.
- `backward_reachability.hpp/.cpp`: robust reachability and verified binary controller persistence.

The remaining optimized files support the running application. The former duplicate generic model, explicit transition-system classes, separate safety solver, generic simulator, unused geometry helpers, single-label cache, and unreachable instant-simulation branch have been removed. Tests and benchmarking live in the parent folder.

## Why the optimizations preserve the result

For this model, the X interval depends only on (ix, itheta, u), the Y interval on (iy, itheta, u), and the heading interval on (itheta, u). Factoring those identical intervals does not alter their Cartesian product. Linearity is not required; independence from the omitted coordinates and sound interval bounds are required.

The naive implementation builds 300,000 x 15 = **4,500,000 complete reachable boxes**. The optimized representation needs

$$
100\cdot30\cdot15+100\cdot30\cdot15+30\cdot15
=\mathbf{90,450}
$$

coordinate-range records. This is a storage/computation count, not a claimed runtime speedup. The optimized numeric table payload is **813,600 bytes**, including the X/Y validity flags.

A mask is an exact encoding of an observation list: bit (label-1) is set precisely when that label is possible. Both solvers quantify universally over the same labels. Since the winning sets grow monotonically, a state already assigned a finite rank need not be recomputed. OpenMP reads an immutable previous-iteration snapshot; each worker writes distinct array entries, so it does not change the fixed-point waves or command selection.

The benchmark verifies **every one of the 4,500,000 spatial successor lists** against the factored relation once, outside timing. After every warmup and measured run it compares **all 1,500,000 values and all 1,500,000 commands** with an untimed sequential reference. A difference stops the benchmark.

## Measured comparison

Measured on **2026-12-11**, using an **Intel Core i7-8850H @ 2.60 GHz**, 12 logical processors, 15.77 GiB usable physical RAM, and Windows NT 10.0.26300. The compiler was **GCC 13.2.0**, with `-O3 -DNDEBUG -march=native -std=c++20`; the parallel build used OpenMP 4.5. The parallel experiment requested and verified **four OpenMP threads**.

| Implementation | Threads | Abstraction median (s) | Synthesis median (s) | Total median (s) | Total min-max (s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Naive | 1 | 3.676474 | 144.155141 | 148.023940 | 147.298852-151.286414 |
| Optimized, sequential | 1 | 0.001196 | 3.490659 | 3.493088 | 3.200677-3.689778 |
| Optimized, OpenMP | 4 | 0.001187 | 1.500174 | 1.501361 | 1.452336-1.724204 |

Each column is the median of that metric across three fresh runs. Component medians need not add up to the median total. See [the raw CSV](benchmark_results.csv) for the individual measurements.

- **End-to-end speedup:** 98.59x (naive total / optimized parallel total).
- **Synthesis speedup:** 96.09x.
- **Serial implementation improvements:** 42.38x, before parallelism.
- **Additional OpenMP improvement:** 2.33x.

Every measured run produced the same **623,272 nonterminal winning states**, fixed-point iteration count, complete rank array, and complete command array. The exhaustive graph comparison also passed.

| Abstraction storage | Stored data | Numeric payload |
| --- | --- | ---: |
| Naive | 197,384,512 destination IDs | 789,538,048 bytes |
| Optimized | 90,450 coordinate ranges, including validity flags | 813,600 bytes |

Counting vector capacities and contained vector objects, the naive graph allocated 1,257,383,936 bytes in total, including its destination-ID payload. This excludes the synthesis arrays and allocator overhead. The coordinate-table payload is about **970x smaller** than the naive destination-ID payload alone.

The optimized sequential result measures the combined effect of factorization, cached masks, rank-based membership, and skipping completed work. Comparing optimized sequential with optimized parallel isolates the added benefit of OpenMP. Individual speedups for masks or tables alone are not inferred from the combined comparison.

The 1.04 s reported during the defense was an earlier individual synthesis measurement. The reproducible comparison here reports fresh measured repetitions and medians, rather than forcing the result to equal 1.04 s.

### Measurement protocol

- Release build with the same compiler and C++ optimization flags for both versions; no deliberately unoptimized compiler build for the naive implementation.
- One untimed optimized sequential reference, then one warmup and three measured runs per variant. Variants run consecutively, never concurrently.
- Each measured run constructs a fresh abstraction and a fresh policy. No controller file or already-computed graph is reused.
- **Abstraction** measures full successor-list construction or coordinate-table construction. **Synthesis** includes value/control initialization, observations, winning-set initialization, and the fixed-point computation. **Total** is the complete interval from abstraction start through synthesis completion.
- GUI rendering, process startup, cache I/O, simulation, verification, and final object destruction are excluded from both versions.
- CSV payload figures count successor IDs or coordinate-table data. `transition_ids` counts **stored** destination IDs: zero for the optimized version means that transitions are implicit. Allocated abstraction bytes additionally count vector capacity and contained vector objects, but exclude allocator bookkeeping, stack objects, and process memory; they are not peak RAM measurements.
- Final abstraction/result teardown is outside timing. Allocations, copies, and destruction of temporary objects performed inside either algorithm remain timed.

## Build and reproduce

From the repository root, with CMake, Ninja, a C++20 compiler, and OpenMP:

```sh
cmake -S 1_robot_navigation -B build/robot-comparison -G Ninja -DCMAKE_BUILD_TYPE=Release -DROBOT_BUILD_GUI=OFF
cmake --build build/robot-comparison --parallel
ctest --test-dir build/robot-comparison --output-on-failure
./build/robot-comparison/robot_benchmark --repeats 3 --warmups 1 --threads 4 --csv 1_robot_navigation/benchmark_results.csv
```

On Windows, append `.exe` to executable names. The committed CSV is the raw output of this benchmark; rerunning replaces it. `--variant naive`, `--variant sequential`, or `--variant parallel` selects one implementation for an additional experiment. The benchmark sets the OpenMP team size explicitly and disables dynamic team resizing.

Run either implementation without timing instrumentation:

```sh
./build/robot-comparison/naive/robot_naive
./build/robot-comparison/optimized/robot_optimized
```

To build the optimized GUI, enable its option; GLFW 3.4 and Dear ImGui 1.91.5 are fetched during configuration:

```sh
cmake -S 1_robot_navigation -B build/robot-comparison -DROBOT_BUILD_GUI=ON
cmake --build build/robot-comparison --target robot_gui --parallel
./build/robot-comparison/optimized/robot_gui
```

The GUI restores only a matching, integrity-checked `controller.bin` from its working directory. **Run solver** always starts a new calculation. Region edits invalidate the policy; cancelled, stale, and incomplete results are not published. Launch from a writable working directory for caching. A save failure leaves the computed controller usable in memory. Elapsed-time reporting is confined to the parent benchmark.

## Validation

- `robot_equivalence`: model and DFA agreement; cyclic quantization; ordinary labels versus masks for default, shifted, and ambiguous regions; successor agreement at boundaries; a small independent game checking universal successors, memory, ranks, and empty-input rejection.
- `robot_certificate`: every successor of each selected winning command decreases its rank; sequential/parallel arrays agree; concrete cell/disturbance corner checks; standard paper start positions; a second certificate after shifting the regions.
- `robot_regressions`: workspace exits remain visible; obstacle contact is unsafe; final-step goal arrivals succeed; worker cancellation and lifetime are safe; stale results and damaged controller files are rejected.
- `robot_optimized_console` and `robot_naive_console`: each standalone implementation completes the standard nominal mission after visiting its exclusive waypoint.
- GUI smoke checks: synthesis, the 22-step instant run, animated goal arrival, 50 disturbed trajectories, and continued simulation after an optional-cache write failure.
- The full benchmark adds exhaustive abstraction equality and complete value/control equality between the naive and optimized algorithms. The standard start (1, 2, 0) reaches R3 in 22 nominal steps.

These guarantees apply to the project's sampled point-robot model. The abstraction includes bounded disturbances; numerical simulations supplement the symbolic rank checks.
