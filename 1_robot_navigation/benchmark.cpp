#include "naive_robot.hpp"
#include "backward_reachability.hpp"
#include "simulation_engine.hpp"

#include <algorithm>
#include <bit>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#ifdef _OPENMP
#include <omp.h>
#endif

namespace {
using Clock = std::chrono::steady_clock;

struct Measurement {
    std::string variant;
    int repetition = 0;
    int threads = 1;
    double abstraction = 0, synthesis = 0, total = 0;
    uint64_t transition_ids = 0, payload_bytes = 0, allocated_bytes = 0;
    std::vector<float> values;
    std::vector<uint8_t> controls;
    int iterations = 0;
};

void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

// Compare every explicit successor with the Cartesian product of the factored
// ranges. This is outside the timed interval and runs once per benchmark.
void verify_relation(const naive::TransitionSystem& system, const grid::AbstractionTables& tables) {
    for (int cell = 0; cell < system.grid.cells(); ++cell) {
        const auto c = system.grid.coordinates(cell);
        for (int input = 0; input < naive::INPUT_COUNT; ++input) {
            const auto& successors = system.successors[cell][input];
            const bool valid = tables.get_valid1(c[0], c[2], input) && tables.get_valid2(c[1], c[2], input);
            if (!valid) {
                require(successors.empty(), "Outside-domain input differs between the two versions");
                continue;
            }
            size_t position = 0;
            const int first = tables.get_c3_min(c[2], input);
            const int count = (tables.get_c3_max(c[2], input) - first + grid::NTHETA) % grid::NTHETA + 1;
            for (int x = tables.get_c1_min(c[0], c[2], input); x <= tables.get_c1_max(c[0], c[2], input); ++x) {
                for (int y = tables.get_c2_min(c[1], c[2], input); y <= tables.get_c2_max(c[1], c[2], input); ++y) {
                    for (int offset = 0; offset < count; ++offset) {
                        const int expected = grid::flat_index(x, y, (first + offset) % grid::NTHETA);
                        if (position >= successors.size() || successors[position] != expected) {
                            throw std::runtime_error("The explicit and factored abstractions differ at cell " + std::to_string(cell));
                        }
                        ++position;
                    }
                }
            }
            require(position == successors.size(), "The naive graph contains an extra successor");
        }
    }
}

Measurement run_naive(bool& relation_verified, const grid::AbstractionTables& reference_tables) {
    Measurement m;
    m.variant = "naive";
    const auto begin = Clock::now();
    const auto system = naive::build_abstraction();
    const auto abstraction_end = Clock::now();
    auto result = naive::solve(system);
    const auto synthesis_end = Clock::now();
    require(result.converged && result.iterations < 100, "Naive synthesis did not converge");
    m.abstraction = std::chrono::duration<double>(abstraction_end - begin).count();
    m.synthesis = std::chrono::duration<double>(synthesis_end - abstraction_end).count();
    m.total = std::chrono::duration<double>(synthesis_end - begin).count();
    m.values = std::move(result.values);
    m.controls = std::move(result.controls);
    m.iterations = result.iterations;
    m.allocated_bytes = system.successors.capacity() * sizeof(system.successors[0]);
    for (const auto& row : system.successors) {
        m.allocated_bytes += row.capacity() * sizeof(row[0]);
        for (const auto& successors : row) {
            m.transition_ids += successors.size();
            m.allocated_bytes += successors.capacity() * sizeof(successors[0]);
        }
    }
    m.payload_bytes = m.transition_ids * sizeof(int);
    if (!relation_verified) {
        verify_relation(system, reference_tables);
        relation_verified = true;
        std::cout << "All 4,500,000 cell/input successor lists match the optimized abstraction.\n" << std::flush;
    }
    return m;
}

Measurement run_optimized(bool parallel, int threads) {
    Measurement m;
    m.variant = parallel ? "optimized_parallel" : "optimized_sequential";
    m.threads = parallel ? threads : 1;
    const auto begin = Clock::now();
    const auto tables = grid::precompute_abstraction_tables();
    const auto abstraction_end = Clock::now();
    m.values = automaton::init_value_function();
    m.controls = automaton::init_controller();
    m.iterations = solver::solve_reachability_backward_cpp(m.values, m.controls, {}, tables, nullptr, parallel);
    const auto synthesis_end = Clock::now();
    require(m.iterations > 0 && m.iterations < 100, "Optimized synthesis did not converge");
    m.abstraction = std::chrono::duration<double>(abstraction_end - begin).count();
    m.synthesis = std::chrono::duration<double>(synthesis_end - abstraction_end).count();
    m.total = std::chrono::duration<double>(synthesis_end - begin).count();
    for (const auto* range : {&tables.c1_min, &tables.c1_max, &tables.c2_min, &tables.c2_max, &tables.c3_min, &tables.c3_max}) {
        m.payload_bytes += range->size() * sizeof(int);
        m.allocated_bytes += range->capacity() * sizeof(int);
    }
    m.payload_bytes += tables.valid1.size() + tables.valid2.size();
    m.allocated_bytes += tables.valid1.capacity() + tables.valid2.capacity();
    return m;
}

uint64_t value_hash(const std::vector<float>& values) {
    uint64_t hash = 14695981039346656037ull;
    for (float value : values) {
        hash ^= std::bit_cast<uint32_t>(value);
        hash *= 1099511628211ull;
    }
    return hash;
}
uint64_t control_hash(const std::vector<uint8_t>& controls) {
    uint64_t hash = 14695981039346656037ull;
    for (uint8_t control : controls) {
        hash ^= control;
        hash *= 1099511628211ull;
    }
    return hash;
}

void verify_solution(const Measurement& m, const Measurement& reference) {
    require(m.iterations == reference.iterations, "Fixed-point iteration counts differ");
    require(m.values == reference.values, "Winning states or reachability ranks differ: " + m.variant);
    require(m.controls == reference.controls, "Selected commands differ: " + m.variant);
}
size_t nonterminal_winning(const Measurement& m) {
    return std::count_if(m.values.begin(), m.values.begin() + 3 * grid::TOTAL_SPATIAL_CELLS,
                         [](float value) { return value < automaton::INF; });
}
double median(std::vector<double> values) {
    std::sort(values.begin(), values.end());
    const size_t middle = values.size() / 2;
    return values.size() % 2 ? values[middle] : 0.5 * (values[middle - 1] + values[middle]);
}
int read_integer(const std::string& text) {
    size_t end = 0;
    const int value = std::stoi(text, &end);
    require(end == text.size(), "Expected an integer: " + text);
    return value;
}
} // namespace

int main(int argc, char** argv) {
    try {
        int repetitions = 3, warmups = 1, threads = 4;
        std::string variant = "all", csv_path = "benchmark_results.csv";
        for (int i = 1; i < argc; ++i) {
            const std::string argument = argv[i];
            if (argument == "--help") {
                std::cout << "robot_benchmark [--repeats N] [--warmups N] [--threads N]\n"
                             "                [--variant all|naive|sequential|parallel] [--csv PATH]\n";
                return 0;
            }
            require(i + 1 < argc, "Missing value for " + argument);
            const std::string value = argv[++i];
            if (argument == "--repeats") repetitions = read_integer(value);
            else if (argument == "--warmups") warmups = read_integer(value);
            else if (argument == "--threads") threads = read_integer(value);
            else if (argument == "--variant") variant = value;
            else if (argument == "--csv") csv_path = value;
            else throw std::invalid_argument("Unknown option: " + argument);
        }
        require(repetitions > 0 && warmups >= 0 && threads > 0, "Invalid repetition, warmup, or thread count");
        require(variant == "all" || variant == "naive" || variant == "sequential" || variant == "parallel", "Unknown variant");
#ifdef _OPENMP
        omp_set_dynamic(0);
        omp_set_num_threads(threads);
        int actual_threads = 1;
        #pragma omp parallel
        {
            #pragma omp single
            actual_threads = omp_get_num_threads();
        }
        require(actual_threads == threads, "OpenMP did not provide the requested thread count");
#else
        require(variant != "all" && variant != "parallel", "Parallel comparison requires an OpenMP build");
#endif
        std::ofstream csv(csv_path, std::ios::trunc);
        require(csv.good(), "Cannot open CSV output: " + csv_path);
        csv << "variant,repetition,threads,abstraction_s,synthesis_s,total_s,winning_nonterminal,iterations,"
               "transition_ids,abstraction_payload_bytes,allocated_abstraction_bytes,rank_hash,control_hash,compiler,build_type\n";
        csv << std::fixed << std::setprecision(9);
        std::cout << "Compiler: " << ROBOT_COMPILER << "; build: " << ROBOT_BUILD_TYPE
                  << "; logical CPUs: " << std::thread::hardware_concurrency() << '\n'
                  << "Grid: 100 x 100 x 30; controls: 15; DFA states: 5\n"
                  << "Each measured run builds a fresh abstraction and policy. GUI, cache I/O, validation,\n"
                     "simulation, and object destruction are excluded from both timed intervals.\n" << std::flush;
        // One untimed optimized reference supplies complete arrays for equality
        // checks. It is not reused as a prepared input by any measured run.
        const auto reference = run_optimized(false, 1);
        const auto reference_tables = grid::precompute_abstraction_tables();
        robot_nav::AppState simulation;
        robot_nav::init_app_state(simulation);
        simulation.V = reference.values;
        simulation.ctrl = reference.controls;
        simulation.controller_ready = true;
        simulation.sim_with_noise = false;
        robot_nav::engine::run_simulation(simulation);
        require(simulation.last_status == robot_nav::RunStatus::GoalReached && simulation.sim_step == 22,
                "The standard closed-loop mission changed");

        std::vector<std::string> modes;
        if (variant == "all" || variant == "naive") modes.push_back("naive");
        if (variant == "all" || variant == "sequential") modes.push_back("optimized_sequential");
        if (variant == "all" || variant == "parallel") modes.push_back("optimized_parallel");
        bool relation_verified = false;
        std::vector<Measurement> measured;
        for (int pass = -warmups; pass < repetitions; ++pass) {
            for (const auto& mode : modes) {
                std::cout << (pass < 0 ? "Warmup: " : "Measured run " + std::to_string(pass + 1) + ": ")
                          << mode << '\n' << std::flush;
                auto m = mode == "naive" ? run_naive(relation_verified, reference_tables)
                                         : run_optimized(mode == "optimized_parallel", threads);
                verify_solution(m, reference);
                if (pass < 0) continue;
                m.repetition = pass + 1;
                csv << m.variant << ',' << m.repetition << ',' << m.threads << ','
                    << m.abstraction << ',' << m.synthesis << ',' << m.total << ','
                    << nonterminal_winning(m) << ',' << m.iterations << ',' << m.transition_ids << ','
                    << m.payload_bytes << ',' << m.allocated_bytes << ','
                    << value_hash(m.values) << ',' << control_hash(m.controls) << ','
                    << ROBOT_COMPILER << ',' << ROBOT_BUILD_TYPE << '\n';
                csv.flush();
                require(csv.good(), "Writing benchmark results failed");
                std::cout << std::fixed << std::setprecision(6) << "  abstraction " << m.abstraction
                          << " s; synthesis " << m.synthesis << " s; total " << m.total << " s; arrays identical\n" << std::flush;
                m.values.clear();
                m.controls.clear();
                measured.push_back(std::move(m));
            }
        }
        std::cout << "\nMedians (seconds):\nvariant,abstraction,synthesis,total\n";
        for (const auto& mode : modes) {
            std::vector<double> abstraction, synthesis, total;
            for (const auto& m : measured) {
                if (m.variant != mode) continue;
                abstraction.push_back(m.abstraction);
                synthesis.push_back(m.synthesis);
                total.push_back(m.total);
            }
            std::cout << mode << ',' << median(abstraction) << ',' << median(synthesis) << ',' << median(total) << '\n';
        }
        std::cout << "Full value/control equality checked after every run. Results: " << csv_path << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
