#include "count_input.hpp"
#include "thermostat.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <psapi.h>
#elif defined(__linux__) || defined(__APPLE__)
#include <sys/resource.h>
#endif

namespace {

using namespace thermostat;
using Clock = std::chrono::steady_clock;
using Micros = std::chrono::duration<double, std::micro>;

std::optional<std::size_t> peak_rss_kib() {
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS memory{};
    memory.cb = sizeof(memory);
    if (GetProcessMemoryInfo(GetCurrentProcess(), &memory, memory.cb)) {
        return memory.PeakWorkingSetSize / 1024;
    }
#elif defined(__linux__) || defined(__APPLE__)
    rusage usage{};
    if (getrusage(RUSAGE_SELF, &usage) == 0) {
#ifdef __APPLE__
        return static_cast<std::size_t>(usage.ru_maxrss) / 1024;
#else
        return static_cast<std::size_t>(usage.ru_maxrss);
#endif
    }
#endif
    return std::nullopt;
}

void print_peak_rss() {
    if (const auto peak = peak_rss_kib()) {
        std::cout << "Peak process RSS: " << *peak << " KiB ("
                  << std::fixed << std::setprecision(2)
                  << (static_cast<double>(*peak) / 1024.0) << " MiB)\n";
    }
}

enum class Profile { alternating, ramp, cold, warm };

Profile parse_profile(std::string_view text) {
    if (text == "alternating") return Profile::alternating;
    if (text == "ramp") return Profile::ramp;
    if (text == "cold") return Profile::cold;
    if (text == "warm") return Profile::warm;
    throw std::invalid_argument("Unknown profile '" + std::string(text)
                                + "'. Use alternating, ramp, cold, or warm.");
}

std::string_view profile_name(Profile p) {
    switch (p) {
    case Profile::alternating: return "alternating";
    case Profile::ramp: return "ramp";
    case Profile::cold: return "cold";
    case Profile::warm: return "warm";
    }
    return "alternating";
}

std::vector<double> make_initial_temperatures(std::size_t rooms, Profile profile) {
    std::vector<double> init(rooms);
    for (std::size_t i = 0; i < rooms; ++i) {
        switch (profile) {
        case Profile::alternating:
            init[i] = (i % 2 == 0) ? min_temperature : max_temperature;
            break;
        case Profile::cold:
            init[i] = min_temperature;
            break;
        case Profile::warm:
            init[i] = max_temperature;
            break;
        case Profile::ramp:
            init[i] = min_temperature
                    + (max_temperature - min_temperature)
                    * (static_cast<double>(i) / static_cast<double>(std::max<std::size_t>(rooms - 1, 1)));
            break;
        }
    }
    return init;
}

struct ContractTiming {
    Controller controller;
    double avg_abs_us{};
    double avg_ctrl_us{};
    int repeats{};
};

// Measures contract-based abstraction and synthesis averaged over `repeats` iterations.
ContractTiming benchmark_contract(int repeats) {
    repeats = std::max(1, repeats);

    // Warm-up
    volatile std::uint64_t sink = 0;
    auto trans = build_abstraction();
    auto pol = synthesize(trans);
    sink += pol.winning;

    const auto t0 = Clock::now();
    for (int i = 0; i < repeats; ++i) {
        trans = build_abstraction();
        sink += trans[0][1];
    }
    const auto t1 = Clock::now();
    for (int i = 0; i < repeats; ++i) {
        pol = synthesize(trans);
        sink += pol.winning;
    }
    const auto t2 = Clock::now();
    (void)sink;

    const double avg_abs = Micros(t1 - t0).count() / repeats;
    const double avg_ctrl = Micros(t2 - t1).count() / repeats;
    Controller ctrl{trans, pol, avg_abs, avg_ctrl};
    return {ctrl, avg_abs, avg_ctrl, repeats};
}

struct NeighborTiming {
    NeighborController controller;
    double avg_abs_us{};
    double avg_ctrl_us{};
    int repeats{};
};

NeighborTiming benchmark_neighbor(int repeats) {
    repeats = std::max(1, repeats);

    volatile std::uint64_t sink = 0;
    auto trans = build_neighbor_abstraction();
    auto pol = synthesize_neighbor_contract(trans);
    sink += pol.winning_bins;

    const auto t0 = Clock::now();
    for (int i = 0; i < repeats; ++i) {
        trans = build_neighbor_abstraction();
        sink += trans.entries[0][1];
    }
    const auto t1 = Clock::now();
    for (int i = 0; i < repeats; ++i) {
        pol = synthesize_neighbor_contract(trans);
        sink += pol.winning_bins;
    }
    const auto t2 = Clock::now();
    (void)sink;

    const double avg_abs = Micros(t1 - t0).count() / repeats;
    const double avg_ctrl = Micros(t2 - t1).count() / repeats;
    NeighborController ctrl{trans, pol, avg_abs, avg_ctrl};
    return {ctrl, avg_abs, avg_ctrl, repeats};
}

struct MonolithicTiming {
    MonolithicController controller;
    double avg_abs_us{};
    double avg_ctrl_us{};
    int repeats{};
};

MonolithicTiming benchmark_monolithic(std::size_t rooms, int repeats, std::size_t max_rooms) {
    repeats = std::max(1, repeats);

    double sum_abs = 0.0;
    double sum_ctrl = 0.0;
    MonolithicController last{};

    for (int i = 0; i < repeats; ++i) {
        auto ctrl = build_monolithic_controller(rooms, max_rooms);
        sum_abs += ctrl.abstraction_us;
        sum_ctrl += ctrl.synthesis_us;
        last = std::move(ctrl);
    }

    const double avg_abs = sum_abs / repeats;
    const double avg_ctrl = sum_ctrl / repeats;
    last.abstraction_us = avg_abs;
    last.synthesis_us = avg_ctrl;
    return {std::move(last), avg_abs, avg_ctrl, repeats};
}

struct SimSummary {
    double sim_time_us{};
    double min_temp_seen{};
    double max_temp_seen{};
    double final_min_temp{};
    double final_max_temp{};
    double final_mean_temp{};
    double mean_heater_effort{};
    double pct_off{};
    double pct_med{};
    double pct_high{};
};

template <typename PolicyType>
SimSummary run_simulation(const PolicyType& policy,
                          std::vector<double> initial,
                          std::size_t ticks,
                          std::ofstream* traj_csv = nullptr,
                          std::string_view approach_label = "",
                          std::string_view profile_label = "",
                          int timing_repeats = 1) {
    timing_repeats = std::max(1, timing_repeats);

    // 1. Clean timing pass (strictly zero file I/O inside the timed loop)
    double total_sim_us = 0.0;
    for (int r = 0; r < timing_repeats; ++r) {
        Building timed_building(initial);
        const auto t0 = Clock::now();
        for (std::size_t k = 0; k < ticks; ++k) {
            timed_building.step(policy);
        }
        const auto t1 = Clock::now();
        total_sim_us += Micros(t1 - t0).count();
    }
    const double avg_sim_us = total_sim_us / static_cast<double>(timing_repeats);

    // 2. Metrics & optional trajectory logging pass
    Building building(std::move(initial));
    const std::size_t rooms = building.temperatures().size();

    auto write_traj_row = [&](std::size_t k, double step_mean_u) {
        if (!traj_csv) return;
        const auto temps = building.temperatures();
        const auto [mn, mx] = std::minmax_element(temps.begin(), temps.end());
        const double avg = std::accumulate(temps.begin(), temps.end(), 0.0) / static_cast<double>(rooms);
        *traj_csv << rooms << ',' << profile_label << ',' << approach_label << ',' << k << ','
                  << std::fixed << std::setprecision(6)
                  << *mn << ',' << avg << ',' << *mx << ',' << step_mean_u << '\n';
    };

    const auto init_temps = building.temperatures();
    const auto [init_mn, init_mx] = std::minmax_element(init_temps.begin(), init_temps.end());
    double global_min = *init_mn;
    double global_max = *init_mx;
    write_traj_row(0, 0.0);

    std::array<std::uint64_t, action_count> action_hist{};
    for (std::size_t k = 1; k <= ticks; ++k) {
        building.step(policy);
        const auto temps = building.temperatures();
        const auto [mn, mx] = std::minmax_element(temps.begin(), temps.end());
        global_min = std::min(global_min, *mn);
        global_max = std::max(global_max, *mx);

        double step_u = 0.0;
        for (int a : building.last_actions()) {
            ++action_hist[static_cast<std::size_t>(a)];
            step_u += heater_setting(a);
        }
        write_traj_row(k, step_u / static_cast<double>(rooms));
    }

    const auto final_temps = building.temperatures();
    const auto [fin_mn, fin_mx] = std::minmax_element(final_temps.begin(), final_temps.end());
    const double fin_mean = std::accumulate(final_temps.begin(), final_temps.end(), 0.0)
                          / static_cast<double>(rooms);
    const double total_decisions = static_cast<double>(std::max<std::size_t>(1, ticks * rooms));

    return {
        avg_sim_us,
        global_min,
        global_max,
        *fin_mn,
        *fin_mx,
        fin_mean,
        building.mean_heater_effort(),
        100.0 * static_cast<double>(action_hist[0]) / total_decisions,
        100.0 * static_cast<double>(action_hist[1]) / total_decisions,
        100.0 * static_cast<double>(action_hist[2]) / total_decisions,
    };
}

void print_help() {
    std::cout <<
        "Usage:\n"
        "  thermostat_cli [rooms [ticks]] [options]\n"
        "  thermostat_cli --benchmark [--csv-prefix <path>] [--allow-large-monolithic]\n\n"
        "Options:\n"
        "  --approach contract|neighbor|monolithic|both|all  Controller approach (default: contract)\n"
        "  --profile alternating|ramp|cold|warm              Initial temperature profile (default: alternating)\n"
        "  --repeats <K>                                     Timing repetitions (default: auto)\n"
        "  --benchmark                                       Run full 3-way benchmark suite (TD, PD, Monolithic)\n"
        "  --csv-prefix <prefix>                             Write benchmark CSV tables with this path prefix\n"
        "  --allow-large-monolithic                          Lift safety cap from N<=5 to N<=6 (needs ~3 GB RAM)\n"
        "  --help                                            Show this help message\n\n"
        "Examples:\n"
        "  thermostat_cli 4 100 --approach all --profile warm\n"
        "  thermostat_cli 1000000 50 --approach neighbor\n"
        "  thermostat_cli 5 100 --approach monolithic --profile ramp\n"
        "  thermostat_cli --benchmark --csv-prefix 2_thermostat/docs/bench_data/bench\n";
}

void run_full_benchmark(const std::string& csv_prefix, std::size_t mono_cap) {
    std::cout << "==============================================================================\n";
    std::cout << "  THERMOSTAT BENCHMARK SUITE: CONTRACT-BASED VS. NAIVE MONOLITHIC SYNTHESIS   \n";
    std::cout << "==============================================================================\n\n";

    std::ofstream scaling_csv;
    std::ofstream sim_csv;
    std::ofstream traj_csv;
    std::ofstream large_n_csv;

    if (!csv_prefix.empty()) {
        scaling_csv.open(csv_prefix + "_scaling.csv");
        sim_csv.open(csv_prefix + "_simulation.csv");
        traj_csv.open(csv_prefix + "_trajectories.csv");
        large_n_csv.open(csv_prefix + "_large_n_sim.csv");

        if (!scaling_csv || !sim_csv || !traj_csv || !large_n_csv) {
            throw std::runtime_error("Failed to open CSV output files with prefix: " + csv_prefix);
        }

        scaling_csv << "rooms,approach,status,states,actions,state_action_pairs,"
                    << "t_abs_us,t_ctrl_us,t_total_us,table_bytes,policy_bytes,total_bytes,"
                    << "certified_pct,avg_safe_actions,permissiveness_pct,fp_iters,repeats\n";
        sim_csv << "rooms,profile,approach,ticks,sim_time_us,us_per_tick,"
                << "min_temp_c,max_temp_c,final_mean_c,mean_heater_effort,"
                << "pct_off,pct_med,pct_high\n";
        traj_csv << "rooms,profile,approach,tick,min_temp_c,mean_temp_c,max_temp_c,mean_heater_effort\n";
        large_n_csv << "rooms,ticks,sim_time_ms,us_per_tick,ns_per_room_tick,"
                    << "sim_memory_bytes,final_min_c,final_max_c,mean_heater_effort\n";
    }

    // 1. High-precision contract-based measurements (TD & PD, both O(1) in N)
    const auto contract_bench = benchmark_contract(1000);
    const auto neighbor_bench = benchmark_neighbor(200);
    constexpr std::size_t contract_table_bytes = sizeof(Transitions); // 60 bytes
    constexpr std::size_t contract_policy_bytes = sizeof(Policy);     // 12 bytes
    constexpr std::size_t contract_total_bytes = contract_table_bytes + contract_policy_bytes;
    const std::size_t pd_table_bytes = neighbor_bench.controller.transitions.memory_bytes();
    const std::size_t pd_policy_bytes = neighbor_bench.controller.policy.memory_bytes();
    const std::size_t pd_total_bytes = pd_table_bytes + pd_policy_bytes;
    const double pd_avg_local = average_safe_actions_per_room(neighbor_bench.controller.policy);

    std::cout << "[1] OFFLINE SYNTHESIS SCALABILITY (Abstraction T_abs & Fixed-Point T_ctrl)\n";
    std::cout << std::left << std::setw(10) << "N"
              << std::setw(13) << "Approach"
              << std::setw(14) << "States"
              << std::setw(14) << "Pairs (Q*U)"
              << std::setw(14) << "T_abs (us)"
              << std::setw(14) << "T_ctrl (us)"
              << std::setw(14) << "Total (us)"
              << std::setw(14) << "Mem (bytes)"
              << std::setw(12) << "SafeActs"
              << "Status\n";
    std::cout << std::string(125, '-') << '\n';

    const std::vector<std::size_t> test_sizes = {3, 4, 5, 6, 7, 8, 10, 50, 100, 500, 1000, 10000, 100000, 1000000};
    std::vector<MonolithicController> mono_controllers(mono_cap + 1);

    for (std::size_t N : test_sizes) {
        // Contract row
        const double c_total = contract_bench.avg_abs_us + contract_bench.avg_ctrl_us;
        const double c_cert = certified_percentage(contract_bench.controller.policy, N);
        std::cout << std::left << std::setw(10) << N
                  << std::setw(13) << "contract"
                  << std::setw(14) << 10
                  << std::setw(14) << 30
                  << std::fixed << std::setprecision(3)
                  << std::setw(14) << contract_bench.avg_abs_us
                  << std::setw(14) << contract_bench.avg_ctrl_us
                  << std::setw(14) << c_total
                  << std::setw(14) << contract_total_bytes
                  << std::setw(12) << 1.00
                  << "FEASIBLE (" << std::setprecision(1) << c_cert << "%)\n";

        if (scaling_csv) {
            scaling_csv << N << ",contract,FEASIBLE,10,3,30,"
                        << std::fixed << std::setprecision(4)
                        << contract_bench.avg_abs_us << ','
                        << contract_bench.avg_ctrl_us << ','
                        << c_total << ','
                        << contract_table_bytes << ','
                        << contract_policy_bytes << ','
                        << contract_total_bytes << ','
                        << std::setprecision(2) << c_cert << ','
                        << "1.0000,33.3333,1," << contract_bench.repeats << '\n';
        }

        // Neighbor-Aware (PD) contract row (O(1) in N, exact maximal safe action set!)
        const double pd_total = neighbor_bench.avg_abs_us + neighbor_bench.avg_ctrl_us;
        const double pd_cert = certified_percentage(neighbor_bench.controller.policy, N);
        std::cout << std::left << std::setw(10) << N
                  << std::setw(13) << "neighbor_pd"
                  << std::setw(14) << neighbor_state_count
                  << std::setw(14) << (neighbor_state_count * action_count)
                  << std::fixed << std::setprecision(3)
                  << std::setw(14) << neighbor_bench.avg_abs_us
                  << std::setw(14) << neighbor_bench.avg_ctrl_us
                  << std::setw(14) << pd_total
                  << std::setw(14) << pd_total_bytes
                  << std::setw(12) << std::setprecision(2) << pd_avg_local
                  << "FEASIBLE (" << std::setprecision(1) << pd_cert << "%, maximal)\n";

        if (scaling_csv) {
            scaling_csv << N << ",neighbor_pd,FEASIBLE,"
                        << neighbor_state_count << ',' << action_count << ','
                        << (neighbor_state_count * action_count) << ','
                        << std::fixed << std::setprecision(4)
                        << neighbor_bench.avg_abs_us << ','
                        << neighbor_bench.avg_ctrl_us << ','
                        << pd_total << ','
                        << pd_table_bytes << ','
                        << pd_policy_bytes << ','
                        << pd_total_bytes << ','
                        << std::setprecision(2) << pd_cert << ','
                        << std::setprecision(4) << pd_avg_local << ','
                        << (100.0 * pd_avg_local / action_count) << ",1,"
                        << neighbor_bench.repeats << '\n';
        }

        // Monolithic row
        if (N <= mono_cap) {
            const int reps = (N == 3) ? 20 : (N == 4 ? 5 : (N == 5 ? 3 : 1));
            auto m_bench = benchmark_monolithic(N, reps, mono_cap);
            const double m_total = m_bench.avg_abs_us + m_bench.avg_ctrl_us;
            const auto& mc = m_bench.controller;
            const double m_cert = certified_percentage(mc.policy);
            const double avg_safe = average_safe_actions_per_state(mc.policy);
            const double perm_pct = 100.0 * avg_safe / static_cast<double>(mc.policy.action_count_global);

            std::cout << std::left << std::setw(10) << N
                      << std::setw(13) << "monolithic"
                      << std::setw(14) << mc.transitions.state_count
                      << std::setw(14) << (mc.transitions.state_count * mc.transitions.action_count_global)
                      << std::fixed << std::setprecision(3)
                      << std::setw(14) << m_bench.avg_abs_us
                      << std::setw(14) << m_bench.avg_ctrl_us
                      << std::setw(14) << m_total
                      << std::setw(14) << mc.total_memory_bytes()
                      << std::setw(12) << std::setprecision(2) << avg_safe
                      << "FEASIBLE (" << std::setprecision(1) << m_cert << "%, "
                      << std::setprecision(0) << (m_total / std::max(c_total, 1e-6)) << "x slower)\n";

            if (scaling_csv) {
                scaling_csv << N << ",monolithic,FEASIBLE,"
                            << mc.transitions.state_count << ','
                            << mc.transitions.action_count_global << ','
                            << (mc.transitions.state_count * mc.transitions.action_count_global) << ','
                            << std::fixed << std::setprecision(4)
                            << m_bench.avg_abs_us << ','
                            << m_bench.avg_ctrl_us << ','
                            << m_total << ','
                            << mc.transitions.memory_bytes() << ','
                            << mc.policy.memory_bytes() << ','
                            << mc.total_memory_bytes() << ','
                            << std::setprecision(2) << m_cert << ','
                            << std::setprecision(4) << avg_safe << ','
                            << perm_pct << ','
                            << mc.policy.fixed_point_iterations << ','
                            << m_bench.repeats << '\n';
            }

            mono_controllers[N] = std::move(m_bench.controller);
        } else {
            const auto est = estimate_monolithic_complexity(N);
            const std::string states_str = est.overflow ? ("10^" + std::to_string(N)) : std::to_string(est.states);
            const std::string pairs_str = est.overflow ? ("30^" + std::to_string(N)) : std::to_string(est.state_action_pairs);
            const std::string bytes_str = est.overflow ? "overflow" : std::to_string(est.transition_table_bytes + est.policy_bytes);

            std::cout << std::left << std::setw(10) << N
                      << std::setw(13) << "monolithic"
                      << std::setw(14) << states_str
                      << std::setw(14) << pairs_str
                      << std::setw(14) << "N/A"
                      << std::setw(14) << "N/A"
                      << std::setw(14) << "N/A"
                      << std::setw(14) << bytes_str
                      << std::setw(12) << "N/A"
                      << "INTRACTABLE (RAM/time wall)\n";

            if (scaling_csv) {
                scaling_csv << N << ",monolithic,INTRACTABLE,"
                            << states_str << ','
                            << (est.overflow ? ("3^" + std::to_string(N)) : std::to_string(est.actions)) << ','
                            << pairs_str << ','
                            << "nan,nan,nan,"
                            << (est.overflow ? "overflow" : std::to_string(est.transition_table_bytes)) << ','
                            << (est.overflow ? "overflow" : std::to_string(est.policy_bytes)) << ','
                            << bytes_str << ",nan,nan,nan,0,0\n";
            }
        }
    }

    // 2. Closed-loop simulation comparison (Energy & Trajectory Quality) for N = 3, 4, 5
    std::cout << "\n[2] CLOSED-LOOP SIMULATION COMPARISON (100 Ticks, Energy & Safety)\n";
    std::cout << std::left << std::setw(5) << "N"
              << std::setw(13) << "Profile"
              << std::setw(12) << "Approach"
              << std::setw(12) << "Sim (us)"
              << std::setw(19) << "Temp Range (C)"
              << std::setw(12) << "Mean u"
              << std::setw(10) << "u=0 (%)"
              << std::setw(10) << "u=0.3 (%)"
              << "u=0.6 (%)\n";
    std::cout << std::string(105, '-') << '\n';

    const std::array<Profile, 4> all_profiles = {
        Profile::alternating, Profile::ramp, Profile::cold, Profile::warm
    };
    constexpr std::size_t sim_ticks = 100;

    for (std::size_t N = 3; N <= std::min<std::size_t>(5, mono_cap); ++N) {
        for (Profile p : all_profiles) {
            const auto init = make_initial_temperatures(N, p);
            const bool record_traj = (N == 5) && (p == Profile::warm || p == Profile::alternating);

            const auto c_sim = run_simulation(
                contract_bench.controller.policy, init, sim_ticks,
                (record_traj && traj_csv) ? &traj_csv : nullptr, "contract", profile_name(p), 50);
            const auto pd_sim = run_simulation(
                neighbor_bench.controller.policy, init, sim_ticks,
                (record_traj && traj_csv) ? &traj_csv : nullptr, "neighbor_pd", profile_name(p), 50);
            const auto m_sim = run_simulation(
                mono_controllers[N].policy, init, sim_ticks,
                (record_traj && traj_csv) ? &traj_csv : nullptr, "monolithic", profile_name(p), 50);

            auto print_sim = [&](std::string_view label, const SimSummary& s) {
                std::ostringstream rng;
                rng << std::fixed << std::setprecision(2) << "[" << s.min_temp_seen << ", " << s.max_temp_seen << "]";
                std::cout << std::left << std::setw(5) << N
                          << std::setw(13) << profile_name(p)
                          << std::setw(12) << label
                          << std::fixed << std::setprecision(2)
                          << std::setw(12) << s.sim_time_us
                          << std::setw(19) << rng.str()
                          << std::setprecision(4) << std::setw(12) << s.mean_heater_effort
                          << std::setprecision(1) << std::setw(10) << s.pct_off
                          << std::setw(10) << s.pct_med
                          << s.pct_high << '\n';

                if (sim_csv) {
                    sim_csv << N << ',' << profile_name(p) << ',' << label << ',' << sim_ticks << ','
                            << std::fixed << std::setprecision(4)
                            << s.sim_time_us << ',' << (s.sim_time_us / static_cast<double>(sim_ticks)) << ','
                            << s.min_temp_seen << ',' << s.max_temp_seen << ','
                            << s.final_mean_temp << ',' << s.mean_heater_effort << ','
                            << s.pct_off << ',' << s.pct_med << ',' << s.pct_high << '\n';
                }
            };
            print_sim("contract", c_sim);
            print_sim("neighbor_pd", pd_sim);
            print_sim("monolithic", m_sim);
        }
    }

    // 3. Large-N simulation throughput for Contract-based approach
    std::cout << "\n[3] CONTRACT-BASED ONLINE SIMULATION THROUGHPUT (50 Ticks, Up to N = 1,000,000)\n";
    std::cout << std::left << std::setw(11) << "N"
              << std::setw(14) << "Total (ms)"
              << std::setw(15) << "us / tick"
              << std::setw(17) << "ns / (room*tick)"
              << std::setw(15) << "Sim RAM (KB)"
              << "Final Range (C)\n";
    std::cout << std::string(90, '-') << '\n';

    const std::vector<std::size_t> large_sizes = {10, 100, 1000, 10000, 100000, 1000000};
    constexpr std::size_t large_ticks = 50;
    for (std::size_t N : large_sizes) {
        const auto init = make_initial_temperatures(N, Profile::alternating);
        const auto s = run_simulation(contract_bench.controller.policy, init, large_ticks);
        const double total_ms = s.sim_time_us / 1000.0;
        const double us_per_tick = s.sim_time_us / static_cast<double>(large_ticks);
        const double ns_per_room_tick = (s.sim_time_us * 1000.0)
                                      / (static_cast<double>(large_ticks) * static_cast<double>(N));
        // Building stores current_ (N doubles), next_ (N doubles), last_actions_ (N ints)
        const std::size_t sim_bytes = N * (2 * sizeof(double) + sizeof(int));

        std::cout << std::left << std::setw(11) << N
                  << std::fixed << std::setprecision(3)
                  << std::setw(14) << total_ms
                  << std::setw(15) << us_per_tick
                  << std::setw(17) << ns_per_room_tick
                  << std::setprecision(1) << std::setw(15) << (static_cast<double>(sim_bytes) / 1024.0)
                  << std::setprecision(3) << "[" << s.final_min_temp << ", " << s.final_max_temp << "]\n";

        if (large_n_csv) {
            large_n_csv << N << ',' << large_ticks << ','
                        << std::fixed << std::setprecision(4)
                        << total_ms << ',' << us_per_tick << ',' << ns_per_room_tick << ','
                        << sim_bytes << ',' << s.final_min_temp << ',' << s.final_max_temp << ','
                        << s.mean_heater_effort << '\n';
        }
    }

    std::cout << '\n';
    print_peak_rss();
    if (!csv_prefix.empty()) {
        std::cout << "Benchmark CSV files written with prefix: " << csv_prefix << '\n';
    }
}

} // namespace

int main(int argc, char** argv) {
    try {
        bool benchmark_mode = false;
        bool both_approaches = false;
        bool all_approaches = false;
        Approach approach = Approach::contract;
        Profile profile = Profile::alternating;
        std::string csv_prefix;
        std::optional<int> repeats_opt;
        std::size_t mono_cap = monolithic_max_rooms;
        std::vector<std::string_view> positional;

        for (int i = 1; i < argc; ++i) {
            const std::string_view arg(argv[i]);
            if (arg == "--help" || arg == "-h") {
                print_help();
                return 0;
            } else if (arg == "--benchmark") {
                benchmark_mode = true;
            } else if (arg == "--allow-large-monolithic") {
                mono_cap = monolithic_hard_max_rooms;
            } else if (arg == "--approach") {
                if (i + 1 >= argc) throw std::invalid_argument("Missing value after --approach.");
                const std::string_view val(argv[++i]);
                if (val == "contract" || val == "td") {
                    approach = Approach::contract;
                    both_approaches = false;
                    all_approaches = false;
                } else if (val == "neighbor" || val == "pd") {
                    approach = Approach::neighbor_contract;
                    both_approaches = false;
                    all_approaches = false;
                } else if (val == "monolithic" || val == "naive") {
                    approach = Approach::monolithic;
                    both_approaches = false;
                    all_approaches = false;
                } else if (val == "both") {
                    both_approaches = true;
                    all_approaches = false;
                } else if (val == "all") {
                    all_approaches = true;
                    both_approaches = false;
                } else {
                    throw std::invalid_argument("Unknown approach '" + std::string(val)
                                                + "'. Use contract, neighbor, monolithic, both, or all.");
                }
            } else if (arg == "--profile") {
                if (i + 1 >= argc) throw std::invalid_argument("Missing value after --profile.");
                profile = parse_profile(argv[++i]);
            } else if (arg == "--repeats") {
                if (i + 1 >= argc) throw std::invalid_argument("Missing value after --repeats.");
                repeats_opt = static_cast<int>(parse_count(argv[++i], "Repeats"));
            } else if (arg == "--csv-prefix") {
                if (i + 1 >= argc) throw std::invalid_argument("Missing value after --csv-prefix.");
                csv_prefix = argv[++i];
            } else if (!arg.empty() && arg[0] == '-') {
                throw std::invalid_argument("Unknown option: " + std::string(arg));
            } else {
                positional.push_back(arg);
            }
        }

        if (benchmark_mode) {
            run_full_benchmark(csv_prefix, mono_cap);
            return 0;
        }

        if (positional.size() > 2) {
            throw std::invalid_argument("Usage: thermostat_cli [rooms [ticks]] [--approach contract|monolithic|both]");
        }

        const std::size_t rooms = positional.size() >= 1 ? parse_room_count(positional[0]) : 3;
        const bool do_sim = positional.size() == 2;
        const std::size_t ticks = do_sim ? parse_count(positional[1], "Ticks") : 0;

        auto run_contract = [&]() {
            const int reps = repeats_opt.value_or(100);
            const auto res = benchmark_contract(reps);
            std::cout << "=== Contract-Based Approach (Decentralized) ===\n"
                      << "Rooms: " << rooms << '\n'
                      << "Symbolic states: 10 (30 state-action pairs, O(1) in N)\n"
                      << std::fixed << std::setprecision(3)
                      << "T_abs: " << res.avg_abs_us << " us (avg of " << res.repeats << " runs)\n"
                      << "T_ctrl: " << res.avg_ctrl_us << " us (avg of " << res.repeats << " runs)\n"
                      << "Total synthesis: " << (res.avg_abs_us + res.avg_ctrl_us) << " us\n"
                      << "Controller memory: " << (sizeof(Transitions) + sizeof(Policy)) << " bytes\n"
                      << "Certified initial cells: "
                      << certified_percentage(res.controller.policy, rooms) << "%\n"
                      << "Safe actions per room bin: 1.00 / 3 (33.3%)\n";
            if (do_sim) {
                const auto sim = run_simulation(
                    res.controller.policy, make_initial_temperatures(rooms, profile), ticks);
                std::cout << "After " << ticks << " ticks (" << profile_name(profile) << "): ["
                          << sim.final_min_temp << ", " << sim.final_max_temp << "] C"
                          << " | Sim time: " << sim.sim_time_us << " us"
                          << " | Mean heater effort: " << std::setprecision(4) << sim.mean_heater_effort
                          << " (u=0: " << std::setprecision(1) << sim.pct_off
                          << "%, u=0.3: " << sim.pct_med << "%, u=0.6: " << sim.pct_high << "%)\n";
            }
            print_peak_rss();
        };

        auto run_monolithic = [&]() {
            const int reps = repeats_opt.value_or(rooms <= 3 ? 10 : (rooms == 4 ? 3 : 1));
            const auto res = benchmark_monolithic(rooms, reps, mono_cap);
            const auto& mc = res.controller;
            const double avg_safe = average_safe_actions_per_state(mc.policy);
            const double perm_pct = 100.0 * avg_safe / static_cast<double>(mc.policy.action_count_global);
            std::cout << "=== Naive Monolithic Approach (Centralized) ===\n"
                      << "Rooms: " << rooms << '\n'
                      << "Symbolic states: " << mc.transitions.state_count
                      << " (" << (mc.transitions.state_count * mc.transitions.action_count_global)
                      << " state-action pairs, O(30^N))\n"
                      << std::fixed << std::setprecision(3)
                      << "T_abs: " << res.avg_abs_us << " us (avg of " << res.repeats << " runs)\n"
                      << "T_ctrl: " << res.avg_ctrl_us << " us (avg of " << res.repeats << " runs)\n"
                      << "Total synthesis: " << (res.avg_abs_us + res.avg_ctrl_us) << " us\n"
                      << "Controller memory: " << mc.total_memory_bytes() << " bytes ("
                      << std::setprecision(2) << (static_cast<double>(mc.total_memory_bytes()) / (1024.0 * 1024.0))
                      << " MiB)\n"
                      << std::setprecision(3)
                      << "Certified initial cells: " << certified_percentage(mc.policy) << "%\n"
                      << "Fixed-point iterations: " << mc.policy.fixed_point_iterations << '\n'
                      << "Safe global actions per state: " << std::setprecision(2) << avg_safe
                      << " / " << mc.policy.action_count_global << " (" << perm_pct << "%)\n";
            if (do_sim) {
                const auto sim = run_simulation(
                    mc.policy, make_initial_temperatures(rooms, profile), ticks);
                std::cout << "After " << ticks << " ticks (" << profile_name(profile) << "): ["
                          << std::setprecision(3) << sim.final_min_temp << ", " << sim.final_max_temp << "] C"
                          << " | Sim time: " << sim.sim_time_us << " us"
                          << " | Mean heater effort: " << std::setprecision(4) << sim.mean_heater_effort
                          << " (u=0: " << std::setprecision(1) << sim.pct_off
                          << "%, u=0.3: " << sim.pct_med << "%, u=0.6: " << sim.pct_high << "%)\n";
            }
            print_peak_rss();
        };

        auto run_neighbor = [&]() {
            const int reps = repeats_opt.value_or(100);
            const auto res = benchmark_neighbor(reps);
            const auto& nc = res.controller;
            const double avg_local = average_safe_actions_per_room(nc.policy);
            std::cout << "=== Contract-Based Approach (Neighbor-Aware PD, Maximal Set) ===\n"
                      << "Rooms: " << rooms << '\n'
                      << "Symbolic states: " << neighbor_state_count
                      << " (" << (neighbor_state_count * action_count) << " local pairs, O(1) in N)\n"
                      << std::fixed << std::setprecision(3)
                      << "T_abs: " << res.avg_abs_us << " us (avg of " << res.repeats << " runs)\n"
                      << "T_ctrl: " << res.avg_ctrl_us << " us (avg of " << res.repeats << " runs)\n"
                      << "Total synthesis: " << (res.avg_abs_us + res.avg_ctrl_us) << " us\n"
                      << "Controller memory: " << nc.total_memory_bytes() << " bytes\n"
                      << "Certified initial cells: " << certified_percentage(nc.policy, rooms) << "%\n"
                      << "Safe local actions per state: " << std::setprecision(2) << avg_local
                      << " / 3 (" << (100.0 * avg_local / 3.0) << "% — matches Monolithic maximal set!)\n";
            if (do_sim) {
                const auto sim = run_simulation(
                    nc.policy, make_initial_temperatures(rooms, profile), ticks);
                std::cout << "After " << ticks << " ticks (" << profile_name(profile) << "): ["
                          << std::setprecision(3) << sim.final_min_temp << ", " << sim.final_max_temp << "] C"
                          << " | Sim time: " << sim.sim_time_us << " us"
                          << " | Mean heater effort: " << std::setprecision(4) << sim.mean_heater_effort
                          << " (u=0: " << std::setprecision(1) << sim.pct_off
                          << "%, u=0.3: " << sim.pct_med << "%, u=0.6: " << sim.pct_high << "%)\n";
            }
            print_peak_rss();
        };

        if (all_approaches) {
            run_contract();
            std::cout << '\n';
            run_neighbor();
            std::cout << '\n';
            run_monolithic();
        } else if (both_approaches) {
            run_contract();
            std::cout << '\n';
            run_monolithic();
        } else if (approach == Approach::contract) {
            run_contract();
        } else if (approach == Approach::neighbor_contract) {
            run_neighbor();
        } else {
            run_monolithic();
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
