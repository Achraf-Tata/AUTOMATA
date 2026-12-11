#include "thermostat.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>

namespace thermostat {
namespace {

constexpr int temperature_scale = coefficient_scale * bins_per_degree; // 2000
constexpr int safe_lower = min_temperature * temperature_scale;        // 34,000
constexpr int safe_upper = max_temperature * temperature_scale;        // 44,000

bool mul_overflow_u64(std::uint64_t a, std::uint64_t b, std::uint64_t& out) {
    if (a == 0 || b == 0) {
        out = 0;
        return false;
    }
    if (a > std::numeric_limits<std::uint64_t>::max() / b) {
        return true;
    }
    out = a * b;
    return false;
}

bool pow_u64(std::uint64_t base, std::size_t exp, std::uint64_t& out) {
    std::uint64_t result = 1;
    for (std::size_t i = 0; i < exp; ++i) {
        if (mul_overflow_u64(result, base, result)) {
            return true;
        }
    }
    out = result;
    return false;
}

std::string format_bytes(std::uint64_t bytes) {
    std::ostringstream out;
    out.setf(std::ios::fixed);
    out.precision(2);
    if (bytes >= (1ULL << 40)) {
        out << (static_cast<double>(bytes) / static_cast<double>(1ULL << 40)) << " TiB";
    } else if (bytes >= (1ULL << 30)) {
        out << (static_cast<double>(bytes) / static_cast<double>(1ULL << 30)) << " GiB";
    } else if (bytes >= (1ULL << 20)) {
        out << (static_cast<double>(bytes) / static_cast<double>(1ULL << 20)) << " MiB";
    } else if (bytes >= (1ULL << 10)) {
        out << (static_cast<double>(bytes) / static_cast<double>(1ULL << 10)) << " KiB";
    } else {
        out << bytes << " B";
    }
    return out.str();
}

} // namespace

MonolithicComplexity estimate_monolithic_complexity(std::size_t rooms) {
    MonolithicComplexity info{};
    info.rooms = rooms;

    if (rooms < 3) {
        return info;
    }

    std::uint64_t states = 0;
    std::uint64_t actions = 0;
    std::uint64_t pairs = 0;
    std::uint64_t trans_bytes = 0;
    std::uint64_t pol_bytes = 0;

    bool overflow = pow_u64(static_cast<std::uint64_t>(bin_count), rooms, states)
                 || pow_u64(static_cast<std::uint64_t>(action_count), rooms, actions)
                 || mul_overflow_u64(states, actions, pairs)
                 || mul_overflow_u64(pairs, sizeof(std::uint32_t), trans_bytes)
                 || mul_overflow_u64(states,
                                     sizeof(std::uint8_t) + 2 * sizeof(std::uint16_t),
                                     pol_bytes);

    info.overflow = overflow;
    if (!overflow) {
        info.states = states;
        info.actions = actions;
        info.state_action_pairs = pairs;
        info.transition_table_bytes = trans_bytes;
        info.policy_bytes = pol_bytes;
        info.feasible_default = (rooms <= monolithic_max_rooms);
    }
    return info;
}

std::optional<std::size_t> encode_global_state(std::span<const double> temperatures) {
    const std::size_t rooms = temperatures.size();
    if (rooms < 3 || rooms > monolithic_hard_max_rooms) {
        return std::nullopt;
    }

    std::size_t index = 0;
    std::size_t stride = 1;
    for (std::size_t i = 0; i < rooms; ++i) {
        const auto bin = quantize(temperatures[i]);
        if (!bin) {
            return std::nullopt;
        }
        index += static_cast<std::size_t>(*bin) * stride;
        stride *= static_cast<std::size_t>(bin_count);
    }
    return index;
}

std::vector<int> decode_global_action(std::size_t action_index, std::size_t rooms) {
    std::vector<int> actions(rooms, 0);
    for (std::size_t i = 0; i < rooms; ++i) {
        actions[i] = static_cast<int>(action_index % static_cast<std::size_t>(action_count));
        action_index /= static_cast<std::size_t>(action_count);
    }
    return actions;
}

// ============================================================================
// Naive Monolithic Discrete Abstraction
// ============================================================================
//
// Constructs the explicit N-dimensional symbolic transition relation over:
//   Global States:  Q = {0, ..., 9}^N      (|Q| = 10^N)
//   Global Actions: U = {0, 1, 2}^N        (|U| = 3^N)
//   Total entries:  |Q| * |U| = 30^N
//
// For each global cell q = (q_0, ..., q_{N-1}) and global action u = (u_0, ..., u_{N-1}),
// each room i's next temperature range [T_i^low, T_i^high] is computed with the exact same
// 1/2000 C fixed-point integer arithmetic as the contract solver, using the exact discrete
// neighbor bins (q_{i-1}, q_{i+1}) instead of the worst-case [17, 22] C disturbance interval.
MonolithicTransitions build_monolithic_abstraction(
    std::size_t rooms,
    std::size_t max_rooms,
    const std::atomic<bool>* cancel,
    std::atomic<double>* progress) {
    if (rooms < 3) {
        throw std::invalid_argument("A circular building needs at least three rooms.");
    }
    const std::size_t effective_cap = std::min(max_rooms, monolithic_hard_max_rooms);
    if (rooms > effective_cap) {
        const auto est = estimate_monolithic_complexity(rooms);
        std::ostringstream msg;
        msg << "Naive monolithic synthesis is intractable for N=" << rooms
            << " rooms (safety cap N<=" << effective_cap << "): ";
        if (est.overflow) {
            msg << "10^" << rooms << " states x 3^" << rooms
                << " actions = 30^" << rooms << " pairs (exceeds 64-bit integer limits).";
        } else {
            msg << est.states << " states x " << est.actions << " actions = "
                << est.state_action_pairs << " pairs (~"
                << format_bytes(est.transition_table_bytes + est.policy_bytes)
                << " required).";
        }
        throw std::invalid_argument(msg.str());
    }

    const auto est = estimate_monolithic_complexity(rooms);
    MonolithicTransitions table{};
    table.rooms = rooms;
    table.state_count = static_cast<std::size_t>(est.states);
    table.action_count_global = static_cast<std::size_t>(est.actions);
    table.entries.resize(static_cast<std::size_t>(est.state_action_pairs));

    // Precompute exact integer coefficients for each local action u_i in {0, 1, 2}.
    std::array<int, action_count> self_coeff{};
    std::array<int, action_count> offset_scaled{};
    for (int a = 0; a < action_count; ++a) {
        const int heating = heater_weight * heater_tenths[a] / 10;
        self_coeff[a] = coefficient_scale - 2 * neighbor_weight - outside_weight - heating;
        const int offset = outside_weight * outside_temperature + heating * heater_temperature;
        offset_scaled[a] = offset * bins_per_degree;
    }

    // Precompute per-room action digits for every global action index a in [0, 3^N - 1].
    std::vector<std::array<std::uint8_t, monolithic_hard_max_rooms>> action_digits(table.action_count_global);
    for (std::size_t a = 0; a < table.action_count_global; ++a) {
        std::size_t tmp = a;
        for (std::size_t i = 0; i < rooms; ++i) {
            action_digits[a][i] = static_cast<std::uint8_t>(tmp % static_cast<std::size_t>(action_count));
            tmp /= static_cast<std::size_t>(action_count);
        }
    }

    std::array<int, monolithic_hard_max_rooms> state_bins{};
    const std::size_t report_stride = std::max<std::size_t>(1, table.state_count / 200);
    for (std::size_t s = 0; s < table.state_count; ++s) {
        if ((s % report_stride) == 0) {
            if (cancel && cancel->load(std::memory_order_relaxed)) {
                throw std::runtime_error("Monolithic synthesis cancelled by user.");
            }
            if (progress) {
                progress->store(0.5 * static_cast<double>(s) / static_cast<double>(table.state_count),
                                std::memory_order_relaxed);
            }
        }
        // Decode base-10 state index into per-room bins q_0..q_{N-1}.
        std::size_t tmp = s;
        for (std::size_t i = 0; i < rooms; ++i) {
            state_bins[i] = static_cast<int>(tmp % static_cast<std::size_t>(bin_count));
            tmp /= static_cast<std::size_t>(bin_count);
        }

        const std::size_t row_offset = s * table.action_count_global;
        for (std::size_t a = 0; a < table.action_count_global; ++a) {
            const auto& u = action_digits[a];
            std::uint32_t packed = 0;

            for (std::size_t i = 0; i < rooms; ++i) {
                const std::size_t left_room = (i == 0) ? (rooms - 1) : (i - 1);
                const std::size_t right_room = (i + 1 == rooms) ? 0 : (i + 1);

                const int left_own = min_temperature * bins_per_degree + state_bins[i];
                const int left_l = min_temperature * bins_per_degree + state_bins[left_room];
                const int left_r = min_temperature * bins_per_degree + state_bins[right_room];

                const int act = u[i];
                const int lower = self_coeff[act] * left_own
                                + neighbor_weight * (left_l + left_r)
                                + offset_scaled[act];
                const int upper = self_coeff[act] * (left_own + 1)
                                + neighbor_weight * ((left_l + 1) + (left_r + 1))
                                + offset_scaled[act];

                if (lower < safe_lower || upper > safe_upper) {
                    packed = monolithic_unsafe_bit;
                    break;
                }

                const int first = std::min(bin_count - 1, (lower - safe_lower) / coefficient_scale);
                const int last = std::min(bin_count - 1, (upper - safe_lower) / coefficient_scale);
                const int span = last - first; // Always 0 or 1 because (self + 2*alpha) * 0.5 < 0.5 C.

                packed |= static_cast<std::uint32_t>(first & 0xF) << (5u * i);
                packed |= static_cast<std::uint32_t>(span & 0x1) << (5u * i + 4u);
            }

            table.entries[row_offset + a] = packed;
        }
    }

    return table;
}

// ============================================================================
// Naive Monolithic Safety Synthesis (Maximal Controlled Invariant Fixed-Point)
// ============================================================================
//
// Computes R* = nu X . (S intersect Pre(X)) over the global 10^N state space.
// For each surviving state s:
//   - Counts ALL certified safe global actions (maximally permissive set size).
//   - Records the minimum-energy safe global action (minimizing sum_i u_i).
MonolithicPolicy synthesize_monolithic(
    const MonolithicTransitions& transitions,
    const std::atomic<bool>* cancel,
    std::atomic<double>* progress) {
    const std::size_t rooms = transitions.rooms;
    const std::size_t state_count = transitions.state_count;
    const std::size_t action_count_global = transitions.action_count_global;

    if (rooms < 3 || rooms > monolithic_hard_max_rooms
        || transitions.entries.size() != state_count * action_count_global) {
        throw std::invalid_argument("Invalid monolithic transition table.");
    }

    std::array<std::size_t, monolithic_hard_max_rooms> pow10{};
    pow10[0] = 1;
    for (std::size_t i = 1; i < rooms; ++i) {
        pow10[i] = pow10[i - 1] * static_cast<std::size_t>(bin_count);
    }

    // Precompute total heater energy (sum of heater_tenths[u_i]) for each global action.
    std::vector<int> action_energy(action_count_global, 0);
    for (std::size_t a = 0; a < action_count_global; ++a) {
        std::size_t tmp = a;
        int energy = 0;
        for (std::size_t i = 0; i < rooms; ++i) {
            energy += heater_tenths[tmp % static_cast<std::size_t>(action_count)];
            tmp /= static_cast<std::size_t>(action_count);
        }
        action_energy[a] = energy;
    }

    std::vector<std::uint8_t> candidates(state_count, 1);
    std::vector<std::uint8_t> next_winning(state_count, 0);
    std::vector<std::uint16_t> best_action(state_count, monolithic_invalid_action);
    std::vector<std::uint16_t> safe_counts(state_count, 0);

    std::size_t current_winning_count = state_count;
    std::size_t iterations = 0;
    std::uint64_t total_safe_pairs = 0;

    std::array<std::size_t, monolithic_hard_max_rooms> span_strides{};

    const std::size_t report_stride = std::max<std::size_t>(1, state_count / 200);

    while (true) {
        ++iterations;
        std::size_t next_winning_count = 0;
        total_safe_pairs = 0;

        for (std::size_t s = 0; s < state_count; ++s) {
            if ((s % report_stride) == 0) {
                if (cancel && cancel->load(std::memory_order_relaxed)) {
                    throw std::runtime_error("Monolithic synthesis cancelled by user.");
                }
                if (progress) {
                    progress->store(0.5 + 0.5 * static_cast<double>(s) / static_cast<double>(state_count),
                                    std::memory_order_relaxed);
                }
            }
            if (!candidates[s]) {
                next_winning[s] = 0;
                best_action[s] = monolithic_invalid_action;
                safe_counts[s] = 0;
                continue;
            }

            const std::size_t row_offset = s * action_count_global;
            std::uint16_t safe_cnt = 0;
            std::uint16_t chosen_action = monolithic_invalid_action;
            int min_energy = std::numeric_limits<int>::max();

            for (std::size_t a = 0; a < action_count_global; ++a) {
                const std::uint32_t entry = transitions.entries[row_offset + a];
                if (entry & monolithic_unsafe_bit) {
                    continue;
                }

                // Decode base successor state and collect active span dimensions.
                std::size_t base_succ = 0;
                std::size_t span_dims = 0;
                for (std::size_t i = 0; i < rooms; ++i) {
                    const std::uint32_t chunk = (entry >> (5u * i)) & 0x1Fu;
                    const std::size_t first_bin = static_cast<std::size_t>(chunk & 0xFu);
                    base_succ += first_bin * pow10[i];
                    if (chunk & 0x10u) {
                        span_strides[span_dims++] = pow10[i];
                    }
                }

                // Verify that EVERY successor in the Cartesian hyper-box lies in candidates.
                bool all_safe = true;
                const std::size_t corner_count = std::size_t{1} << span_dims;
                for (std::size_t mask = 0; mask < corner_count; ++mask) {
                    std::size_t succ = base_succ;
                    for (std::size_t d = 0; d < span_dims; ++d) {
                        if (mask & (std::size_t{1} << d)) {
                            succ += span_strides[d];
                        }
                    }
                    if (!candidates[succ]) {
                        all_safe = false;
                        break;
                    }
                }

                if (all_safe) {
                    ++safe_cnt;
                    if (action_energy[a] < min_energy) {
                        min_energy = action_energy[a];
                        chosen_action = static_cast<std::uint16_t>(a);
                    }
                }
            }

            if (safe_cnt > 0) {
                next_winning[s] = 1;
                best_action[s] = chosen_action;
                safe_counts[s] = safe_cnt;
                ++next_winning_count;
                total_safe_pairs += safe_cnt;
            } else {
                next_winning[s] = 0;
                best_action[s] = monolithic_invalid_action;
                safe_counts[s] = 0;
            }
        }

        if (next_winning_count == current_winning_count) {
            MonolithicPolicy policy{};
            policy.rooms = rooms;
            policy.state_count = state_count;
            policy.action_count_global = action_count_global;
            policy.winning_count = next_winning_count;
            policy.fixed_point_iterations = iterations;
            policy.total_safe_state_action_pairs = total_safe_pairs;
            policy.winning = std::move(next_winning);
            policy.best_action = std::move(best_action);
            policy.safe_action_counts = std::move(safe_counts);
            return policy;
        }

        candidates.swap(next_winning);
        current_winning_count = next_winning_count;
    }
}

MonolithicController build_monolithic_controller(
    std::size_t rooms,
    std::size_t max_rooms,
    const std::atomic<bool>* cancel,
    std::atomic<double>* progress) {
    using Clock = std::chrono::steady_clock;
    using Micros = std::chrono::duration<double, std::micro>;

    if (progress) {
        progress->store(0.0, std::memory_order_relaxed);
    }
    const auto start = Clock::now();
    auto transitions = build_monolithic_abstraction(rooms, max_rooms, cancel, progress);
    const auto abstracted = Clock::now();
    if (progress) {
        progress->store(0.5, std::memory_order_relaxed);
    }
    auto policy = synthesize_monolithic(transitions, cancel, progress);
    const auto synthesized = Clock::now();
    if (progress) {
        progress->store(1.0, std::memory_order_relaxed);
    }

    return {
        std::move(transitions),
        std::move(policy),
        Micros(abstracted - start).count(),
        Micros(synthesized - abstracted).count(),
    };
}

std::optional<std::vector<int>> choose_monolithic_actions(
    const MonolithicPolicy& policy, std::span<const double> temperatures) {
    if (temperatures.size() != policy.rooms) {
        return std::nullopt;
    }
    const auto state = encode_global_state(temperatures);
    if (!state || *state >= policy.state_count || !policy.winning[*state]) {
        return std::nullopt;
    }
    const std::uint16_t action_idx = policy.best_action[*state];
    if (action_idx == monolithic_invalid_action) {
        return std::nullopt;
    }
    return decode_global_action(action_idx, policy.rooms);
}

double certified_percentage(const MonolithicPolicy& policy) {
    if (policy.state_count == 0) {
        return 0.0;
    }
    return 100.0 * static_cast<double>(policy.winning_count)
         / static_cast<double>(policy.state_count);
}

double average_safe_actions_per_state(const MonolithicPolicy& policy) {
    if (policy.winning_count == 0) {
        return 0.0;
    }
    return static_cast<double>(policy.total_safe_state_action_pairs)
         / static_cast<double>(policy.winning_count);
}

} // namespace thermostat
