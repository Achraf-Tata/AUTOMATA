#include "thermostat.hpp"

#include <algorithm>
#include <bit>
#include <chrono>
#include <cmath>

namespace thermostat {
namespace {

constexpr int temperature_scale = coefficient_scale * bins_per_degree; // 2000
constexpr int safe_lower = min_temperature * temperature_scale;        // 34,000
constexpr int safe_upper = max_temperature * temperature_scale;        // 44,000

BinMask successor_bins_exact(int lower, int upper) {
    const BinMask sink = (lower < safe_lower || upper > safe_upper) ? unsafe : 0;
    if (upper < safe_lower || lower > safe_upper) {
        return sink;
    }
    const int first = std::min(bin_count - 1,
                               (std::max(lower, safe_lower) - safe_lower) / coefficient_scale);
    const int last = std::min(bin_count - 1,
                              (std::min(upper, safe_upper) - safe_lower) / coefficient_scale);
    const unsigned run = (1u << (last - first + 1)) - 1u;
    return static_cast<BinMask>(sink | (run << first));
}

} // namespace

// ============================================================================
// Partially Decentralized (Neighbor-Aware) Contract Abstraction — O(1) in N
// ============================================================================
//
// Room i observes (q_{i-1}, q_i, q_{i+1}) in {0..9}^3 (1,000 local states).
// For each local triple and heater action u_i in {0.0, 0.3, 0.6}, evaluates the
// exact monotonic lower/upper corner bounds in 1/2000 C fixed-point integer math.
NeighborTransitions build_neighbor_abstraction() {
    NeighborTransitions table{};

    for (int action = 0; action < action_count; ++action) {
        const int heating = heater_weight * heater_tenths[action] / 10;
        const int self_w = coefficient_scale - 2 * neighbor_weight - outside_weight - heating;
        const int offset_scaled = (outside_weight * outside_temperature
                                   + heating * heater_temperature) * bins_per_degree;

        for (int ql = 0; ql < bin_count; ++ql) {
            const int left_l = min_temperature * bins_per_degree + ql;
            for (int qo = 0; qo < bin_count; ++qo) {
                const int left_o = min_temperature * bins_per_degree + qo;
                for (int qr = 0; qr < bin_count; ++qr) {
                    const int left_r = min_temperature * bins_per_degree + qr;

                    const int lower = self_w * left_o
                                    + neighbor_weight * (left_l + left_r)
                                    + offset_scaled;
                    const int upper = self_w * (left_o + 1)
                                    + neighbor_weight * ((left_l + 1) + (left_r + 1))
                                    + offset_scaled;

                    const std::size_t idx = NeighborTransitions::encode(ql, qo, qr);
                    table.entries[idx][action] = successor_bins_exact(lower, upper);
                }
            }
        }
    }

    return table;
}

// ============================================================================
// Maximal Controlled Invariant Fixed-Point for Neighbor-Aware Contract (PD)
// ============================================================================
//
// Computes the largest circularly compatible winning bin set W* <= [0..9] such that:
//   For every room bin qo in W* and EVERY safe neighbor pair (ql, qr) in W* x W*,
//   there exists at least one heater action u_i keeping room i inside W*.
// Stores the MAXIMALLY PERMISSIVE ActionMask for every surviving (ql, qo, qr) triple!
NeighborPolicy synthesize_neighbor_contract(const NeighborTransitions& transitions) {
    BinMask candidates = all_bins;
    std::size_t iterations = 0;

    while (true) {
        ++iterations;
        NeighborPolicy next{};
        next.fixed_point_iterations = iterations;
        BinMask next_winning = 0;
        std::size_t safe_pairs = 0;

        for (int qo = 0; qo < bin_count; ++qo) {
            if ((candidates & bin_bit(qo)) == 0) {
                continue;
            }

            bool survives_all_neighbors = true;
            for (int ql = 0; ql < bin_count; ++ql) {
                if ((candidates & bin_bit(ql)) == 0) continue;
                for (int qr = 0; qr < bin_count; ++qr) {
                    if ((candidates & bin_bit(qr)) == 0) continue;

                    const std::size_t idx = NeighborTransitions::encode(ql, qo, qr);
                    ActionMask mask = 0;
                    for (int a = 0; a < action_count; ++a) {
                        const BinMask succ = transitions.entries[idx][a];
                        if (succ != 0 && (succ & candidates) == succ) {
                            mask |= action_bit(a);
                        }
                    }
                    next.allowed[idx] = mask;
                    safe_pairs += static_cast<std::size_t>(std::popcount(mask));
                    if (mask == 0) {
                        survives_all_neighbors = false;
                    }
                }
            }

            if (survives_all_neighbors) {
                next_winning |= bin_bit(qo);
            }
        }

        if (next_winning == candidates) {
            next.winning_bins = next_winning;
            next.total_safe_local_pairs = safe_pairs;
            return next;
        }

        candidates = next_winning;
    }
}

NeighborController build_neighbor_controller() {
    using Clock = std::chrono::steady_clock;
    using Micros = std::chrono::duration<double, std::micro>;

    const auto t0 = Clock::now();
    const auto transitions = build_neighbor_abstraction();
    const auto t1 = Clock::now();
    const auto policy = synthesize_neighbor_contract(transitions);
    const auto t2 = Clock::now();

    return {
        transitions,
        policy,
        Micros(t1 - t0).count(),
        Micros(t2 - t1).count(),
    };
}

std::optional<int> choose_neighbor_action(
    const NeighborPolicy& policy, double left_temp, double own_temp, double right_temp) {
    const auto ql = quantize(left_temp);
    const auto qo = quantize(own_temp);
    const auto qr = quantize(right_temp);
    if (!ql || !qo || !qr) {
        return std::nullopt;
    }
    const std::size_t idx = NeighborTransitions::encode(*ql, *qo, *qr);
    const ActionMask mask = policy.allowed[idx];
    if (mask == 0) {
        return std::nullopt;
    }
    // Lowest index = lowest energy (prefers u = 0.0 over 0.3 over 0.6)
    return std::countr_zero(mask);
}

double certified_percentage(const NeighborPolicy& policy, std::size_t rooms) {
    const double local_fraction = static_cast<double>(std::popcount(policy.winning_bins)) / bin_count;
    return 100.0 * std::pow(local_fraction, static_cast<double>(rooms));
}

double average_safe_actions_per_room(const NeighborPolicy& policy) {
    const std::size_t w = static_cast<std::size_t>(std::popcount(policy.winning_bins));
    const std::size_t triples = w * w * w;
    if (triples == 0) {
        return 0.0;
    }
    return static_cast<double>(policy.total_safe_local_pairs) / static_cast<double>(triples);
}

} // namespace thermostat
