#include "count_input.hpp"
#include "thermostat.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>

namespace {

using namespace thermostat;

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

// Reference continuous thermal update from Slide 15 evaluated in double-precision floating point.
// Used as a golden standard to verify the integer-scaled abstraction.
double slide_update(double own, double left, double right, double heater) {
    return own + 0.45 * (left + right - 2.0 * own)
               + 0.045 * (-1.0 - own) + 0.09 * (50.0 - own) * heater;
}

// ============================================================================
// Test 1: Abstraction Verification (Comparing with the 8 Extreme Corners)
// ============================================================================
//
// For each cell [own_min, own_max], the two neighbors can independently vary
// over [17, 22] x [17, 22].
// This forms a 3-dimensional cube with 2^3 = 8 corners:
//   (own_endpoint, left_endpoint, right_endpoint)
//
// This test evaluates the slide equation at ALL 8 CORNERS in double precision,
// scales by 2000, and verifies that our integer-arithmetic build_abstraction()
// produces the EXACT same successor bitmask.
void test_abstraction() {
    // 1. Verify quantization boundaries
    require(quantize(17.0) == 0, "17 C should be in the first cell.");
    require(quantize(std::nextafter(17.5, 17.0)) == 0, "The first cell is open on the right.");
    require(quantize(17.5) == 1, "Shared endpoints belong to the upper cell.");
    require(quantize(22.0) == 9, "22 C should be in the last cell.");
    require(!quantize(22.01) && !quantize(16.99), "Out-of-range temperatures are unsafe.");
    require(!quantize(std::numeric_limits<double>::quiet_NaN()), "NaN is an invalid measurement.");

    // 2. Verify transition table against all 8 corners
    const auto table = build_abstraction();
    for (int bin = 0; bin < bin_count; ++bin) {
        for (int action = 0; action < action_count; ++action) {
            // Evaluate the continuous slide equation at all eight corners
            long lower = std::numeric_limits<long>::max();
            long upper = std::numeric_limits<long>::min();
            for (double own : {17.0 + 0.5 * bin, 17.5 + 0.5 * bin}) {
                for (double left : {17.0, 22.0}) {
                    for (double right : {17.0, 22.0}) {
                        const long tick = std::lround(2000 * slide_update(own, left, right, 0.3 * action));
                        lower = std::min(lower, tick);
                        upper = std::max(upper, tick);
                    }
                }
            }

            BinMask expected = lower < 34000 || upper > 44000 ? unsafe : 0;
            for (int target = 0; target < bin_count; ++target) {
                const int start = 34000 + 1000 * target;
                const int end = start + 1000;
                if (upper >= start && (lower < end || (target == 9 && lower == end))) {
                    expected |= bin_bit(target);
                }
            }
            require(table[bin][action] == expected, "Transition disagrees with the corner calculation.");
        }
    }
}

// ============================================================================
// Test 2: Synthesis Verification (Fixed-Point Convergence & Backward Pruning)
// ============================================================================
//
// 1. Verifies that the synthesized policy marks all 10 comfort bins as winning,
//    and selects heater setting 0.3 as the robust invariant action.
// 2. Creates an artificial transition system with an unsafe state to verify that
//    our backward fixed-point correctly cascades and eliminates unsafe chains.
void test_synthesis() {
    const auto policy = synthesize(build_abstraction());
    require(policy.winning == all_bins, "All ten comfort cells must be winning.");
    for (const auto mask : policy.allowed) {
        require(mask == action_bit(1), "The only robust heater setting is 0.3.");
    }
    require(certified_percentage(policy, 1000000) == 100.0, "All building cells are certified.");

    // Artificial test graph to test fixed-point elimination:
    //   Bin 0 -> Bin 1
    //   Bin 1 -> Bin 2
    //   Bin 2 -> Unsafe!
    //   Bin 3 -> Bin 3 (safe self-loop)
    //
    // The backward fixed point must prune Bin 2 (leads to unsafe), then Bin 1 (leads to Bin 2),
    // then Bin 0 (leads to Bin 1). Only Bin 3 should survive!
    Transitions example{};
    example[0][0] = bin_bit(1);
    example[1][0] = bin_bit(2);
    example[2][0] = unsafe | bin_bit(3);
    example[3][2] = bin_bit(3);
    const auto reduced = synthesize(example);
    require(reduced.winning == bin_bit(3), "The fixed point must remove the unsafe chain and dead ends.");
    require(reduced.allowed[3] == action_bit(2), "The fixed point must retain the only safe action.");
    require(reduced.allowed[0] == 0, "Losing cells must have no allowed action.");
}

// ============================================================================
// Test 3: Input Parsing & Guard Verification
// ============================================================================
void test_room_count_input() {
    require(parse_room_count("3") == 3, "A three-room building must be accepted.");
    require(parse_room_count("3000000000") == 3'000'000'000ULL,
            "A room count above INT_MAX must keep its value.");

    const auto maximum = std::numeric_limits<std::size_t>::max();
    const auto maximum_text = std::to_string(maximum);
    require(parse_room_count(maximum_text) == maximum, "The largest representable room count must be accepted.");

    const auto rejects = [](std::string_view text) {
        try {
            (void)parse_room_count(text);
        } catch (const std::invalid_argument&) {
            return true;
        }
        return false;
    };
    require(rejects(maximum_text + "0"), "Room counts beyond the integer range must be rejected.");
    require(rejects("-3") && rejects("2") && rejects("8.5") && rejects(""),
            "Room counts must be whole numbers of at least three.");

    check_live_room_limit(live_room_limit);
    bool refused_live_run = false;
    try {
        check_live_room_limit(parse_room_count("1000000000"));
    } catch (const std::invalid_argument&) {
        refused_live_run = true;
    }
    require(refused_live_run, "A billion rooms must be refused before live simulation allocates temperatures.");
    const auto policy = synthesize(build_abstraction());
    require(certified_percentage(policy, parse_room_count("1000000000")) == 100.0,
            "A billion rooms must still be eligible for certification.");
}

// ============================================================================
// Test 4: Simulation & Boundary Wrapping Verification
// ============================================================================
void test_simulation() {
    const auto policy = build_controller().policy;
    Building building({17.0, 20.0, 22.0});
    building.step(policy);
    const auto next = building.temperatures();
    require(std::abs(next[0] - 20.681) < 1e-12, "Room 0 must wrap to room 2 on its left.");
    require(std::abs(next[1] - 19.415) < 1e-12, "Room 1 must read the original snapshot.");
    require(std::abs(next[2] - 18.571) < 1e-12, "Room 2 must wrap to room 0 on its right.");
    for (int tick = 1; tick < 100; ++tick) {
        building.step(policy);
    }
    require(building.tick() == 100, "A safe trajectory must remain nonblocking.");
    require(std::abs(building.mean_heater_effort() - 0.3) < 1e-12,
            "Contract controller always selects u = 0.3.");
}

// ============================================================================
// Test 5: Naive Monolithic Abstraction Verification (3 Rooms, Exact Corners)
// ============================================================================
void test_monolithic_abstraction() {
    const auto table = build_monolithic_abstraction(3);
    require(table.rooms == 3 && table.state_count == 1000 && table.action_count_global == 27,
            "3-room monolithic table must have 10^3 states and 3^3 actions.");

    // Exhaustively compare packed monolithic transitions against double-precision 8-corner math.
    for (int q0 = 0; q0 < bin_count; ++q0) {
        for (int q1 = 0; q1 < bin_count; ++q1) {
            for (int q2 = 0; q2 < bin_count; ++q2) {
                const std::size_t state = static_cast<std::size_t>(q0 + 10 * q1 + 100 * q2);
                const std::array<int, 3> q{q0, q1, q2};
                for (std::size_t a = 0; a < 27; ++a) {
                    const auto u = decode_global_action(a, 3);
                    std::uint32_t expected = 0;
                    for (int i = 0; i < 3; ++i) {
                        const int left_idx = (i == 0) ? 2 : i - 1;
                        const int right_idx = (i == 2) ? 0 : i + 1;
                        long lower = std::numeric_limits<long>::max();
                        long upper = std::numeric_limits<long>::min();
                        for (double own : {17.0 + 0.5 * q[i], 17.5 + 0.5 * q[i]}) {
                            for (double l : {17.0 + 0.5 * q[left_idx], 17.5 + 0.5 * q[left_idx]}) {
                                for (double r : {17.0 + 0.5 * q[right_idx], 17.5 + 0.5 * q[right_idx]}) {
                                    const long tick = std::lround(2000 * slide_update(own, l, r, 0.3 * u[i]));
                                    lower = std::min(lower, tick);
                                    upper = std::max(upper, tick);
                                }
                            }
                        }
                        if (lower < 34000 || upper > 44000) {
                            expected = monolithic_unsafe_bit;
                            break;
                        }
                        const int first = std::min(bin_count - 1, static_cast<int>((lower - 34000) / 1000));
                        const int last = std::min(bin_count - 1, static_cast<int>((upper - 34000) / 1000));
                        require(last - first <= 1, "Monolithic successor span must be at most 1 bin.");
                        expected |= static_cast<std::uint32_t>(first & 0xF) << (5u * i);
                        expected |= static_cast<std::uint32_t>((last - first) & 0x1) << (5u * i + 4u);
                    }
                    require(table.entries[state * 27 + a] == expected,
                            "Monolithic transition entry disagrees with 8-corner floating-point calculation.");
                }
            }
        }
    }
}

// ============================================================================
// Test 6: Naive Monolithic Synthesis, Fixed-Point Pruning & Energy Savings
// ============================================================================
void test_monolithic_synthesis_and_simulation() {
    const auto mono = build_monolithic_controller(3);
    require(mono.policy.winning_count == 1000, "All 1000 global states must be winning for N=3.");
    require(certified_percentage(mono.policy) == 100.0, "Monolithic N=3 must certify 100% of cells.");
    require(mono.policy.fixed_point_iterations == 1, "Monolithic N=3 converges in 1 pass.");
    require(average_safe_actions_per_state(mono.policy) > 20.0,
            "Monolithic policy must be strictly more permissive than the contract singleton.");

    // Synthetic multi-iteration pruning test on a 3-room monolithic transition table:
    // State 0 -> State 1 -> State 2 -> Unsafe; State 3 -> State 3 (self-loop).
    MonolithicTransitions synthetic{};
    synthetic.rooms = 3;
    synthetic.state_count = 1000;
    synthetic.action_count_global = 27;
    synthetic.entries.assign(1000 * 27, monolithic_unsafe_bit);
    auto pack_point = [](int q0, int q1, int q2) -> std::uint32_t {
        return static_cast<std::uint32_t>(q0)
             | (static_cast<std::uint32_t>(q1) << 5u)
             | (static_cast<std::uint32_t>(q2) << 10u);
    };
    synthetic.entries[0 * 27 + 0] = pack_point(1, 0, 0); // State 0 -> State 1
    synthetic.entries[1 * 27 + 0] = pack_point(2, 0, 0); // State 1 -> State 2
    synthetic.entries[3 * 27 + 5] = pack_point(3, 0, 0); // State 3 -> State 3 (safe)
    const auto pruned = synthesize_monolithic(synthetic);
    require(pruned.winning_count == 1 && pruned.winning[3] == 1 && pruned.best_action[3] == 5,
            "Monolithic fixed point must prune unsafe chains and keep only state 3.");
    require(pruned.fixed_point_iterations >= 3, "Pruning chain of length 3 requires multiple iterations.");

    // Closed-loop simulation & energy efficiency comparison vs contract
    const auto contract_policy = build_controller().policy;
    Building b_contract({21.5, 21.0, 21.8});
    Building b_mono({21.5, 21.0, 21.8});
    for (int tick = 0; tick < 100; ++tick) {
        b_contract.step(contract_policy);
        b_mono.step(mono.policy);
    }
    require(b_mono.tick() == 100, "Monolithic simulation must stay safely inside [17, 22] C.");
    require(b_mono.mean_heater_effort() < b_contract.mean_heater_effort(),
            "Minimum-energy monolithic controller must use strictly less heater power than contract.");

    // Guard check: N = 6 must be rejected under default cap (N <= 5)
    bool rejected_n6 = false;
    try {
        (void)build_monolithic_abstraction(6);
    } catch (const std::invalid_argument&) {
        rejected_n6 = true;
    }
    require(rejected_n6, "Monolithic abstraction must guard against N > monolithic_max_rooms.");
}

// ============================================================================
// Test 7: Neighbor-Aware (PD) Contract — Exact Maximal Set Equivalence vs Monolithic
// ============================================================================
void test_neighbor_contract() {
    const auto pd = build_neighbor_controller();
    const auto mono3 = build_monolithic_controller(3);

    require(pd.policy.winning_bins == all_bins, "PD contract must certify all 10 local bins.");
    require(pd.policy.total_safe_local_pairs == 2860, "PD contract must certify 2860/3000 local state-action pairs.");
    require(certified_percentage(pd.policy, 1'000'000) == 100.0, "PD contract certifies 100% for N = 1,000,000.");

    // Exhaustive proof on ALL 1,000 global states of N=3:
    // The Cartesian product of PD's safe local actions MUST match Monolithic's safe action count identically!
    for (int q0 = 0; q0 < bin_count; ++q0) {
        for (int q1 = 0; q1 < bin_count; ++q1) {
            for (int q2 = 0; q2 < bin_count; ++q2) {
                const std::size_t s = static_cast<std::size_t>(q0 + 10 * q1 + 100 * q2);
                const ActionMask m0 = pd.policy.allowed[NeighborTransitions::encode(q2, q0, q1)];
                const ActionMask m1 = pd.policy.allowed[NeighborTransitions::encode(q0, q1, q2)];
                const ActionMask m2 = pd.policy.allowed[NeighborTransitions::encode(q1, q2, q0)];
                const std::size_t pd_global_safe = static_cast<std::size_t>(std::popcount(m0))
                                                 * static_cast<std::size_t>(std::popcount(m1))
                                                 * static_cast<std::size_t>(std::popcount(m2));
                require(pd_global_safe == mono3.policy.safe_action_counts[s],
                        "PD contract maximal safe action count must match Monolithic identically!");
            }
        }
    }

    // Closed-loop simulation equivalence: PD and Monolithic must produce identical trajectories & heater effort!
    Building b_pd({21.8, 17.2, 20.4});
    Building b_mono({21.8, 17.2, 20.4});
    for (int k = 0; k < 100; ++k) {
        b_pd.step(pd.policy);
        b_mono.step(mono3.policy);
        for (std::size_t i = 0; i < 3; ++i) {
            require(std::abs(b_pd.temperatures()[i] - b_mono.temperatures()[i]) < 1e-12,
                    "PD contract and Monolithic trajectories must match identically.");
        }
    }
    require(std::abs(b_pd.mean_heater_effort() - b_mono.mean_heater_effort()) < 1e-12,
            "PD contract must achieve the exact same energy efficiency as Monolithic.");
}

} // namespace

int main() {
    try {
        test_abstraction();
        test_synthesis();
        test_room_count_input();
        test_simulation();
        test_monolithic_abstraction();
        test_monolithic_synthesis_and_simulation();
        test_neighbor_contract();
        std::cout << "Thermostat tests passed (TD contract + PD neighbor contract + monolithic).\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
