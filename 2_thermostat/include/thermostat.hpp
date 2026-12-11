#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace thermostat {

// ============================================================================
// Physical Parameters (from the temperature regulation model)
// ============================================================================

// The comfort temperature zone is [17°C, 22°C].
// We discretize this continuous range into small intervals called "bins".
// Each degree is split into 2 bins (0.5°C per bin):
//   Bin 0: [17.0, 17.5) °C
//   Bin 1: [17.5, 18.0) °C
//   ...
//   Bin 9: [21.5, 22.0] °C  (10 bins total)
inline constexpr int min_temperature = 17;
inline constexpr int max_temperature = 22;
inline constexpr int bins_per_degree = 2;
inline constexpr int bin_count = (max_temperature - min_temperature) * bins_per_degree; // 10

// Available heater control actions: off (0.0), medium (0.3), high (0.6).
// Stored as tenths (0, 3, 6) so we can do exact integer math when computing transitions.
inline constexpr std::array heater_tenths{0, 3, 6};
inline constexpr int action_count = static_cast<int>(heater_tenths.size()); // 3

// Heat transfer weights (scaled by 1000 to use whole integers):
//   neighbor_weight (alpha = 0.450) -> heat exchanged through walls with each neighbor
//   outside_weight  (beta  = 0.045) -> heat lost through windows to the outside
//   heater_weight   (gamma = 0.090) -> heat added by the radiator
inline constexpr int coefficient_scale = 1000;
inline constexpr int neighbor_weight = 450;
inline constexpr int outside_weight = 45;
inline constexpr int heater_weight = 90;

// Environmental temperatures:
//   outside_temperature: cold outdoor air at -1°C
//   heater_temperature:  radiator hot water surface at 50°C
inline constexpr int outside_temperature = -1;
inline constexpr int heater_temperature = 50;

// Helper: converts a heater action index (0, 1, 2) to its real value (0.0, 0.3, 0.6).
constexpr double heater_setting(int action) {
    return heater_tenths[action] / 10.0;
}

// ============================================================================
// Bitmask Representation (Fast Set Operations in CPU Registers)
// ============================================================================

// Instead of heavy data structures (like std::set<int>), we represent sets of
// bins using bits in a 16-bit integer (uint16_t).
//
// How it works:
//   - Bit 0 is 1 if Bin 0 is in the set
//   - Bit 1 is 1 if Bin 1 is in the set
//   ...
//   - Bit 9 is 1 if Bin 9 is in the set
//
// Checking if a bin is in the set, adding a bin, or checking if all next states
// are safe takes just one bitwise CPU instruction (AND &, OR |, XOR ^).
using BinMask = std::uint16_t;
using ActionMask = std::uint8_t;

// Creates a mask with only the bit for 'bin' turned on (1 << bin).
constexpr BinMask bin_bit(int bin) { return static_cast<BinMask>(1u << bin); }

// Creates a mask with only the bit for 'action' turned on (1 << action).
constexpr ActionMask action_bit(int action) { return static_cast<ActionMask>(1u << action); }

// Mask with all 10 comfort bins active (bits 0 to 9 set = 0x03FF = 1023 in decimal).
inline constexpr BinMask all_bins = bin_bit(bin_count) - 1;

// Special flag bit (bit 10): set if a transition can leave the safe range [17, 22] °C.
inline constexpr BinMask unsafe = bin_bit(bin_count);

// Transition table:
//   transitions[current_bin][action] -> BinMask
// For each bin and each heater setting, stores a bitmask of ALL bins the room
// could possibly land in on the next step.
using Transitions = std::array<std::array<BinMask, action_count>, bin_count>;

// The synthesized control policy:
//   - winning: mask of bins from which the room can be kept safe forever
//   - allowed[bin]: mask of which heater actions are safe to use in that bin
struct Policy {
    BinMask winning{};
    std::array<ActionMask, bin_count> allowed{};
};

// Bundle storing the abstraction table, the policy, and synthesis timing measurements.
struct Controller {
    Transitions transitions;
    Policy policy;
    double abstraction_us; // Time to build the abstraction table in microseconds
    double synthesis_us;   // Time to run the safety fixed-point loop in microseconds
};

// ============================================================================
// Function Declarations
// ============================================================================

// Converts a continuous temperature in °C to its discrete bin index (0 to 9).
// Returns std::nullopt if the temperature is outside the comfort zone [17, 22] °C.
[[nodiscard]] std::optional<int> quantize(double temperature);

// Builds the discrete abstraction table by evaluating worst-case neighbor bounds.
[[nodiscard]] Transitions build_abstraction();

// Synthesizes the safe control policy using maximal controlled invariant fixed-point iteration.
[[nodiscard]] Policy synthesize(const Transitions& transitions);

// Convenience function: builds abstraction, synthesizes policy, and records timings.
[[nodiscard]] Controller build_controller();

// Picks the safest heater setting (lowest energy among safe actions) for a measured temperature.
[[nodiscard]] std::optional<int> choose_action(const Policy& policy, double temperature);

// Calculates what percentage of the N-room building state-space is certified safe.
// Under contract theory, this is simply (local_winning_bins / 10)^N * 100%.
[[nodiscard]] double certified_percentage(const Policy& policy, std::size_t rooms);

// ============================================================================
// Approach Selection & Naive Monolithic Controller Declarations
// ============================================================================

enum class Approach {
    contract,
    neighbor_contract,
    monolithic,
};

constexpr std::string_view approach_name(Approach approach) {
    switch (approach) {
    case Approach::contract: return "contract";
    case Approach::neighbor_contract: return "neighbor";
    case Approach::monolithic: return "monolithic";
    }
    return "contract";
}

// ============================================================================
// Partially Decentralized (Neighbor-Aware) Contract Declarations — O(1) in N
// ============================================================================
//
// Each room i observes its own bin q_i and its two immediate neighbors (q_{i-1}, q_{i+1}).
// Local state space: 10 x 10 x 10 = 1,000 states (independent of N!).
// Local input space: 3 heater settings {0.0, 0.3, 0.6} -> 3,000 state-action pairs total.
// Recovers the exact maximal safe action set of the monolithic controller while scaling O(1) in N!
inline constexpr std::size_t neighbor_state_count =
    static_cast<std::size_t>(bin_count) * bin_count * bin_count; // 1,000

struct NeighborTransitions {
    std::array<std::array<BinMask, action_count>, neighbor_state_count> entries{};

    static constexpr std::size_t encode(int left_bin, int own_bin, int right_bin) {
        return static_cast<std::size_t>(left_bin) * (bin_count * bin_count)
             + static_cast<std::size_t>(own_bin) * bin_count
             + static_cast<std::size_t>(right_bin);
    }

    [[nodiscard]] constexpr std::size_t memory_bytes() const {
        return sizeof(entries);
    }
};

struct NeighborPolicy {
    BinMask winning_bins{};
    std::array<ActionMask, neighbor_state_count> allowed{};
    std::size_t fixed_point_iterations{};
    std::size_t total_safe_local_pairs{};

    [[nodiscard]] constexpr std::size_t memory_bytes() const {
        return sizeof(winning_bins) + sizeof(allowed);
    }
};

struct NeighborController {
    NeighborTransitions transitions;
    NeighborPolicy policy;
    double abstraction_us{};
    double synthesis_us{};

    [[nodiscard]] constexpr std::size_t total_memory_bytes() const {
        return transitions.memory_bytes() + policy.memory_bytes();
    }
};

[[nodiscard]] NeighborTransitions build_neighbor_abstraction();
[[nodiscard]] NeighborPolicy synthesize_neighbor_contract(const NeighborTransitions& transitions);
[[nodiscard]] NeighborController build_neighbor_controller();
[[nodiscard]] std::optional<int> choose_neighbor_action(
    const NeighborPolicy& policy, double left_temp, double own_temp, double right_temp);
[[nodiscard]] double certified_percentage(const NeighborPolicy& policy, std::size_t rooms);
[[nodiscard]] double average_safe_actions_per_room(const NeighborPolicy& policy);

// Default safety cap for explicit monolithic abstraction/synthesis.
// Each global state-action entry occupies 4 bytes (packed uint32_t):
//   N = 3 ->      27,000 pairs ->   108 KB
//   N = 4 ->     810,000 pairs ->  3.24 MB
//   N = 5 ->  24,300,000 pairs ->  97.2 MB
//   N = 6 -> 729,000,000 pairs ->  2.92 GB
inline constexpr std::size_t monolithic_max_rooms = 5;
inline constexpr std::size_t monolithic_hard_max_rooms = 6; // 5 bits/room * 6 + 1 unsafe bit = 31 bits
inline constexpr std::uint32_t monolithic_unsafe_bit = 1u << 31;
inline constexpr std::uint16_t monolithic_invalid_action = 0xFFFFu;

struct MonolithicComplexity {
    std::size_t rooms{};
    std::uint64_t states{};                  // 10^N (0 if overflowed uint64_t)
    std::uint64_t actions{};                 // 3^N  (0 if overflowed uint64_t)
    std::uint64_t state_action_pairs{};      // 30^N (0 if overflowed uint64_t)
    std::uint64_t transition_table_bytes{};  // 4 * 30^N (0 if overflowed)
    std::uint64_t policy_bytes{};            // 5 * 10^N (0 if overflowed)
    bool overflow{};
    bool feasible_default{};
};

[[nodiscard]] MonolithicComplexity estimate_monolithic_complexity(std::size_t rooms);

// Explicit monolithic symbolic transition table over Q x U = {0..9}^N x {0,1,2}^N.
// Each entry packs the N-dimensional successor hyper-box [l_0, r_0] x ... x [l_{N-1}, r_{N-1}]:
//   - Bit 31: 1 if any room can exit [17, 22] C (unsafe transition)
//   - Bits [5*i .. 5*i+3]: first successor bin l_i in [0, 9]
//   - Bit  [5*i+4]:        span flag (r_i - l_i in {0, 1})
struct MonolithicTransitions {
    std::size_t rooms{};
    std::size_t state_count{};
    std::size_t action_count_global{};
    std::vector<std::uint32_t> entries;

    [[nodiscard]] std::size_t memory_bytes() const {
        return entries.size() * sizeof(std::uint32_t);
    }
};

// Synthesized centralized monolithic safety policy over all 10^N global states.
struct MonolithicPolicy {
    std::size_t rooms{};
    std::size_t state_count{};
    std::size_t action_count_global{};
    std::size_t winning_count{};
    std::size_t fixed_point_iterations{};
    std::uint64_t total_safe_state_action_pairs{};
    std::vector<std::uint8_t> winning;              // 1 if state s is in R*, else 0
    std::vector<std::uint16_t> best_action;         // minimum-energy safe global action index
    std::vector<std::uint16_t> safe_action_counts;  // exact number of certified safe actions in state s

    [[nodiscard]] std::size_t memory_bytes() const {
        return winning.size() * sizeof(std::uint8_t)
             + best_action.size() * sizeof(std::uint16_t)
             + safe_action_counts.size() * sizeof(std::uint16_t);
    }
};

// Bundle storing the monolithic abstraction, policy, and timing measurements.
struct MonolithicController {
    MonolithicTransitions transitions;
    MonolithicPolicy policy;
    double abstraction_us{};
    double synthesis_us{};

    [[nodiscard]] std::size_t total_memory_bytes() const {
        return transitions.memory_bytes() + policy.memory_bytes();
    }
};

// Encodes an N-room temperature vector into its global base-10 discrete state index in [0, 10^N - 1].
[[nodiscard]] std::optional<std::size_t> encode_global_state(std::span<const double> temperatures);

// Decodes a global action index in [0, 3^N - 1] into per-room action indices in {0, 1, 2}.
[[nodiscard]] std::vector<int> decode_global_action(std::size_t action_index, std::size_t rooms);

// Builds the explicit N-dimensional monolithic abstraction table (size 10^N x 3^N).
// Optional cancel flag & progress pointer (0.0..1.0) support responsive background execution.
[[nodiscard]] MonolithicTransitions build_monolithic_abstraction(
    std::size_t rooms,
    std::size_t max_rooms = monolithic_max_rooms,
    const std::atomic<bool>* cancel = nullptr,
    std::atomic<double>* progress = nullptr);

// Synthesizes the maximal controlled invariant monolithic policy via global fixed-point iteration.
[[nodiscard]] MonolithicPolicy synthesize_monolithic(
    const MonolithicTransitions& transitions,
    const std::atomic<bool>* cancel = nullptr,
    std::atomic<double>* progress = nullptr);

// Convenience function: builds monolithic abstraction, synthesizes policy, and records timings.
[[nodiscard]] MonolithicController build_monolithic_controller(
    std::size_t rooms,
    std::size_t max_rooms = monolithic_max_rooms,
    const std::atomic<bool>* cancel = nullptr,
    std::atomic<double>* progress = nullptr);

// Looks up the centralized minimum-energy safe action vector for the current global temperatures.
[[nodiscard]] std::optional<std::vector<int>> choose_monolithic_actions(
    const MonolithicPolicy& policy, std::span<const double> temperatures);

// Percentage of global 10^N states certified safe by the monolithic policy.
[[nodiscard]] double certified_percentage(const MonolithicPolicy& policy);

// Average number of certified safe global action vectors per winning state.
[[nodiscard]] double average_safe_actions_per_state(const MonolithicPolicy& policy);

// ============================================================================
// Building Simulation Class
// ============================================================================

// Simulates the physical circular building with N rooms in continuous temperature.
// Uses double-buffering so that all rooms update simultaneously based on the same snapshot.
class Building {
public:
    explicit Building(std::vector<double> initial);

    // Current temperatures of all rooms.
    [[nodiscard]] std::span<const double> temperatures() const { return current_; }

    // Last heater action index applied to each room (empty before first step).
    [[nodiscard]] std::span<const int> last_actions() const { return last_actions_; }

    // Number of simulation steps completed.
    [[nodiscard]] std::size_t tick() const { return tick_; }

    // Mean heater setting u_i in [0.0, 0.6] averaged over all rooms and all completed ticks.
    [[nodiscard]] double mean_heater_effort() const;

    // Advances the building by one simulation step using the contract-based decentralized policy.
    void step(const Policy& policy);

    // Advances the building by one simulation step using the neighbor-aware (PD) contract policy.
    void step(const NeighborPolicy& policy);

    // Advances the building by one simulation step using the centralized monolithic policy.
    void step(const MonolithicPolicy& policy);

private:
    std::vector<double> current_; // Temperatures at time k
    std::vector<double> next_;    // Temperatures at time k + 1
    std::vector<int> last_actions_;
    double cumulative_heater_effort_{};
    std::size_t tick_{};
};

} // namespace thermostat
