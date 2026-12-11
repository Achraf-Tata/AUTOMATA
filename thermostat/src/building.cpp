#include "thermostat.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace thermostat {

// Constructs the physical building simulator.
// Checks the mathematical hypotheses required by the contract framework:
//   1. Ring topology requires at least 3 rooms (so each room has 2 distinct neighbors).
//   2. All initial temperatures must start inside the comfort zone [17, 22] °C.
Building::Building(std::vector<double> initial) : current_(std::move(initial)) {
    if (current_.size() < 3) {
        throw std::invalid_argument("A circular building needs at least three rooms.");
    }
    if (!std::all_of(current_.begin(), current_.end(), [](double value) {
            return quantize(value).has_value();
        })) {
        throw std::invalid_argument("Initial temperatures must be in [17, 22] C.");
    }
    next_.resize(current_.size());
    last_actions_.resize(current_.size(), 0);
}

double Building::mean_heater_effort() const {
    if (tick_ == 0 || current_.empty()) {
        return 0.0;
    }
    return cumulative_heater_effort_ / (static_cast<double>(tick_) * static_cast<double>(current_.size()));
}

// Advances the entire building by one simulation step using the contract-based decentralized policy.
void Building::step(const Policy& policy) {
    const std::size_t count = current_.size();
    constexpr double alpha = static_cast<double>(neighbor_weight) / coefficient_scale; // 0.450
    constexpr double beta = static_cast<double>(outside_weight) / coefficient_scale;   // 0.045
    constexpr double gamma = static_cast<double>(heater_weight) / coefficient_scale;  // 0.090

    double step_effort = 0.0;
    for (std::size_t room = 0; room < count; ++room) {
        // Decentralized control: each room chooses its heater based ONLY on its OWN temperature!
        const auto action = choose_action(policy, current_[room]);
        if (!action) {
            throw std::runtime_error("The controller has no action for the current cell.");
        }
        last_actions_[room] = *action;
        const double u = heater_setting(*action);
        step_effort += u;

        const std::size_t left = (room == 0) ? count - 1 : room - 1;
        const std::size_t right = (room + 1 == count) ? 0 : room + 1;
        const double own = current_[room];

        next_[room] = own + alpha * (current_[left] + current_[right] - 2.0 * own)
                      + beta * (outside_temperature - own)
                      + gamma * (heater_temperature - own) * u;

        if (!(min_temperature <= next_[room] && next_[room] <= max_temperature)) {
            throw std::runtime_error("A room left the comfort zone.");
        }
    }

    current_.swap(next_);
    cumulative_heater_effort_ += step_effort;
    ++tick_;
}

// Advances the entire building by one simulation step using the neighbor-aware (PD) contract policy.
void Building::step(const NeighborPolicy& policy) {
    const std::size_t count = current_.size();
    constexpr double alpha = static_cast<double>(neighbor_weight) / coefficient_scale; // 0.450
    constexpr double beta = static_cast<double>(outside_weight) / coefficient_scale;   // 0.045
    constexpr double gamma = static_cast<double>(heater_weight) / coefficient_scale;  // 0.090

    double step_effort = 0.0;
    for (std::size_t room = 0; room < count; ++room) {
        const std::size_t left = (room == 0) ? count - 1 : room - 1;
        const std::size_t right = (room + 1 == count) ? 0 : room + 1;
        const double own = current_[room];

        // Partially decentralized control: room i observes only (T_{i-1}, T_i, T_{i+1})!
        const auto action = choose_neighbor_action(policy, current_[left], own, current_[right]);
        if (!action) {
            throw std::runtime_error("The neighbor-aware contract controller has no safe action.");
        }
        last_actions_[room] = *action;
        const double u = heater_setting(*action);
        step_effort += u;

        next_[room] = own + alpha * (current_[left] + current_[right] - 2.0 * own)
                      + beta * (outside_temperature - own)
                      + gamma * (heater_temperature - own) * u;

        if (!(min_temperature <= next_[room] && next_[room] <= max_temperature)) {
            throw std::runtime_error("A room left the comfort zone.");
        }
    }

    current_.swap(next_);
    cumulative_heater_effort_ += step_effort;
    ++tick_;
}

// Advances the entire building by one simulation step using the centralized monolithic policy.
void Building::step(const MonolithicPolicy& policy) {
    const std::size_t count = current_.size();
    if (count != policy.rooms) {
        throw std::invalid_argument("Monolithic policy room count does not match building size.");
    }

    // Centralized control: observe ALL N room temperatures simultaneously to select u = (u_0, ..., u_{N-1}).
    const auto actions = choose_monolithic_actions(policy, current_);
    if (!actions) {
        throw std::runtime_error("The monolithic controller has no safe action for the current global state.");
    }

    constexpr double alpha = static_cast<double>(neighbor_weight) / coefficient_scale; // 0.450
    constexpr double beta = static_cast<double>(outside_weight) / coefficient_scale;   // 0.045
    constexpr double gamma = static_cast<double>(heater_weight) / coefficient_scale;  // 0.090

    double step_effort = 0.0;
    for (std::size_t room = 0; room < count; ++room) {
        const int action = (*actions)[room];
        last_actions_[room] = action;
        const double u = heater_setting(action);
        step_effort += u;

        const std::size_t left = (room == 0) ? count - 1 : room - 1;
        const std::size_t right = (room + 1 == count) ? 0 : room + 1;
        const double own = current_[room];

        next_[room] = own + alpha * (current_[left] + current_[right] - 2.0 * own)
                      + beta * (outside_temperature - own)
                      + gamma * (heater_temperature - own) * u;

        if (!(min_temperature <= next_[room] && next_[room] <= max_temperature)) {
            throw std::runtime_error("A room left the comfort zone.");
        }
    }

    current_.swap(next_);
    cumulative_heater_effort_ += step_effort;
    ++tick_;
}

} // namespace thermostat
