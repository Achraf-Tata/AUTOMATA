#pragma once

#include "grid_quantizer.hpp"
#include <cstdint>
#include <vector>

namespace automaton {

using namespace std;
using namespace grid;

inline constexpr int NDFA = 5;
inline constexpr int NCELLS = TOTAL_SPATIAL_CELLS;
inline constexpr int NTOTAL = NDFA * TOTAL_SPATIAL_CELLS;
inline constexpr float INF = 1e9f;

int dfa_transition(int current_state, int observation_label) noexcept;
vector<float> init_value_function();
vector<uint8_t> init_controller();

inline int product_index(int automaton_state, int cell_flat) noexcept {
    return (automaton_state - 1) * TOTAL_SPATIAL_CELLS + cell_flat;
}

} // namespace automaton
