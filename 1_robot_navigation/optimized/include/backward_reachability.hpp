#pragma once

#include "product_automaton.hpp"
#include <functional>

namespace solver {

// Backward reachability solver operating on the full 1.5M state space.
// Supports multi-core parallelization via OpenMP (#if defined(_OPENMP)) or sequential execution.
int solve_reachability_backward_cpp(
    std::vector<float>&              V,
    std::vector<uint8_t>&            ctrl,
    const ::grid::RegionConfig&      regions,
    const ::grid::AbstractionTables& tables,
    std::function<void(int, float)>  callback = nullptr,
    bool                             use_parallel = true,
    std::function<bool()>            cancelled = {});

// Saves the synthesized value function and controller policy to a binary file.
bool save_controller_binary(const char*                  file_path,
                            const std::vector<float>&   V,
                            const std::vector<uint8_t>& ctrl,
                            const ::grid::RegionConfig& regions = {});

// Loads a previously computed controller from a binary file.
bool load_controller_binary(const char*             file_path,
                            std::vector<float>&    V,
                            std::vector<uint8_t>&  ctrl,
                            const ::grid::RegionConfig& regions = {});

} // namespace solver
