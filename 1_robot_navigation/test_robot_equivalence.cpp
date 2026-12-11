#include "naive_robot.hpp"
#include "backward_reachability.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}
naive::Regions convert(const grid::RegionConfig& r) {
    return {{{{r.r1_x0, r.r1_x1, r.r1_y0, r.r1_y1},
              {r.r2_x0, r.r2_x1, r.r2_y0, r.r2_y1},
              {r.r3_x0, r.r3_x1, r.r3_y0, r.r3_y1},
              {r.r4_x0, r.r4_x1, r.r4_y0, r.r4_y1}}}};
}
void check_observations(const grid::RegionConfig& regions) {
    const naive::Grid g;
    const auto ordinary_regions = convert(regions);
    for (int x = 0; x < grid::NX; ++x) {
        for (int y = 0; y < grid::NY; ++y) {
            uint8_t ordinary = 0;
            for (int label : naive::observations(g, g.index(x, y, 0), ordinary_regions)) ordinary |= 1u << (label - 1);
            const double x0 = x * grid::DX, y0 = y * grid::DY;
            require(ordinary == grid::get_cell_observation_mask(x0, x0 + grid::DX, y0, y0 + grid::DY, regions),
                    "Observation lists and masks differ");
        }
    }
}
void check_successors() {
    const naive::Grid g;
    const auto tables = grid::precompute_abstraction_tables();
    for (int x : {0, 1, 29, 50, 98, 99}) {
        for (int y : {0, 1, 29, 50, 98, 99}) {
            for (int heading = 0; heading < grid::NTHETA; ++heading) {
                for (int input = 0; input < 15; ++input) {
                    const auto actual = naive::compute_successors(g, g.index(x, y, heading), input);
                    std::vector<int> expected;
                    if (tables.get_valid1(x, heading, input) && tables.get_valid2(y, heading, input)) {
                        const int first = tables.get_c3_min(heading, input);
                        const int count = (tables.get_c3_max(heading, input) - first + grid::NTHETA) % grid::NTHETA + 1;
                        for (int sx = tables.get_c1_min(x, heading, input); sx <= tables.get_c1_max(x, heading, input); ++sx) {
                            for (int sy = tables.get_c2_min(y, heading, input); sy <= tables.get_c2_max(y, heading, input); ++sy) {
                                for (int offset = 0; offset < count; ++offset) {
                                    expected.push_back(grid::flat_index(sx, sy, (first + offset) % grid::NTHETA));
                                }
                            }
                        }
                    }
                    require(actual == expected, "Naive and optimized successors differ");
                }
            }
        }
    }
}
void check_predecessor_quantifiers() {
    // A small independently specified game checks universal successors,
    // mission memory, rank assignment, and rejection of empty inputs.
    const naive::Grid g(4, 1, 1);
    naive::TransitionSystem system{g, std::vector<std::vector<std::vector<int>>>(4,
        std::vector<std::vector<int>>(naive::INPUT_COUNT))};
    system.successors[0][0] = {3};
    system.successors[1][0] = {0};
    system.successors[2][0] = {0, 2}; // One good successor is insufficient.
    system.successors[3][0] = {3};
    naive::Regions r{{{{-1, 3, -1, 11}, {20, 21, 20, 21},
                       {7, 11, -1, 11}, {30, 31, 30, 31}}}};
    const auto result = naive::solve(system, r);
    require(result.converged, "Small reachability game did not converge");
    require(result.values[4] == 1 && result.controls[4] == 1, "Visited-waypoint state should reach goal in one step");
    require(result.values[1] == 2, "Initial memory should require visiting the waypoint before the goal");
    require(result.values[2] == naive::INF && result.controls[2] == 0,
            "A possible losing successor was ignored");
    require(result.values[0] == naive::INF, "Reaching the goal without waypoint memory was accepted");
    for (int cell = 0; cell < 4; ++cell) {
        require(result.values[12 + cell] == 0 && result.controls[12 + cell] == 0, "Accepting state initialization changed");
        require(result.values[16 + cell] == naive::INF, "Rejecting memory was declared winning");
    }
    system.successors[1][0].clear();
    require(naive::solve(system, r).values[1] == naive::INF, "An empty input was accepted by vacuous truth");
    require(!naive::solve(system, r, 1).converged, "An iteration-limited result was declared complete");
}
} // namespace

int main() {
    try {
        const naive::Grid g;
        require(g.cells() == grid::TOTAL_SPATIAL_CELLS, "Grid sizes differ");
        for (int input = 0; input < 15; ++input) {
            require(naive::CONTROLS[input].v == unicycle::ALL_CONTROLS[input].v &&
                    naive::CONTROLS[input].omega == unicycle::ALL_CONTROLS[input].w, "Control samples differ");
        }
        for (int memory = 1; memory <= 5; ++memory) {
            for (int label = 1; label <= 5; ++label) {
                require(naive::transition(memory, label) == automaton::dfa_transition(memory, label), "DFA specifications differ");
            }
        }
        for (double theta : {-4 * naive::PI, -naive::PI, -naive::PI + 0.001, 0.0, naive::PI, 4 * naive::PI}) {
            const auto c = grid::quantize({1.0, 2.0, theta});
            require(g.quantize({1.0, 2.0, theta}) == grid::flat_index(c), "Cyclic quantization differs");
        }
        grid::RegionConfig regions;
        check_observations(regions);
        regions.r1_x0 += 0.03; regions.r1_x1 += 0.03;
        regions.r4_x0 += 0.04; regions.r4_x1 += 0.04;
        check_observations(regions);
        regions = {};
        regions.r1_x0 = 1.01; regions.r1_x1 = 1.04; regions.r1_y0 = 1.01; regions.r1_y1 = 1.04;
        regions.r2_x0 = 1.06; regions.r2_x1 = 1.09; regions.r2_y0 = 1.06; regions.r2_y1 = 1.09;
        check_observations(regions);
        require(grid::get_cell_observation_mask(1.0, 1.1, 1.0, 1.1, regions) == 7,
                "Two possible waypoints in one cell were not retained");
        check_successors();
        check_predecessor_quantifiers();
        std::cout << "Model, DFA, observation, successor, and predecessor checks passed.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
