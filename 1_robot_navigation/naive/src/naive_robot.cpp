#include "naive_robot.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace naive {
Grid::Grid(int x, int y, int theta)
    : nx(x), ny(y), ntheta(theta), dx(0), dy(0), dtheta(0) {
    if (x <= 0 || y <= 0 || theta <= 0 ||
        static_cast<int64_t>(x) * y > (std::numeric_limits<int>::max() / MEMORY_COUNT) / theta) {
        throw std::invalid_argument("Grid dimensions are invalid or exceed the index range");
    }
    dx = 10.0 / x;
    dy = 10.0 / y;
    dtheta = 2.0 * PI / theta;
}
int Grid::cells() const noexcept { return nx * ny * ntheta; }
int Grid::index(int x, int y, int heading) const noexcept {
    return (x * ny + y) * ntheta + heading;
}
std::array<int, 3> Grid::coordinates(int cell) const noexcept {
    return {cell / (ny * ntheta), (cell / ntheta) % ny, cell % ntheta};
}
int Grid::quantize(const State& state) const noexcept {
    double theta = state.theta;
    while (theta > PI) theta -= 2.0 * PI;
    while (theta < -PI) theta += 2.0 * PI;
    return index(std::clamp(static_cast<int>(std::floor(state.x / dx)), 0, nx - 1),
                 std::clamp(static_cast<int>(std::floor(state.y / dy)), 0, ny - 1),
                 std::clamp(static_cast<int>(std::floor((theta + PI) / dtheta)), 0, ntheta - 1));
}
ReachableBox reachable_box(const Grid& grid, int cell, int input) {
    const auto coordinate = grid.coordinates(cell);
    const auto u = CONTROLS.at(input);
    const double theta = -PI + (coordinate[2] + 0.5) * grid.dtheta;
    // Bounded-derivative enclosure, tau = 1 and eta = 0.05 (paper section 1.1.3).
    // No coordinate result is saved or reused for another cell/input pair.
    const double rho_x = 0.5 * (grid.dx + std::abs(u.v) * grid.dtheta) + 0.5 * 0.1;
    const double rho_y = 0.5 * (grid.dy + std::abs(u.v) * grid.dtheta) + 0.5 * 0.1;
    const double rho_theta = 0.5 * grid.dtheta + 0.5 * 0.1;
    const double x = (coordinate[0] + 0.5) * grid.dx + u.v * std::cos(theta);
    const double y = (coordinate[1] + 0.5) * grid.dy + u.v * std::sin(theta);
    return {x - rho_x, x + rho_x, y - rho_y, y + rho_y,
            theta + u.omega - rho_theta, theta + u.omega + rho_theta};
}
std::vector<int> compute_successors(const Grid& grid, int cell, int input) {
    auto box = reachable_box(grid, cell, input);
    std::vector<int> result;
    // Equivalent to an explicit outside sink that can never be winning.
    if (box.x0 < 0.0 || box.x1 > 10.0 || box.y0 < 0.0 || box.y1 > 10.0) return result;
    if (box.theta0 < -PI && box.theta1 >= -PI) {
        box.theta0 += 2.0 * PI;
    } else if (box.theta0 < -PI && box.theta1 < -PI) {
        box.theta0 += 2.0 * PI;
        box.theta1 += 2.0 * PI;
    } else if (box.theta1 > PI && box.theta0 <= PI) {
        box.theta1 -= 2.0 * PI;
    } else if (box.theta1 > PI && box.theta0 > PI) {
        box.theta0 -= 2.0 * PI;
        box.theta1 -= 2.0 * PI;
    }
    const int first_x = std::clamp(static_cast<int>(std::floor(box.x0 / grid.dx)), 0, grid.nx - 1);
    const int last_x = std::clamp(static_cast<int>(std::ceil(box.x1 / grid.dx)) - 1, 0, grid.nx - 1);
    const int first_y = std::clamp(static_cast<int>(std::floor(box.y0 / grid.dy)), 0, grid.ny - 1);
    const int last_y = std::clamp(static_cast<int>(std::ceil(box.y1 / grid.dy)) - 1, 0, grid.ny - 1);
    const int first_theta = static_cast<int>(std::floor((box.theta0 + PI) / grid.dtheta));
    const int last_theta = static_cast<int>(std::ceil((box.theta1 + PI) / grid.dtheta)) - 1;
    const int heading_count = (last_theta - first_theta + grid.ntheta) % grid.ntheta + 1;
    for (int x = first_x; x <= last_x; ++x) {
        for (int y = first_y; y <= last_y; ++y) {
            for (int offset = 0; offset < heading_count; ++offset) {
                result.push_back(grid.index(x, y, (first_theta + offset) % grid.ntheta));
            }
        }
    }
    return result;
}
std::vector<int> observations(const Grid& grid, int cell, const Regions& regions) {
    const auto coordinate = grid.coordinates(cell);
    const double x0 = coordinate[0] * grid.dx;
    const double x1 = x0 + grid.dx;
    const double y0 = coordinate[1] * grid.dy;
    const double y1 = y0 + grid.dy;
    std::vector<int> result;
    bool contained_in_region = false;
    for (int i = 0; i < 4; ++i) {
        const auto& region = regions.rectangles[i];
        if (x0 > region.x1 || x1 < region.x0 || y0 > region.y1 || y1 < region.y0) continue;
        if (i == 3) return {5};
        result.push_back(i + 2);
        if (x0 >= region.x0 && x1 <= region.x1 && y0 >= region.y0 && y1 <= region.y1) {
            contained_in_region = true;
        }
    }
    if (!contained_in_region) result.insert(result.begin(), 1);
    return result;
}
int point_observation(const State& state, const Regions& regions) noexcept {
    for (int i : {3, 0, 1, 2}) {
        const auto& region = regions.rectangles[i];
        if (state.x >= region.x0 && state.x <= region.x1 &&
            state.y >= region.y0 && state.y <= region.y1) return i + 2;
    }
    return 1;
}
int transition(int memory, int observation) noexcept {
    // The DFA is part of the specification, not a solver optimization.
    switch (memory) {
        case 1:
            if (observation == 2) return 2;
            if (observation == 3) return 3;
            if (observation == 5) return 5;
            return 1;
        case 2:
            if (observation == 3 || observation == 5) return 5;
            if (observation == 4) return 4;
            return 2;
        case 3:
            if (observation == 2 || observation == 5) return 5;
            if (observation == 4) return 4;
            return 3;
        case 4: return 4;
        default: return 5;
    }
}
State step(const State& state, const Control& control) noexcept {
    double theta = state.theta + control.omega;
    while (theta > PI) theta -= 2.0 * PI;
    while (theta < -PI) theta += 2.0 * PI;
    return {state.x + control.v * std::cos(state.theta),
            state.y + control.v * std::sin(state.theta), theta};
}
TransitionSystem build_abstraction(const Grid& grid) {
    TransitionSystem result{grid, {}};
    result.successors.resize(grid.cells());
    for (int cell = 0; cell < grid.cells(); ++cell) {
        result.successors[cell].resize(INPUT_COUNT);
        for (int input = 0; input < INPUT_COUNT; ++input) {
            result.successors[cell][input] = compute_successors(grid, cell, input);
        }
    }
    return result;
}
Solution solve(const TransitionSystem& system, const Regions& regions, int max_iterations) {
    const int count = system.grid.cells();
    Solution result;
    result.values.assign(MEMORY_COUNT * count, INF);
    result.controls.assign(MEMORY_COUNT * count, 0);
    std::vector<uint8_t> target(MEMORY_COUNT * count, 0);
    for (int cell = 0; cell < count; ++cell) {
        const int accepting_state = 3 * count + cell;
        target[accepting_state] = 1;
        result.values[accepting_state] = 0;
    }
    std::vector<uint8_t> winning = target;
    for (int iteration = 1; iteration <= max_iterations; ++iteration) {
        std::vector<uint8_t> next_winning = target;
        // Direct Pre(R_k) computation over the entire product, including
        // previously winning states and the accepting/rejecting DFA layers.
        for (int memory = 1; memory <= MEMORY_COUNT; ++memory) {
            for (int cell = 0; cell < count; ++cell) {
                const auto current_labels = observations(system.grid, cell, regions);
                if (current_labels == std::vector<int>{5}) continue;
                const int state = (memory - 1) * count + cell;
                for (int input = 0; input < INPUT_COUNT; ++input) {
                    const auto& successors = system.successors[cell][input];
                    if (successors.empty()) continue;
                    bool all_winning = true;
                    for (int successor : successors) {
                        // Re-evaluate geometry and construct a label list every time.
                        for (int label : observations(system.grid, successor, regions)) {
                            const int next_memory = transition(memory, label);
                            const int next_state = (next_memory - 1) * count + successor;
                            if (!winning[next_state]) {
                                all_winning = false;
                                break;
                            }
                        }
                        if (!all_winning) break;
                    }
                    if (all_winning) {
                        next_winning[state] = 1;
                        if (!winning[state]) {
                            result.values[state] = static_cast<float>(iteration);
                            result.controls[state] = static_cast<uint8_t>(input + 1);
                        }
                        break;
                    }
                }
            }
        }
        result.iterations = iteration;
        if (next_winning == winning) {
            result.converged = true;
            return result;
        }
        winning = std::move(next_winning);
    }
    return result;
}
} // namespace naive
