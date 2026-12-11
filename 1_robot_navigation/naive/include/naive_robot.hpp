#pragma once
#include <array>
#include <cstdint>
#include <vector>

namespace naive {
inline constexpr double PI = 3.14159265358979323846;
inline constexpr float INF = 1e9f;
inline constexpr int INPUT_COUNT = 15;
inline constexpr int MEMORY_COUNT = 5;
struct State { double x, y, theta; };
struct Control { double v, omega; };
inline constexpr std::array<Control, INPUT_COUNT> CONTROLS{{
    {0.25, -1.0}, {0.625, -1.0}, {1.0, -1.0},
    {0.25, -0.5}, {0.625, -0.5}, {1.0, -0.5},
    {0.25, 0.0}, {0.625, 0.0}, {1.0, 0.0},
    {0.25, 0.5}, {0.625, 0.5}, {1.0, 0.5},
    {0.25, 1.0}, {0.625, 1.0}, {1.0, 1.0}
}};
struct Rectangle { double x0, x1, y0, y1; };
struct Regions {
    std::array<Rectangle, 4> rectangles{{
        {4.0, 5.0, 8.5, 9.5}, {8.5, 9.5, 2.0, 3.0},
        {2.0, 3.0, 0.5, 1.5}, {3.0, 7.0, 3.0, 7.0}
    }};
};
struct Grid {
    int nx, ny, ntheta;
    double dx, dy, dtheta;
    explicit Grid(int nx = 100, int ny = 100, int ntheta = 30);
    int cells() const noexcept;
    int index(int x, int y, int heading) const noexcept;
    std::array<int, 3> coordinates(int cell) const noexcept;
    int quantize(const State& state) const noexcept;
};
// Full three-dimensional reachable box, recomputed for every cell/input pair.
struct ReachableBox { double x0, x1, y0, y1, theta0, theta1; };
ReachableBox reachable_box(const Grid& grid, int cell, int input);
std::vector<int> compute_successors(const Grid& grid, int cell, int input);
// Ordinary lists of observations: no masks and no label cache.
std::vector<int> observations(const Grid& grid, int cell, const Regions& regions);
int point_observation(const State& state, const Regions& regions) noexcept;
int transition(int memory, int observation) noexcept;
State step(const State& state, const Control& control) noexcept;
struct TransitionSystem {
    Grid grid;
    std::vector<std::vector<std::vector<int>>> successors;
};
TransitionSystem build_abstraction(const Grid& grid = Grid{});
struct Solution {
    std::vector<float> values;
    std::vector<uint8_t> controls;
    int iterations = 0;
    bool converged = false;
};
// Paper Algorithm 2: R_0 = Q_a; R_{k+1} = Q_a union Pre(R_k).
// Finite sets use ordinary unpacked 0/1 membership arrays.
Solution solve(const TransitionSystem& system, const Regions& regions = Regions{},
               int max_iterations = 100);
} // namespace naive
