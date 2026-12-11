#pragma once

#include <array>
#include <cmath>

namespace unicycle {

using namespace std;

struct State {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
};

struct Control {
    double v = 0.0;
    double w = 0.0;
};

inline constexpr array<Control, 15> ALL_CONTROLS = {{
    {0.25,  -1.0}, {0.625, -1.0}, {1.0,   -1.0},
    {0.25,  -0.5}, {0.625, -0.5}, {1.0,   -0.5},
    {0.25,   0.0}, {0.625,  0.0}, {1.0,    0.0},
    {0.25,   0.5}, {0.625,  0.5}, {1.0,    0.5},
    {0.25,   1.0}, {0.625,  1.0}, {1.0,    1.0}
}};

inline double wrap_angle(double a) noexcept {
    while (a >  3.14159265358979323846) a -= 2.0 * 3.14159265358979323846;
    while (a < -3.14159265358979323846) a += 2.0 * 3.14159265358979323846;
    return a;
}

inline State step(const State& s, const Control& u,
                  const array<double, 3>& noise,
                  double dt = 1.0) noexcept {
    return {
        s.x     + dt * u.v * cos(s.theta) + dt * noise[0],
        s.y     + dt * u.v * sin(s.theta) + dt * noise[1],
        wrap_angle(s.theta + dt * u.w     + dt * noise[2])
    };
}

} // namespace unicycle
