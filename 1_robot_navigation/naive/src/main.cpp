#include "naive_robot.hpp"
#include <cmath>
#include <exception>
#include <iostream>

int main() {
    try {
        const auto system = naive::build_abstraction();
        const naive::Regions regions;
        const auto result = naive::solve(system, regions);
        if (!result.converged) {
            std::cerr << "Synthesis did not reach a fixed point.\n";
            return 2;
        }
        naive::State state{1.0, 2.0, 0.0};
        int memory = 1;
        for (int step = 0; step <= 200; ++step) {
            if (!std::isfinite(state.x) || !std::isfinite(state.y) ||
                state.x < 0 || state.x > 10 || state.y < 0 || state.y > 10) break;
            const int label = naive::point_observation(state, regions);
            if (label == 5) break;
            memory = naive::transition(memory, label);
            if (memory == 4) {
                std::cout << "Grid: 100 x 100 x 30; inputs: 15; mission states: 5\n"
                          << "Fixed point: " << result.iterations << " iterations\n"
                          << "Simulation: " << step << " steps; GoalReached\n";
                return 0;
            }
            if (memory == 5 || step == 200) break;
            const int product_state = (memory - 1) * system.grid.cells() + system.grid.quantize(state);
            const int input = result.controls[product_state];
            if (input < 1 || input > naive::INPUT_COUNT) break;
            state = naive::step(state, naive::CONTROLS[input - 1]);
        }
        std::cerr << "Simulation: MissionFailed\n";
        return 2;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
