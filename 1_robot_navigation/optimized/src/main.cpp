#include "simulation_engine.hpp"
#include "backward_reachability.hpp"
#include <iostream>

int main() {
    robot_nav::AppState app;
    robot_nav::init_app_state(app);
    app.abs_tables = grid::precompute_abstraction_tables();
    app.abs_tables_ready = true;
    app.V = automaton::init_value_function();
    app.ctrl = automaton::init_controller();
    const int iterations = solver::solve_reachability_backward_cpp(
        app.V, app.ctrl, app.regions, app.abs_tables, nullptr, app.use_parallel);
    if (iterations < 0 || iterations >= 100) {
        std::cerr << "Synthesis did not reach a fixed point.\n";
        return 2;
    }
    app.controller_ready = true;
    app.sim_with_noise = false;
    robot_nav::engine::run_simulation(app);
    const bool accepted = app.last_status == robot_nav::RunStatus::GoalReached;
    std::cout << "Grid: 100 x 100 x 30; inputs: 15; mission states: 5\n"
              << "Fixed point: " << iterations << " iterations\n"
              << "Simulation: " << app.sim_step << " steps; "
              << (accepted ? "GoalReached" : "MissionFailed") << '\n';
    return accepted ? 0 : 2;
}
