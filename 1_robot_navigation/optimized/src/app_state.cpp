#include "app_state.hpp"

namespace robot_nav {

using namespace std;
using enum RunStatus;

// Displays an alert modal with details on why simulation stopped or warning occurred
void AppState::trigger_alert(const string& title,
                             const string& what,
                             const string& why,
                             const string& recommendation)
{
    alert_title = title;
    alert_what = what;
    alert_why = why;
    alert_recommendation = recommendation;
    show_alert_modal = true;
}

// Marks the arena geometry as changed by the user (dragging/resizing regions)
void mark_arena_modified(AppState& app) {
    app.arena_modified = true;
    app.controller_ready = false;
    app.sim_running = false;
}

// Resets the robot state back to its initial start pose and clears the drawn trajectory
void reset_simulation(AppState& app) {
    app.sim_running = false;
    app.sim_paused = false;
    app.sim_step = 0;
    app.sim_dfa_state = 1; // Return DFA to initial state q1
    app.sim_robot_pos = app.robot_start;
    app.active_trajectory.clear();
    app.active_trajectory.push_back(app.robot_start);
    app.has_run_result = false;
    app.last_status = Idle;
    app.final_state = app.robot_start;
    app.final_step = 0;
}

// Sets up default arena configuration, benchmark coordinates, and initial robot pose
void init_app_state(AppState& app) {
    app.regions = RegionConfig{};
    app.initial_regions = app.regions;
    app.arena_modified = false;

    // Default robot starting pose: (x = 1.0 m, y = 2.0 m, theta = 0 rad)
    app.robot_start = {1.0, 2.0, 0.0};
    app.sim_robot_pos = app.robot_start;
    app.active_trajectory.clear();
    app.active_trajectory.push_back(app.robot_start);

    // Initial simulation telemetry
    app.sim_running = false;
    app.sim_paused = false;
    app.sim_step = 0;
    app.sim_max_steps = 200;
    app.sim_with_noise = true;
    app.sim_dfa_state = 1;
    app.anim_speed = 15.0f;

    // Clean idle results
    app.has_run_result = false;
    app.last_status = Idle;
    app.final_state = app.robot_start;
    app.final_step = 0;

    // Synthesis clean state
    app.solving = false;
    app.solve_iterations = 0;
    app.solve_progress = 0.0f;
    app.solve_changes = 0;
    app.controller_ready = false;
}

} // namespace robot_nav
