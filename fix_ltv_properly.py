import re

with open("../../deps/mecanum_LTV_OCP/include/mecanum_ltv.h", "r") as f:
    h_code = f.read()

# Modify h_code
h_code = h_code.replace('#include "ipm_solver.h"', '''#include "ipm_solver.h"
#include <unordered_map>

struct LoadedTrajectory {
    PrecomputedWindow* windows = nullptr;
    int n_windows = 0;
    int n_traj_windows = 0;
    RefNode* ref_nodes = nullptr;
    int n_ref_nodes = 0;
    int prev_idx = 0;
    double elapsed_total = 0.0;
    bool was_holding = false;
    ~LoadedTrajectory() {
        delete[] windows;
        delete[] ref_nodes;
    }
};''')

h_code = h_code.replace('int loadTrajectory(const double* samples, int n_samples, double dt);',
                        'int loadTrajectory(const double* samples, int n_samples, double dt);\n    bool setTrajectory(int handle);')

h_code = h_code.replace('    PrecomputedWindow* windows_;\n    int n_windows_;\n    int n_traj_windows_;\n\n    // Padded reference trajectory (needed for HPIPM OCP path)\n    RefNode* ref_nodes_;\n    int n_ref_nodes_;\n',
                        '    std::unordered_map<int, LoadedTrajectory*> trajectories_;\n    int next_traj_handle_ = 1;\n    LoadedTrajectory* active_traj_ = nullptr;\n')

h_code = h_code.replace('    int    prev_idx_;\n', '')
h_code = h_code.replace('    double elapsed_total_;\n', '')
h_code = h_code.replace('    bool   was_holding_;\n', '')

h_code = h_code.replace('int prevIdx() const { return prev_idx_; }',
                        'int prevIdx() const { return active_traj_ ? active_traj_->prev_idx : 0; }')

h_code = h_code.replace('int numWindows() const { return n_windows_; }',
                        'int numWindows() const { return active_traj_ ? active_traj_->n_windows : 0; }')
h_code = h_code.replace('int numTrajectoryWindows() const { return n_traj_windows_; }',
                        'int numTrajectoryWindows() const { return active_traj_ ? active_traj_->n_traj_windows : 0; }')

with open("../../deps/mecanum_LTV_OCP/include/mecanum_ltv.h", "w") as f:
    f.write(h_code)

with open("../../deps/mecanum_LTV_OCP/src/mecanum_ltv.cpp", "r") as f:
    cpp_code = f.read()

# Replace constructor init lists
cpp_code = cpp_code.replace('    , windows_(nullptr)\n    , n_windows_(0)\n    , n_traj_windows_(0)\n    , ref_nodes_(nullptr)\n    , n_ref_nodes_(0)\n', '')
cpp_code = cpp_code.replace('    , prev_idx_(0)\n', '')
cpp_code = cpp_code.replace('    , elapsed_total_(0.0)\n    , was_holding_(false)\n', '')

# Replace destructor
cpp_code = cpp_code.replace('    delete[] windows_;\n    delete[] ref_nodes_;\n',
                            '    for (auto& pair : trajectories_) { delete pair.second; }\n    trajectories_.clear();\n')

# Replace loadTrajectory body
old_load = '''int MecanumLTV::loadTrajectory(const double* samples, int n_samples, double dt)
{
    if (!params_set_ || !config_set_)
        return 0;
    if (n_samples < 2 || dt <= 0.0)
        return 0;

    // Free previous windows and ref nodes
    delete[] windows_;
    windows_ = nullptr;
    n_windows_ = 0;
    n_traj_windows_ = 0;
    delete[] ref_nodes_;
    ref_nodes_ = nullptr;
    n_ref_nodes_ = 0;
    hld_valid_ = false;
    euler_valid_ = false;
    solver_context_free(solver_ctx_);
    solver_context_init(solver_ctx_, config_.N * NU);
    solver_ctx_valid_ = true;

    // Override config dt with the requested uniform dt
    config_.dt = dt;

    // Determine time range
    const double t_start = samples[0];  // first sample's t
    const double t_end = samples[(n_samples - 1) * 7];  // last sample's t
    const double duration = t_end - t_start;
    if (duration <= 0.0)
        return 0;

    ensure_hld_ready();
    ensure_euler_ready();
    ensure_solver_ctx_ready();

    n_traj_windows_ = std::max(2, static_cast<int>(std::round(duration / dt)) + 1);

    // Provide N extra nodes at the end with zero feedforward (velocity/omega)
    // so the MPC can look ahead past the end of the trajectory without out-of-bounds errors.
    n_ref_nodes_ = n_traj_windows_ + config_.N;
    ref_nodes_ = new RefNode[n_ref_nodes_];

    if (!mpc_offline_resample_trajectory(samples, n_samples, dt, ref_nodes_, n_traj_windows_, config_.N))
        return 0;

    windows_ = new PrecomputedWindow[n_ref_nodes_];
    mpc_offline_precompute_trajectory(
        ref_nodes_, n_ref_nodes_,
        params_, config_, hld_, sched_config_,
        windows_
    );

    n_windows_ = n_ref_nodes_;

    return n_windows_;
}'''

new_load = '''int MecanumLTV::loadTrajectory(const double* samples, int n_samples, double dt)
{
    if (!params_set_ || !config_set_)
        return 0;
    if (n_samples < 2 || dt <= 0.0)
        return 0;

    // Avoid recomputing hld/euler if dt is identical
    if (config_.dt != dt || !hld_valid_ || !euler_valid_) {
        hld_valid_ = false;
        euler_valid_ = false;
        solver_context_free(solver_ctx_);
        solver_context_init(solver_ctx_, config_.N * NU);
        solver_ctx_valid_ = true;
    }

    config_.dt = dt;

    const double t_start = samples[0];
    const double t_end = samples[(n_samples - 1) * 7];
    const double duration = t_end - t_start;
    if (duration <= 0.0) return 0;

    ensure_hld_ready();
    ensure_euler_ready();
    ensure_solver_ctx_ready();

    auto traj = new LoadedTrajectory();
    traj->n_traj_windows = std::max(2, static_cast<int>(std::round(duration / dt)) + 1);
    traj->n_ref_nodes = traj->n_traj_windows + config_.N;
    traj->ref_nodes = new RefNode[traj->n_ref_nodes];

    if (!mpc_offline_resample_trajectory(samples, n_samples, dt, traj->ref_nodes, traj->n_traj_windows, config_.N)) {
        delete traj;
        return 0;
    }

    traj->windows = new PrecomputedWindow[traj->n_ref_nodes];
    mpc_offline_precompute_trajectory(
        traj->ref_nodes, traj->n_ref_nodes,
        params_, config_, hld_, sched_config_,
        traj->windows
    );

    traj->n_windows = traj->n_ref_nodes;

    int handle = next_traj_handle_++;
    trajectories_[handle] = traj;
    active_traj_ = traj;

    return handle;
}

bool MecanumLTV::setTrajectory(int handle) {
    auto it = trajectories_.find(handle);
    if (it != trajectories_.end()) {
        active_traj_ = it->second;
        active_traj_->prev_idx = 0;
        active_traj_->elapsed_total = 0.0;
        active_traj_->was_holding = false;
        return true;
    }
    return false;
}'''

cpp_code = cpp_code.replace(old_load, new_load)

# Now variable replacements
replacements = [
    ("windows_", "active_traj_->windows"),
    ("n_windows_", "active_traj_->n_windows"),
    ("n_traj_windows_", "active_traj_->n_traj_windows"),
    ("ref_nodes_", "active_traj_->ref_nodes"),
    ("n_ref_nodes_", "active_traj_->n_ref_nodes"),
    ("prev_idx_", "active_traj_->prev_idx"),
    ("elapsed_total_", "active_traj_->elapsed_total"),
    ("was_holding_", "active_traj_->was_holding")
]

for old, new in replacements:
    cpp_code = re.sub(rf'\b{old}\b', new, cpp_code)

# Add active_traj_ null checks where necessary
cpp_code = cpp_code.replace('if (!active_traj_->windows || active_traj_->n_windows <= 0)', 'if (!active_traj_ || !active_traj_->windows || active_traj_->n_windows <= 0)')
cpp_code = cpp_code.replace('if (!active_traj_->windows || active_traj_->n_windows <= 0)', 'if (!active_traj_ || !active_traj_->windows || active_traj_->n_windows <= 0)')

with open("../../deps/mecanum_LTV_OCP/src/mecanum_ltv.cpp", "w") as f:
    f.write(cpp_code)
