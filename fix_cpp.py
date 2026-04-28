import re

with open("../../deps/mecanum_LTV_OCP/src/mecanum_ltv.cpp", "r") as f:
    code = f.read()

# 1. Constructor
code = re.sub(
    r'    , windows_\(nullptr\)\n    , n_windows_\(0\)\n    , n_traj_windows_\(0\)\n    , ref_nodes_\(nullptr\)\n    , n_ref_nodes_\(0\)\n',
    '',
    code
)
code = re.sub(
    r'    , prev_idx_\(0\)\n',
    '',
    code
)
code = re.sub(
    r'    , elapsed_total_\(0\.0\)\n    , was_holding_\(false\)\n',
    '',
    code
)

# 2. Destructor
code = re.sub(
    r'    delete\[\] windows_;\n    delete\[\] ref_nodes_;\n',
    '    for (auto& pair : trajectories_) { delete pair.second; }\n    trajectories_.clear();\n',
    code
)

# 3. loadTrajectory
# Instead of deleting windows_, we allocate a new active_traj_
load_traj_patch = """
    // Avoid recomputing hld/euler if dt is identical
    if (config_.dt != dt || !hld_valid_ || !euler_valid_) {
        hld_valid_ = false;
        euler_valid_ = false;
        solver_context_free(solver_ctx_);
        solver_context_init(solver_ctx_, config_.N * NU);
        solver_ctx_valid_ = true;
    }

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

    int n_resampled = std::max(2, static_cast<int>(std::round(duration / dt)) + 1);

    auto traj = new LoadedTrajectory();

    traj->ref_nodes = new RefNode[n_resampled + config_.N];
    traj->n_ref_nodes = n_resampled + config_.N;

    // Resample into RefNodes (without F/T)
    if (!mpc_offline_resample_trajectory(samples, n_samples, dt, traj->ref_nodes, n_resampled, config_.N)) {
        delete traj;
        return 0;
    }
    traj->n_traj_windows = n_resampled;

    // Precompute LTV matrices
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
}
"""

# Replace loadTrajectory body
code = re.sub(
    r'    // Free previous windows and ref nodes.*?    mpc_offline_precompute_trajectory\([^;]+;\n    n_windows_ = n_ref_nodes_;\n\n    return n_windows_;\n}',
    load_traj_patch.strip(),
    code,
    flags=re.DOTALL
)

# 4. solve() and getWindowRef() and saveWindows()
# Just replace remaining variables
replacements = {
    "windows_": "active_traj_->windows",
    "n_windows_": "active_traj_->n_windows",
    "n_traj_windows_": "active_traj_->n_traj_windows",
    "ref_nodes_": "active_traj_->ref_nodes",
    "n_ref_nodes_": "active_traj_->n_ref_nodes",
    "prev_idx_": "active_traj_->prev_idx",
    "elapsed_total_": "active_traj_->elapsed_total",
    "was_holding_": "active_traj_->was_holding"
}
# Only apply to solve, saveWindows, getWindowRef
for old, new in replacements.items():
    code = code.replace(old, new)

with open("../../deps/mecanum_LTV_OCP/src/mecanum_ltv.cpp", "w") as f:
    f.write(code)

