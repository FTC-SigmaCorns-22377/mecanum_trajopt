import re

# mecanum_ltv.h
with open("../../deps/mecanum_LTV_OCP/include/mecanum_ltv.h", "r") as f:
    h = f.read()

h = h.replace('#include "ipm_solver.h"', '''#include "ipm_solver.h"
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

h = h.replace('int loadTrajectory(const double* samples, int n_samples, double dt);',
              'int loadTrajectory(const double* samples, int n_samples, double dt);\n    bool setTrajectory(int handle);')

h = h.replace('''    PrecomputedWindow* windows_;
    int n_windows_;
    int n_traj_windows_;  // number of original trajectory points (before padding)

    // Padded reference trajectory (needed for HPIPM OCP path)
    RefNode* ref_nodes_;
    int n_ref_nodes_;''',
'''    std::unordered_map<int, LoadedTrajectory*> trajectories_;
    int next_traj_handle_ = 1;
    LoadedTrajectory* active_traj_ = nullptr;''')

h = h.replace('    int    prev_idx_;\n', '')
h = h.replace('    double elapsed_total_;\n', '')
h = h.replace('    bool   was_holding_;\n', '')

h = h.replace('int prevIdx() const { return prev_idx_; }',
              'int prevIdx() const { return active_traj_ ? active_traj_->prev_idx : 0; }')

h = h.replace('int numWindows() const { return n_windows_; }',
              'int numWindows() const { return active_traj_ ? active_traj_->n_windows : 0; }')
h = h.replace('int numTrajectoryWindows() const { return n_traj_windows_; }',
              'int numTrajectoryWindows() const { return active_traj_ ? active_traj_->n_traj_windows : 0; }')

with open("../../deps/mecanum_LTV_OCP/include/mecanum_ltv.h", "w") as f:
    f.write(h)

# mecanum_ltv.cpp
with open("../../deps/mecanum_LTV_OCP/src/mecanum_ltv.cpp", "r") as f:
    cpp = f.read()

# Fix constructor
cpp = cpp.replace('''    , windows_(nullptr)
    , n_windows_(0)
    , n_traj_windows_(0)
    , ref_nodes_(nullptr)
    , n_ref_nodes_(0)''', '')

cpp = cpp.replace('    , prev_idx_(0)\n', '')
cpp = cpp.replace('''    , elapsed_total_(0.0)
    , was_holding_(false)''', '')

# Fix destructor
cpp = cpp.replace('''    delete[] windows_;
    delete[] ref_nodes_;''',
'''    for (auto& pair : trajectories_) { delete pair.second; }
    trajectories_.clear();''')

# We need to replace `windows_` etc in `saveWindows`, `solve`, `getWindowRef`
# But NOT in `loadTrajectory`.
# Let's split cpp by loadTrajectory.
idx_load_start = cpp.find('int MecanumLTV::loadTrajectory(')
idx_save_start = cpp.find('int MecanumLTV::saveWindows(')
idx_solve_start = cpp.find('int MecanumLTV::solve(')

assert idx_load_start != -1 and idx_save_start != -1 and idx_solve_start != -1

# Usually loadTrajectory is before saveWindows and solve.
# Wait, saveWindows is line 83, loadTrajectory is line 89. So loadTrajectory is after saveWindows!
# Let's just find the entire loadTrajectory function using braces matching.

def find_brace_end(s, start):
    count = 0
    in_str = False
    for i in range(start, len(s)):
        if s[i] == '"' and s[i-1] != '\\': in_str = not in_str
        if in_str: continue
        if s[i] == '{': count += 1
        elif s[i] == '}':
            count -= 1
            if count == 0: return i
    return -1

brace_start = cpp.find('{', idx_load_start)
brace_end = find_brace_end(cpp, brace_start)

# Extract original loadTrajectory
old_load_traj = cpp[idx_load_start:brace_end+1]

new_load_traj = '''int MecanumLTV::loadTrajectory(const double* samples, int n_samples, double dt)
{
    if (!params_set_ || !config_set_)
        return 0;
    if (n_samples < 2 || dt <= 0.0)
        return 0;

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
    if (duration <= 0.0)
        return 0;

    ensure_hld_ready();
    ensure_euler_ready();
    ensure_solver_ctx_ready();

    int n_resampled = static_cast<int>(std::floor(duration / dt)) + 1;
    if (n_resampled < config_.N + 1)
        return 0;

    auto traj = new LoadedTrajectory();
    traj->n_traj_windows = n_resampled;

    RefNode* path = new RefNode[n_resampled];

    int src_idx = 0;
    for (int i = 0; i < n_resampled; ++i) {
        double t_target = t_start + i * dt;
        while (src_idx + 1 < n_samples - 1 && samples[(src_idx + 1) * 7] < t_target) {
            src_idx++;
        }

        const double t0 = samples[src_idx * 7 + 0];
        const double t1 = samples[(src_idx + 1) * 7 + 0];
        double alpha = (t_target - t0) / (t1 - t0);
        alpha = std::max(0.0, std::min(1.0, alpha));

        for (int k = 0; k < 6; ++k) {
            if (k == 2) {
                double a0 = samples[src_idx * 7 + 3];
                double a1 = samples[(src_idx + 1) * 7 + 3];
                double da = a1 - a0;
                while (da >  M_PI) da -= 2.0 * M_PI;
                while (da < -M_PI) da += 2.0 * M_PI;
                path[i].x_ref[k] = a0 + alpha * da;
            } else {
                double v0 = samples[src_idx * 7 + 1 + k];
                double v1 = samples[(src_idx + 1) * 7 + 1 + k];
                path[i].x_ref[k] = v0 + alpha * (v1 - v0);
            }
        }
        for (int k = 0; k < 4; ++k) {
            path[i].u_ff[k] = 0.0;
        }
    }

    traj->n_ref_nodes = n_resampled + config_.N;
    traj->ref_nodes = new RefNode[traj->n_ref_nodes];

    for (int i = 0; i < n_resampled; ++i) {
        traj->ref_nodes[i] = path[i];
    }
    for (int i = n_resampled; i < traj->n_ref_nodes; ++i) {
        traj->ref_nodes[i] = path[n_resampled - 1];
    }
    delete[] path;

    traj->windows = new PrecomputedWindow[traj->n_ref_nodes];
    for (int i = 0; i < traj->n_ref_nodes; ++i) {
        mpc_offline_precompute_window(
            traj->ref_nodes[i].x_ref,
            traj->ref_nodes[i].u_ff,
            params_, config_, hld_, sched_config_,
            traj->windows[i]
        );
    }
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

# Replace old loadTrajectory with new one
cpp = cpp[:idx_load_start] + new_load_traj + cpp[brace_end+1:]

# Now replace variable names in the REST of the file
def repl_var(match):
    var = match.group(0)
    mapping = {
        'windows_': 'active_traj_->windows',
        'n_windows_': 'active_traj_->n_windows',
        'n_traj_windows_': 'active_traj_->n_traj_windows',
        'ref_nodes_': 'active_traj_->ref_nodes',
        'n_ref_nodes_': 'active_traj_->n_ref_nodes',
        'prev_idx_': 'active_traj_->prev_idx',
        'elapsed_total_': 'active_traj_->elapsed_total',
        'was_holding_': 'active_traj_->was_holding'
    }
    return mapping.get(var, var)

# Use regex to replace only whole words
pattern = r'\b(windows_|n_windows_|n_traj_windows_|ref_nodes_|n_ref_nodes_|prev_idx_|elapsed_total_|was_holding_)\b'

# We apply this only to functions after loadTrajectory, and saveWindows which is before loadTrajectory
cpp = re.sub(pattern, repl_var, cpp)

# Handle null active_traj_ checks
cpp = cpp.replace('!active_traj_->windows', '!active_traj_ || !active_traj_->windows')

with open("../../deps/mecanum_LTV_OCP/src/mecanum_ltv.cpp", "w") as f:
    f.write(cpp)
