#include <cmath>
#include <vector>

struct StepResult {
    float reward;
    bool episode_done;
};

struct Cluster2D {
    float x; // Ego-centric X (forward)
    float y; // Ego-centric Y (left)
};

StepResult compute_step_reward(
    float steering_cmd,            // [-1, 1] from policy
    bool signaled_success,         // (success_flag > 0.5f) from policy
    float heading_error_rad,       // abs(current_heading - goal_heading) in radians
    const std::vector<Cluster2D>& clusters,
    bool hard_crash,               // Checked by your simulator physics/collider
    bool obstacle_passed,          // True once obstacle cluster(s) are behind/clear of safety zone
    float heading_tol_rad = 0.08f, // ~4.5 degrees tolerance for "returned to goal heading"
    float safe_margin_m = 0.4f     // Minimum soft clearance distance
) {
    // 1. Immediate termination on hard crash
    if (hard_crash) {
        return {-10.0f, true};
    }

    // 2. Ground-truth check: has the robot actually completed the avoidance?
    bool aligned_with_goal = std::abs(heading_error_rad) < heading_tol_rad;
    bool truly_complete = obstacle_passed && aligned_with_goal;

    // 3. Handle the agent's success signal
    if (signaled_success) {
        if (truly_complete) {
            // True Positive: Agent steered around obstacle, realigned, and signaled accurately
            return {+10.0f, true}; 
        } else {
            // False Positive: Agent signaled prematurely (still misaligned or near obstacle)
            // Penalize and continue (or terminate if you prefer strict single-shot signaling)
            return {-2.0f, false}; 
        }
    }

    // 4. Dense shaping rewards while maneuver is ongoing
    float reward = 0.0f;

    // Encourage returning to goal heading (stronger once obstacle is passed)
    float heading_weight = obstacle_passed ? 0.5f : 0.1f;
    reward -= heading_weight * std::abs(heading_error_rad);

    // Smooth steering penalty (prevents violent zigzagging)
    reward -= 0.05f * (steering_cmd * steering_cmd);

    // Soft proximity penalty if getting uncomfortably close to any cluster
    for (const auto& c : clusters) {
        float dist = std::hypot(c.x, c.y);
        if (dist < safe_margin_m) {
            reward -= 0.5f * (safe_margin_m - dist);
        }
    }

    // Small time penalty: encourages timely completion and punishes False Negatives
    // (if truly_complete is true, lingering without signaling loses -0.05 per step)
    reward -= truly_complete ? 0.05f : 0.01f;

    return {reward, false};
}
