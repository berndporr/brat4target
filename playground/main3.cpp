#include "tdlambda3.h"
#include <iostream>
#include <iomanip>
#include <chrono>

int main() {
    std::cout << std::fixed << std::setprecision(3);

    // 1. Verify Left vs Right pre-wired steering reflex (deterministic mode)
    rl_avoider::RLObstacleAvoider check_avoider(/*max_steer_rad=*/0.5236f, /*inference_only=*/true);
    torch::Tensor state = torch::tensor({{0.0f, 0.5f, 0.0f, 2.0f}}); // [heading_err, speed, goal_dx, goal_dy]

    std::vector<Cluster2D> left_obs  = {{ 0.25f, 0.80f}}; // +x = left  -> expect steer < 0 (right)
    std::vector<Cluster2D> right_obs = {{-0.25f, 0.80f}}; // -x = right -> expect steer > 0 (left)

    float steer_l = check_avoider.on_lidar_clusters_callback(
        left_obs,  torch::tensor({{{ 0.25f, 0.80f}}}), state, 0.0f, 0.5f, false, false);
    float steer_r = check_avoider.on_lidar_clusters_callback(
        right_obs, torch::tensor({{{-0.25f, 0.80f}}}), state, 0.0f, 0.5f, false, false);

    std::cout << "Pre-wired Left  Obs -> Steer: " << steer_l << " rad (expected < 0)\n";
    std::cout << "Pre-wired Right Obs -> Steer: " << steer_r << " rad (expected > 0)\n\n";

    // 2. Run 20 online TD(lambda) training ticks & measure Pi 5 latency
    rl_avoider::RLObstacleAvoider online_avoider(/*max_steer_rad=*/0.5236f, /*inference_only=*/false);

    auto t0 = std::chrono::steady_clock::now();
    for (int step = 0; step < 20; ++step) {
        bool crash   = (step == 15);
        float y_dist = std::max(0.1f, 1.5f - step * 0.1f);

        std::vector<Cluster2D> obs = {{0.20f, y_dist}};
        torch::Tensor obs_t = torch::tensor({{{0.20f, y_dist}}});

        float steer = online_avoider.on_lidar_clusters_callback(obs, obs_t, state, 0.0f, 0.5f, crash, false);
        std::cout << "Step " << std::setw(2) << step << " | obs_y=" << y_dist << "m | steer=" << steer
                  << (crash ? " [CRASH -> Traces Reset]" : "") << "\n";
    }
    auto t1 = std::chrono::steady_clock::now();

    double avg_ms = std::chrono::duration<double, std::milli>(t1 - t0).count() / 20.0;
    std::cout << "\nAvg tick time: " << avg_ms << " ms (10Hz budget: 100.000 ms)\n";

    return 0;
}
