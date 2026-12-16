#include "tdlambda4.h"
#include <iostream>
#include <iomanip>
#include <chrono>
#include <algorithm>

int main() {
    std::cout << std::fixed << std::setprecision(3);

    // 1. Verify Left vs Right pre-wired steering reflex (deterministic mode)
    rl_avoider::RLObstacleAvoider check_avoider(/*max_steer_rad=*/0.5236f, /*inference_only=*/true);

    // State: [heading_error_rad, current_speed, goal_dx (+forward), goal_dy (+left)]
    torch::Tensor state = torch::tensor({{0.0f, 0.5f, 2.0f, 0.0f}}); // Goal 2m straight ahead

    // +x = 0.80m forward, +y = +0.25m left  -> expect steer < 0 (turn right)
    std::vector<Cluster2D> left_obs  = {{0.80f,  0.25f}};
    // +x = 0.80m forward, -y = -0.25m right -> expect steer > 0 (turn left)
    std::vector<Cluster2D> right_obs = {{0.80f, -0.25f}};

    float steer_l = check_avoider.on_lidar_clusters_callback(
        left_obs,  torch::tensor({{{0.80f,  0.25f}}}), state, 0.0f, 0.5f, false, false);
    float steer_r = check_avoider.on_lidar_clusters_callback(
        right_obs, torch::tensor({{{0.80f, -0.25f}}}), state, 0.0f, 0.5f, false, false);

    std::cout << "Pre-wired Left  Obs (0.80, +0.25) -> Steer: " << steer_l << " rad (expected < 0 / Right)\n";
    std::cout << "Pre-wired Right Obs (0.80, -0.25) -> Steer: " << steer_r << " rad (expected > 0 / Left)\n\n";

    // 2. Run 20 online TD(lambda) training ticks & measure Pi 5 latency
    rl_avoider::RLObstacleAvoider online_avoider(/*max_steer_rad=*/0.5236f, /*inference_only=*/false);

    auto t0 = std::chrono::steady_clock::now();
    for (int step = 0; step < 30; ++step) {
        bool crash   = (step == 15);
        float x_dist = std::max(0.2,fabs(1.5f - step * 0.1f)); // obstacle approaching along +x forward
        float y_dist = 15*0.1f - step * 0.1f; // obstacle approaching along +x forward, left

        std::vector<Cluster2D> obs = {{x_dist, y_dist}}; // slightly left (+y = +0.20m)
        torch::Tensor obs_t = torch::tensor({{{x_dist, 0.20f}}});

        float steer = online_avoider.on_lidar_clusters_callback(obs, obs_t, state, 0.0f, 0.5f, crash, false);
        std::cout << "Step " << std::setw(2) << step << " | obs_=" << x_dist << "," << y_dist << "m | steer=" << steer
                  << (crash ? " [CRASH -> Traces Reset]" : "") << "\n";
    }
    auto t1 = std::chrono::steady_clock::now();

    double avg_ms = std::chrono::duration<double, std::milli>(t1 - t0).count() / 30.0;
    std::cout << "\nAvg tick time: " << avg_ms << " ms (10Hz budget: 100.000 ms)\n";

    return 0;
}
