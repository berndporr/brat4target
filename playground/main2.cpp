#include "avoider.hpp"
#include <iostream>
#include <chrono>

int main() {
    Pi5TDLambdaObstacleAvoider avoider(/*max_steer_rad=*/0.5236f, /*inference_only=*/false, /*residual_blend=*/0.5f);

    // State: [heading_error_rad, current_speed, goal_dx, goal_dy]
    torch::Tensor state = torch::tensor({{0.0f, 0.5f, 0.0f, 2.0f}});

    // 1. Verify Left vs Right steering reflex
    std::vector<Cluster2D> left_obs  = {{ 0.25f, 0.80f}}; // +x = left  -> expect steer < 0 (right)
    std::vector<Cluster2D> right_obs = {{-0.25f, 0.80f}}; // -x = right -> expect steer > 0 (left)

    float steer_l = avoider.on_lidar_clusters_callback(
        left_obs,  torch::tensor({{{ 0.25f, 0.80f}}}), state, 0.0f, 0.5f, false, false);
    float steer_r = avoider.on_lidar_clusters_callback(
        right_obs, torch::tensor({{{-0.25f, 0.80f}}}), state, 0.0f, 0.5f, false, false);

    std::cout << "Obs Left  -> Steer: " << steer_l << " rad (should be < 0)\n";
    std::cout << "Obs Right -> Steer: " << steer_r << " rad (should be > 0)\n";

    // 2. Run 20 online TD(lambda) ticks (including 1 simulated crash at step 15) & time it
    auto t0 = std::chrono::steady_clock::now();
    for (int step = 0; step < 20; ++step) {
        bool crash = (step == 15);
        float y_dist = std::max(0.1f, 1.5f - step * 0.1f); // obstacle approaching

        std::vector<Cluster2D> obs = {{0.20f, y_dist}};
        torch::Tensor obs_t = torch::tensor({{{0.20f, y_dist}}});

        float steer = avoider.on_lidar_clusters_callback(obs, obs_t, state, 0.0f, 0.5f, crash, false);
        std::cout << "Step " << step << " | obs_y=" << y_dist << "m | steer=" << steer
                  << (crash ? " [CRASH -> Traces Reset]" : "") << "\n";
    }
    auto t1 = std::chrono::steady_clock::now();

    double avg_ms = std::chrono::duration<double, std::milli>(t1 - t0).count() / 20.0;
    std::cout << "Avg tick time: " << avg_ms << " ms (Budget: 100 ms)\n";

    return 0;
}
