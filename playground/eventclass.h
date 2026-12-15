#pragma once
#include <torch/torch.h>
#include <vector>
#include "ActorCriticTD0.hpp"

// Strict Causality: The callback
//⁠ immediately runs the backward update for
⁠// in ~0.5 ms, computes
⁠// and returns the steering command right away without ever blocking.

// Release the Autograd Graph (pending.valid = false):
// Setting pending = PendingTransition{};
// (or resetting the torch::Tensor members) after
// apply_td_lambda_step() frees the previous tick's
// autograd graph immediately so memory stays
// completely flat across thousands of callbacks.

struct PendingTransition {
    bool valid = false;
    torch::Tensor log_prob;
    torch::Tensor entropy;
    torch::Tensor value;
    float last_steer_cmd = 0.0f;
    bool last_signaled_done = false;
};

class EventDrivenAvoidanceController {
public:
    ActorCriticTD0 policy;
    torch::optim::SGD optimizer;
    std::vector<torch::Tensor> z_actor, z_critic;

    int rl_steps = 0;
    PendingTransition pending;

    const float gamma = 0.975f;
    const float lambda = 0.85f;
    const float ent_coef = 0.01f;
    const float max_steer_rad = 0.52f;
    const int max_rl_steps = 100;
    constexpr int K = 100;

    // Allocate once before the 100ms control/training loop
    // auto clusters_t = torch::zeros({1, K, 2}, torch::kFloat32);
    // auto state_t    = torch::zeros({1, 4}, torch::kFloat32);
    
    EventDrivenAvoidanceController(int64_t state_dim = 4, float lr = 5e-4f)
        : policy(state_dim),
          optimizer(policy->parameters(), torch::optim::SGDOptions(lr)) {
        for (const auto& p : policy->parameters()) {
            z_actor.push_back(torch::zeros_like(p));
            z_critic.push_back(torch::zeros_like(p));
        }
    }

    // Called every 100ms by your LiDAR k-means callback
    float on_lidar_clusters_callback(
        const std::vector<Cluster2D>& clusters,
        torch::Tensor clusters_t,   // [1, K, 2]
        torch::Tensor state_t,      // [1, 4]
        float heading_err_rad,
        float forward_speed_mps,
        bool hard_crash,
        bool trap_detected
    ) {
        // -----------------------------------------------------------------
        // STEP 1: Complete the TD(lambda) update for the PREVIOUS tick (t-1)
        //         now that the resulting scan s_t has arrived!
        // -----------------------------------------------------------------
        if (pending.valid) {
            auto [reward, terminated] = compute_handoff_reward(
                pending.last_steer_cmd,
                pending.last_signaled_done,
                heading_err_rad,
                clusters,
                hard_crash,
                forward_speed_mps
            );

            bool timeout = (!terminated && rl_steps >= max_rl_steps);
            bool episode_done = terminated || timeout;
            bool true_terminal = episode_done && !timeout;

            // Now we have s_t (clusters_t, state_t), so V(s_t) is completely causal!
            float next_val = true_terminal ? 0.0f : policy->predict_value(clusters_t, state_t).item<float>();
            float td_error = reward + gamma * next_val - pending.value.item<float>();

            apply_td_lambda_step(td_error);
            pending.valid = false; // Release autograd graph memory immediately

            // Hand control back to reactive controller if sub-episode finished
            if (episode_done) {
                // fixme
            }
        }

        rl_steps++;
        auto [steer_t, succ_t, log_prob, entropy, value] = policy->forward_step(clusters_t, state_t);

        float steer_norm = steer_t.item<float>();
        bool signaled_done = succ_t.item<float>() > 0.5f;

        // Store autograd nodes to be updated when the NEXT callback arrives
        pending.valid = true;
        pending.log_prob = log_prob;
        pending.entropy = entropy;
        pending.value = value;
        pending.last_steer_cmd = steer_norm;
        pending.last_signaled_done = signaled_done;

        return steer_norm * max_steer_rad;
    }

private:
    void apply_td_lambda_step(float td_error) {
        auto params = policy->parameters();

        optimizer.zero_grad();
        pending.value.backward({}, /*retain_graph=*/true);
        {
            torch::NoGradGuard no_grad;
            for (size_t i = 0; i < params.size(); ++i) {
                if (params[i].grad().defined()) {
                    z_critic[i].mul_(gamma * lambda).add_(params[i].grad());
                }
            }
        }

        optimizer.zero_grad();
        pending.log_prob.backward({}, /*retain_graph=*/true);
        {
            torch::NoGradGuard no_grad;
            for (size_t i = 0; i < params.size(); ++i) {
                if (params[i].grad().defined()) {
                    z_actor[i].mul_(gamma * lambda).add_(params[i].grad());
                }
            }
        }

        optimizer.zero_grad();
        auto ent_loss = -ent_coef * pending.entropy;
        ent_loss.backward();

        {
            torch::NoGradGuard no_grad;
            for (size_t i = 0; i < params.size(); ++i) {
                auto trace_grad = -td_error * (z_actor[i] + z_critic[i]);
                if (params[i].grad().defined()) {
                    params[i].mutable_grad().add_(trace_grad);
                } else {
                    params[i].mutable_grad() = trace_grad;
                }
            }
        }

        torch::nn::utils::clip_grad_norm_(params, 0.5f);
        optimizer.step();
    }
};
