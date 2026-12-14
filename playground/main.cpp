#include <iostream>
#include <vector>
#include <cmath>
#include <torch/torch.h>
#include "PPOActorCritic.hpp" // From previous step

// ============================================================================
// 1. Your Simulator Interface (Replace stubs with your actual physics/LiDAR)
// ============================================================================
struct EnvObs {
    torch::Tensor clusters;    // Shape: [1, K, 2]
    torch::Tensor robot_state; // Shape: [1, 4] -> e.g., [heading_err, lat_offset, v, yaw_rate]
};

struct AvoidanceEnv {
    int64_t K = 10;
    int64_t state_dim = 4;

    EnvObs reset() {
        // TODO: Reset robot pose, spawn random obstacle(s), return initial observation
        return {torch::randn({1, K, 2}), torch::randn({1, state_dim})};
    }

    std::tuple<EnvObs, float, bool> step(float steering_cmd, bool signaled_success) {
        // TODO: Step dynamics with steering_cmd, run k-means on 2D LiDAR,
        // compute reward using compute_step_reward(...)
        EnvObs next_obs = {torch::randn({1, K, 2}), torch::randn({1, state_dim})};
        float reward = 0.0f;
        bool done = false;
        return {next_obs, reward, done};
    }
};

// ============================================================================
// 2. Rollout Buffer & GAE Computation
// ============================================================================
struct RolloutBuffer {
    std::vector<torch::Tensor> clusters, states, steer_acts, succ_acts;
    std::vector<float> logprobs, rewards, values;
    std::vector<bool> dones;

    void add(torch::Tensor c, torch::Tensor s, torch::Tensor steer, torch::Tensor succ,
             float lp, float r, float v, bool d) {
        clusters.push_back(c.squeeze(0));
        states.push_back(s.squeeze(0));
        steer_acts.push_back(steer.squeeze(0));
        succ_acts.push_back(succ.squeeze(0));
        logprobs.push_back(lp);
        rewards.push_back(r);
        values.push_back(v);
        dones.push_back(d);
    }

    void clear() {
        clusters.clear(); states.clear(); steer_acts.clear(); succ_acts.clear();
        logprobs.clear(); rewards.clear(); values.clear(); dones.clear();
    }

    // Compute Generalized Advantage Estimation (GAE)
    std::pair<torch::Tensor, torch::Tensor> compute_gae(float last_val, float gamma = 0.99f, float lam = 0.95f) {
        int64_t N = rewards.size();
        auto advantages = torch::zeros({N}, torch::kFloat32);
        auto returns = torch::zeros({N}, torch::kFloat32);

        float gae = 0.0f;
        for (int64_t t = N - 1; t >= 0; --t) {
            float next_non_terminal = dones[t] ? 0.0f : 1.0f;
            float next_val = (t == N - 1) ? last_val : values[t + 1];
            float delta = rewards[t] + gamma * next_val * next_non_terminal - values[t];
            gae = delta + gamma * lam * next_non_terminal * gae;
            advantages[t] = gae;
            returns[t] = gae + values[t];
        }
        return {advantages, returns};
    }
};

// ============================================================================
// 3. Main PPO Training Loop
// ============================================================================
int main() {
    // Crucial for small networks: avoids OpenMP thread-sync slowdown on CPU
    torch::set_num_threads(1);

    // Hyperparameters
    const int64_t total_updates = 500;
    const int64_t steps_per_rollout = 2048;
    const int64_t batch_size = 64;
    const int64_t ppo_epochs = 6;
    const float lr = 3e-4f;
    const float clip_eps = 0.2f;

    AvoidanceEnv env;
    PPOActorCritic policy(env.state_dim);
    torch::optim::Adam optimizer(policy->parameters(), torch::optim::AdamOptions(lr));

    RolloutBuffer buffer;
    EnvObs obs = env.reset();
    float ep_reward = 0.0f;
    int ep_count = 0;

    for (int64_t update = 1; update <= total_updates; ++update) {
        // --------------------------------------------------------------------
        // Phase A: Collect Rollout Experience
        // --------------------------------------------------------------------
        policy->eval();
        {
            torch::NoGradGuard no_grad;
            for (int64_t step = 0; step < steps_per_rollout; ++step) {
                auto [steer, succ, logprob, val] = policy->act(obs.clusters, obs.robot_state);

                float steer_cmd = steer.item<float>();
                bool signaled = succ.item<float>() > 0.5f;

                auto [next_obs, reward, done] = env.step(steer_cmd, signaled);

                buffer.add(obs.clusters, obs.robot_state, steer, succ,
                           logprob.item<float>(), reward, val.item<float>(), done);

                ep_reward += reward;
                obs = next_obs;

                if (done) {
                    obs = env.reset();
                    ep_count++;
                }
            }
        }

        // Bootstrap value for the last state in the rollout
        float last_val = 0.0f;
        {
            torch::NoGradGuard no_grad;
            auto feat = policy->extract_features(obs.clusters, obs.robot_state);
            last_val = policy->critic_value->forward(feat).item<float>();
        }

        // --------------------------------------------------------------------
        // Phase B: Compute GAE & Stack Tensors
        // --------------------------------------------------------------------
        auto [b_advantages, b_returns] = buffer.compute_gae(last_val);
        b_advantages = (b_advantages - b_advantages.mean()) / (b_advantages.std() + 1e-8f);

        auto b_clusters = torch::stack(buffer.clusters);     // [N, K, 2]
        auto b_states = torch::stack(buffer.states);         // [N, 4]
        auto b_steer = torch::stack(buffer.steer_acts);      // [N, 1]
        auto b_succ = torch::stack(buffer.succ_acts);        // [N, 1]
        auto b_old_logprobs = torch::tensor(buffer.logprobs);// [N]

        // --------------------------------------------------------------------
        // Phase C: PPO Minibatch Optimization
        // --------------------------------------------------------------------
        policy->train();
        for (int64_t epoch = 0; epoch < ppo_epochs; ++epoch) {
            auto indices = torch::randperm(steps_per_rollout, torch::kLong);

            for (int64_t start = 0; start < steps_per_rollout; start += batch_size) {
                auto idx = indices.slice(0, start, std::min(start + batch_size, steps_per_rollout));

                auto mb_clusters = b_clusters.index_select(0, idx);
                auto mb_states = b_states.index_select(0, idx);
                auto mb_steer = b_steer.index_select(0, idx);
                auto mb_succ = b_succ.index_select(0, idx);
                auto mb_old_lp = b_old_logprobs.index_select(0, idx);
                auto mb_adv = b_advantages.index_select(0, idx);
                auto mb_ret = b_returns.index_select(0, idx);

                auto [new_lp, entropy, new_val] = policy->evaluate(mb_clusters, mb_states, mb_steer, mb_succ);

                auto ratio = torch::exp(new_lp - mb_old_lp);
                auto surr1 = ratio * mb_adv;
                auto surr2 = torch::clamp(ratio, 1.0f - clip_eps, 1.0f + clip_eps) * mb_adv;

                auto policy_loss = -torch::min(surr1, surr2).mean();
                auto value_loss = torch::mse_loss(new_val, mb_ret);
                auto loss = policy_loss + 0.5f * value_loss - 0.01f * entropy.mean();

                optimizer.zero_grad();
                loss.backward();
                torch::nn::utils::clip_grad_norm_(policy->parameters(), 0.5);
                optimizer.step();
            }
        }

        buffer.clear();

        // --------------------------------------------------------------------
        // Phase D: Logging & Checkpointing
        // --------------------------------------------------------------------
        if (update % 10 == 0) {
            float avg_ep_rew = (ep_count > 0) ? (ep_reward / ep_count) : 0.0f;
            std::cout << "Update " << update << "/" << total_updates
                      << " | Episodes: " << ep_count
                      << " | Avg Episode Reward: " << avg_ep_rew << std::endl;
            ep_reward = 0.0f;
            ep_count = 0;
            torch::save(policy, "avoidance_policy.pt");
        }
    }

    return 0;
}
