#pragma once
#include <torch/torch.h>
#include <cmath>

struct PPOActorCriticImpl : torch::nn::Module {
    torch::nn::Conv1d conv1{nullptr}, conv2{nullptr};
    torch::nn::Linear fc_shared{nullptr};

    // Hybrid Actor Heads
    torch::nn::Linear steering_mean{nullptr}; // Continuous steering angle
    torch::nn::Linear success_logit{nullptr}; // Binary avoidance-success signal
    torch::Tensor steering_log_std;

    // Critic Head
    torch::nn::Linear critic_value{nullptr};

    PPOActorCriticImpl(int64_t robot_state_dim = 4) {
        conv1 = register_module("conv1", torch::nn::Conv1d(torch::nn::Conv1dOptions(2, 32, 1)));
        conv2 = register_module("conv2", torch::nn::Conv1d(torch::nn::Conv1dOptions(32, 64, 1)));
        fc_shared = register_module("fc_shared", torch::nn::Linear(64 + robot_state_dim, 64));

        // 1D continuous steering output
        steering_mean = register_module("steering_mean", torch::nn::Linear(64, 1));
        steering_log_std = register_parameter("steering_log_std", torch::zeros({1}));

        // 1D logit for binary success flag (0 = still avoiding, 1 = avoidance complete)
        success_logit = register_module("success_logit", torch::nn::Linear(64, 1));

        critic_value = register_module("critic_value", torch::nn::Linear(64, 1));
    }

    torch::Tensor extract_features(torch::Tensor clusters, torch::Tensor robot_state) {
        auto x = clusters.transpose(1, 2); // [B, 2, K]
        x = torch::relu(conv1->forward(x));
        x = torch::relu(conv2->forward(x));
        auto obstacle_feat = std::get<0>(torch::max(x, 2)); // [B, 64]

        auto combined = torch::cat({obstacle_feat, robot_state}, -1);
        return torch::relu(fc_shared->forward(combined));
    }

    // Rollout step: returns {steering [B, 1], success_flag [B, 1], total_log_prob [B], value [B]}
    std::tuple<torch::Tensor, torch::Tensor, torch::Tensor, torch::Tensor> act(
        torch::Tensor clusters, torch::Tensor robot_state) {
        
        auto feat = extract_features(clusters, robot_state);

        // 1. Sample continuous steering angle
        auto mean = torch::tanh(steering_mean->forward(feat));
        auto std = torch::exp(steering_log_std);
        auto steering = mean + std * torch::randn_like(mean);

        // 2. Sample binary success signal via Bernoulli
        auto logit = success_logit->forward(feat);
        auto prob = torch::sigmoid(logit);
        auto success_flag = torch::bernoulli(prob); // Returns 0.0 or 1.0

        auto log_prob = compute_log_prob(mean, std, steering, logit, success_flag);
        auto value = critic_value->forward(feat).squeeze(-1);

        return {steering, success_flag, log_prob, value};
    }

    // PPO update evaluation step
    std::tuple<torch::Tensor, torch::Tensor, torch::Tensor> evaluate(
        torch::Tensor clusters,
        torch::Tensor robot_state,
        torch::Tensor steering_actions,
        torch::Tensor success_actions) {
        
        auto feat = extract_features(clusters, robot_state);

        auto mean = torch::tanh(steering_mean->forward(feat));
        auto std = torch::exp(steering_log_std);
        auto logit = success_logit->forward(feat);

        auto log_prob = compute_log_prob(mean, std, steering_actions, logit, success_actions);

        // Combined entropy: Gaussian entropy + Bernoulli entropy
        auto gauss_entropy = (0.5 + 0.5 * std::log(2.0 * M_PI) + steering_log_std).sum(-1);
        auto p = torch::sigmoid(logit);
        auto bern_entropy = -(p * torch::log(p + 1e-8) + (1.0 - p) * torch::log(1.0 - p + 1e-8)).squeeze(-1);
        auto total_entropy = gauss_entropy + bern_entropy;

        auto value = critic_value->forward(feat).squeeze(-1);
        return {log_prob, total_entropy, value};
    }

private:
    torch::Tensor compute_log_prob(
        torch::Tensor mean, torch::Tensor std, torch::Tensor steering,
        torch::Tensor logit, torch::Tensor success_flag) {
        
        // Continuous Gaussian log-prob
        auto var = std.pow(2);
        auto lp_steer = -0.5 * (((steering - mean).pow(2) / var) + 2.0 * steering_log_std + std::log(2.0 * M_PI));
        lp_steer = lp_steer.squeeze(-1);

        // Discrete Bernoulli log-prob (numerically stable via BCE with logits)
        auto lp_success = -torch::binary_cross_entropy_with_logits(
            logit, success_flag, {}, {}, torch::Reduction::None).squeeze(-1);

        // Joint log-probability of independent actions is the sum of log-probs
        return lp_steer + lp_success;
    }
};

TORCH_MODULE(PPOActorCritic);

