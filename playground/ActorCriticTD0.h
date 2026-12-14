#pragma once
#include <cmath>
#include <torch/torch.h>
#include <tuple>

struct ActorCriticTD0Impl : torch::nn::Module
{
    torch::nn::Conv1d conv1{ nullptr }, conv2{ nullptr };
    torch::nn::Linear fc_shared{ nullptr };

    torch::nn::Linear steering_mean{ nullptr };
    torch::nn::Linear success_logit{ nullptr };
    torch::Tensor steering_log_std;

    torch::nn::Linear critic_value{ nullptr };

    ActorCriticTD0Impl (int64_t robot_state_dim = 4)
    {
        conv1 = register_module (
            "conv1", torch::nn::Conv1d (torch::nn::Conv1dOptions (2, 32, 1)));
        conv2 = register_module (
            "conv2", torch::nn::Conv1d (torch::nn::Conv1dOptions (32, 64, 1)));
        fc_shared = register_module (
            "fc_shared", torch::nn::Linear (64 + robot_state_dim, 64));

        steering_mean
            = register_module ("steering_mean", torch::nn::Linear (64, 1));
        steering_log_std
            = register_parameter ("steering_log_std", torch::zeros ({ 1 }));
        success_logit
            = register_module ("success_logit", torch::nn::Linear (64, 1));

        critic_value
            = register_module ("critic_value", torch::nn::Linear (64, 1));
    }

    void init_avoidance_prior ()
    {
        torch::NoGradGuard no_grad;

        // 1. Small random weights across all layers so RL can freely refine
        for (auto &p : this->parameters ())
        {
            if (p.dim () > 1)
            {
                torch::nn::init::normal_ (p, 0.0, 0.05);
            }
            else
            {
                torch::nn::init::zeros_ (p);
            }
        }

        // 2. Obstacle Detection Pathways in conv1 [32, 2, 1] -> conv2 [64, 32, 1]
        // Channel 0: Left-half-plane detector (+y)
        conv1->weight[0][0][0] = -0.2f; // Discount far-ahead x
        conv1->weight[0][1][0] = 1.0f;  // Activate on +y (left)
        conv2->weight[0][0][0] = 1.0f;  // Pass Channel 0 through

        // Channel 1: Right-half-plane detector (-y)
        conv1->weight[1][0][0] = -0.2f; // Discount far-ahead x
        conv1->weight[1][1][0] = -1.0f; // Activate on -y (right)
        conv2->weight[1][1][0] = 1.0f;  // Pass Channel 1 through

        // 3. Wire Obstacle Repulsion into fc_shared [64, 64 + robot_state_dim] -> steering_mean
        fc_shared->weight[0][0] = 1.0f;      // Left obstacle feature
        steering_mean->weight[0][0] = -1.5f; // -> Steer right (-)

        fc_shared->weight[1][1] = 1.0f;     // Right obstacle feature
        steering_mean->weight[0][1] = 1.5f; // -> Steer left (+)

        // 4. Wire Heading Error Alignment (assumes robot_state[0] = heading_error_rad)
        int64_t heading_idx = 64 + 0;
        fc_shared->weight[2][heading_idx] = 1.0f;  // Angled left (+rad)
        fc_shared->weight[3][heading_idx] = -1.0f; // Angled right (-rad)
        steering_mean->weight[0][2] = -1.0f;       // -> Steer right (-)
        steering_mean->weight[0][3] = 1.0f;        // -> Steer left (+)

        // 5. Modest exploration noise (std ~ 0.37) & conservative initial success bias (~12%)
        steering_log_std.fill_ (-1.0f);
        success_logit->bias.fill_ (-2.0f);
    }

    torch::Tensor extract_features (torch::Tensor clusters,
                                    torch::Tensor robot_state)
    {
        auto x = clusters.transpose (1, 2); // [1, 2, K]
        x = torch::relu (conv1->forward (x));
        x = torch::relu (conv2->forward (x));
        auto obstacle_feat = std::get<0> (torch::max (x, 2)); // [1, 64]

        auto combined = torch::cat ({ obstacle_feat, robot_state }, -1);
        return torch::relu (fc_shared->forward (combined));
    }

    // Single-step forward pass (keeps autograd graph intact for immediate TD(0) update)
    std::tuple<torch::Tensor, torch::Tensor, torch::Tensor, torch::Tensor,
               torch::Tensor>
    forward_step (torch::Tensor clusters, torch::Tensor robot_state)
    {

        auto feat = extract_features (clusters, robot_state);

        // 1. Sample continuous steering angle
        auto mean = torch::tanh (steering_mean->forward (feat));
        auto std = torch::exp (steering_log_std);
        auto steering = (mean + std * torch::randn_like (mean))
                            .detach (); // Detach sampled action

        // 2. Sample binary success flag
        auto logit = success_logit->forward (feat);
        auto prob = torch::sigmoid (logit);
        auto success_flag = torch::bernoulli (prob).detach ();

        // 3. Log-prob of the sampled actions
        auto var = std.pow (2);
        auto lp_steer = -0.5
                        * (((steering - mean).pow (2) / var)
                           + 2.0 * steering_log_std + std::log (2.0 * M_PI));
        auto lp_success = -torch::binary_cross_entropy_with_logits (
            logit, success_flag, {}, {}, torch::Reduction::None);
        auto total_log_prob = (lp_steer + lp_success).squeeze ();

        // 4. Entropy bonus (prevents premature convergence in online TD)
        auto gauss_ent
            = (0.5 + 0.5 * std::log (2.0 * M_PI) + steering_log_std).sum ();
        auto bern_ent = -(prob * torch::log (prob + 1e-8)
                          + (1.0 - prob) * torch::log (1.0 - prob + 1e-8))
                             .squeeze ();
        auto total_entropy = gauss_ent + bern_ent;

        // 5. State value V(s)
        auto value = critic_value->forward (feat).squeeze ();

        return { steering, success_flag, total_log_prob, total_entropy,
                 value };
    }

    // Lightweight value-only evaluation for V(s_{t+1})
    torch::Tensor predict_value (torch::Tensor clusters,
                                 torch::Tensor robot_state)
    {
        torch::NoGradGuard no_grad;
        auto feat = extract_features (clusters, robot_state);
        return critic_value->forward (feat).squeeze ();
    }

    struct AvoidanceOutput
    {
        float steering_rad;
        bool handback_to_reactive;
    };

    AvoidanceOutput infer (torch::Tensor clusters, torch::Tensor robot_state,
                           float max_steer_rad)
    {
        torch::NoGradGuard no_grad;

        auto x = clusters.transpose (1, 2); // [1, 2, K]
        x = torch::relu (conv1->forward (x));
        x = torch::relu (conv2->forward (x));
        auto obstacle_feat = std::get<0> (torch::max (x, 2)); // [1, 64]

        auto combined = torch::cat ({ obstacle_feat, robot_state }, -1);
        auto feat = torch::relu (fc_shared->forward (combined));

        // Deterministic outputs (no random noise, no Bernoulli sampling)
        float steer_norm
            = torch::tanh (steering_mean->forward (feat)).item<float> ();
        bool done
            = torch::sigmoid (success_logit->forward (feat)).item<float> ()
              > 0.5f;

        return { steer_norm * max_steer_rad, done };
    }
};

TORCH_MODULE (ActorCriticTD0);
