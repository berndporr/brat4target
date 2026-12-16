#pragma once

#include <ATen/Parallel.h>
#include <algorithm>
#include <cmath>
#include <string>
#include <torch/torch.h>
#include <vector>

#ifndef CLUSTER2D_DEFINED
#define CLUSTER2D_DEFINED
struct Cluster2D
{
    float x; // lateral (m): +x is left, -x is right
    float y; // longitudinal (m): +y is forward
};
#endif

namespace rl_avoider
{

// Robot physical half-extents + inflation margin for cluster centroids
constexpr float ROBOT_HALFWIDTH = 0.1275f; // local x axis (+left, -right)
constexpr float ROBOT_HALFLENGTH = 0.08f;  // local y axis (+forward)
constexpr float CENTROID_INFLATE = 0.15f;  // obstacle radius margin

// ============================================================================
// Pre-Wired Actor-Critic Network (Separate Trunks + Tanh for Online TD(lambda))
// ============================================================================
struct ActorCriticImpl : torch::nn::Module
{
    torch::nn::Linear point_fc1{ nullptr }, point_fc2{ nullptr };
    torch::nn::Linear actor_fc{ nullptr }, actor_mean{ nullptr };
    torch::nn::Linear critic_fc{ nullptr }, critic_val{ nullptr };
    torch::Tensor log_std;

    ActorCriticImpl ()
    {
        point_fc1 = register_module ("point_fc1", torch::nn::Linear (2, 32));
        point_fc2 = register_module ("point_fc2", torch::nn::Linear (32, 64));

        actor_fc
            = register_module ("actor_fc", torch::nn::Linear (64 + 4, 64));
        actor_mean = register_module ("actor_mean", torch::nn::Linear (64, 1));

        critic_fc
            = register_module ("critic_fc", torch::nn::Linear (64 + 4, 64));
        critic_val = register_module ("critic_val", torch::nn::Linear (64, 1));

        log_std
            = register_parameter ("log_std", torch::full ({ 1, 1 }, -1.2f));

        prewire_reflex_weights ();
    }

    void prewire_reflex_weights ()
    {
        torch::NoGradGuard no_grad;

        for (auto &p : parameters ())
        {
            torch::nn::init::normal_ (p, 0.0, 0.03);
        }
        log_std.fill_ (-1.2f);

        // point_fc1: Input is tanh([x/3, y/3]) where +x = forward, +y = left, -y = right
        // Neuron 0: fires when obstacle is on LEFT (+y) and CLOSE (+x small)
        point_fc1->weight.index_put_ (
            { 0, 0 }, -1.5f); // closer x (forward) -> stronger response
        point_fc1->weight.index_put_ ({ 0, 1 }, 2.5f); // +y (left)
        point_fc1->bias.index_put_ ({ 0 }, 0.2f);

        // Neuron 1: fires when obstacle is on RIGHT (-y) and CLOSE (+x small)
        point_fc1->weight.index_put_ (
            { 1, 0 }, -1.5f); // closer x (forward) -> stronger response
        point_fc1->weight.index_put_ ({ 1, 1 }, -2.5f); // -y (right)
        point_fc1->bias.index_put_ ({ 1 }, 0.2f);

        // point_fc2: Pass left (0) and right (1) threat channels to max-pooling
        point_fc2->weight.index_put_ ({ 0, 0 }, 2.0f);
        point_fc2->weight.index_put_ ({ 1, 1 }, 2.0f);

        // actor_fc: Net threat = (Left - Right) + gentle goal heading alignment
        actor_fc->weight.index_put_ ({ 0, 0 },
                                     1.5f); // Left obstacle threat (+y)
        actor_fc->weight.index_put_ ({ 0, 1 },
                                     -1.5f); // Right obstacle threat (-y)
        actor_fc->weight.index_put_ ({ 0, 64 },
                                     0.8f); // state[0]: heading_error_rad / pi

        // actor_mean: Invert net threat -> Left obstacle (+y) steers Right (< 0)
        actor_mean->weight.index_put_ ({ 0, 0 }, -1.2f);
        actor_mean->bias.index_put_ ({ 0 }, 0.0f);
    }

    // state_t: [heading_error_rad, current_speed, goal_dx, goal_dy]
    torch::Tensor normalize_state (const torch::Tensor &state_t)
    {
        auto s = state_t.clone ();
        s.index_put_ ({ 0, 0 },
                      s.index ({ 0, 0 }) / static_cast<float> (M_PI));
        s.index_put_ ({ 0, 1 }, s.index ({ 0, 1 }) / 1.5f);
        s.index_put_ ({ 0, 2 }, torch::tanh (s.index ({ 0, 2 }) / 2.0f));
        s.index_put_ ({ 0, 3 }, torch::tanh (s.index ({ 0, 3 }) / 2.0f));
        return s;
    }

    std::pair<torch::Tensor, torch::Tensor>
    forward (const torch::Tensor &clusters_t, const torch::Tensor &state_t)
    {
        torch::Tensor pooled;
        if (clusters_t.size (1) > 0)
        {
            auto c_norm = torch::tanh (clusters_t / 3.0f);
            auto p = torch::tanh (point_fc1->forward (c_norm));
            p = torch::tanh (point_fc2->forward (p));
            pooled = std::get<0> (p.max (1));
        }
        else
        {
            pooled = torch::zeros ({ 1, 64 }, state_t.options ());
        }

        auto norm_s = normalize_state (state_t);
        auto combined = torch::cat ({ pooled, norm_s }, /*dim=*/1);

        auto a_hid = torch::tanh (actor_fc->forward (combined));
        auto mean = torch::tanh (actor_mean->forward (a_hid));

        auto c_hid = torch::tanh (critic_fc->forward (combined));
        auto value = critic_val->forward (c_hid);

        return { mean, value };
    }
};
TORCH_MODULE (ActorCritic);

// ============================================================================
// Online TD(lambda) Obstacle Avoider
// ============================================================================
class RLObstacleAvoider
{
  public:
    explicit RLObstacleAvoider (float max_steer_rad = 0.5236f,
                                bool inference_only = false)
        : max_steer_rad_ (max_steer_rad), inference_only_ (inference_only),
          policy_ (ActorCritic ())
    {
        static std::once_flag thread_init_flag;
        std::call_once (
            thread_init_flag,
            [] () { // Prevent OpenMP thread thrashing on Raspberry Pi 5 ARM cores
                at::set_num_threads (1);
                at::set_num_interop_threads (1);
            });

        if (inference_only_)
        {
            policy_->eval ();
        }
        init_traces ();
    }

    float on_lidar_clusters_callback (
        const std::vector<Cluster2D> &clusters,
        torch::Tensor clusters_t, // [1, K, 2]
        torch::Tensor state_t,    //: heading_err, speed, goal_dx, goal_dy
        float heading_err_rad, float forward_speed_mps, bool hard_crash,
        bool trap_detected)
    {
        bool done = hard_crash || trap_detected;
        float goal_dx = state_t.index ({ 0, 2 }).item<float> ();
        float goal_dy = state_t.index ({ 0, 3 }).item<float> ();
        float goal_dist = std::hypot (goal_dx, goal_dy);

        // 1. Online TD(lambda) Update from previous 10Hz step
        if (!inference_only_ && has_prev_step_)
        {
            float r
                = compute_reward (clusters, heading_err_rad, forward_speed_mps,
                                  goal_dist, hard_crash, trap_detected);

            float next_val = 0.0f;
            if (!done)
            {
                torch::NoGradGuard no_grad;
                next_val = std::get<1> (policy_->forward (clusters_t, state_t))
                               .item<float> ();
            }

            update_td_lambda (r, next_val, done);
        }

        if (done)
        {
            has_prev_step_ = false;
            prev_goal_dist_ = -1.0f;
            reset_traces ();
            return 0.0f;
        }

        // 2. Policy Forward Pass
        torch::Tensor chosen_action;
        {
            torch::NoGradGuard no_grad;
            auto [mean, _] = policy_->forward (clusters_t, state_t);
            if (inference_only_)
            {
                chosen_action = mean;
            }
            else
            {
                auto std = torch::exp (policy_->log_std);
                auto noise = torch::randn_like (mean);
                chosen_action = torch::clamp (mean + std * noise, -1.0f, 1.0f);
            }
        }

        if (!inference_only_)
        {
            prev_clusters_ = clusters_t.detach ().clone ();
            prev_state_ = state_t.detach ().clone ();
            prev_action_ = chosen_action.detach ().clone ();
            prev_goal_dist_ = goal_dist;
            has_prev_step_ = true;
        }

        return chosen_action.item<float> () * max_steer_rad_;
    }

    void set_inference_only (bool inference_only)
    {
        inference_only_ = inference_only;
        if (inference_only_)
        {
            policy_->eval ();
            has_prev_step_ = false;
            reset_traces ();
        }
        else
        {
            policy_->train ();
        }
    }

    void save_weights (const std::string &path)
    {
        torch::save (policy_, path);
    }
    void load_weights (const std::string &path)
    {
        torch::load (policy_, path);
        reset_traces ();
        has_prev_step_ = false;
    }

  private:
    float compute_inflated_clearance (float cx, float cy) const
    {
        float half_l
            = ROBOT_HALFLENGTH + CENTROID_INFLATE; // local x axis (forward)
        float half_w
            = ROBOT_HALFWIDTH + CENTROID_INFLATE; // local y axis (lateral)
        float dx = std::abs (cx) - half_l;
        float dy = std::abs (cy) - half_w;
        float outside_dist
            = std::hypot (std::max (dx, 0.0f), std::max (dy, 0.0f));
        float inside_dist = std::min (std::max (dx, dy), 0.0f);
        return outside_dist + inside_dist;
    }

    float compute_reward (const std::vector<Cluster2D> &clusters,
                          float heading_err_rad, float forward_speed_mps,
                          float goal_dist, bool hard_crash, bool trap_detected)
    {
        if (hard_crash)
            return -20.0f;
        if (trap_detected)
            return -12.0f;

        float progress_reward = (prev_goal_dist_ >= 0.0f)
                                    ? (prev_goal_dist_ - goal_dist) * 3.0f
                                    : 0.0f;
        float heading_reward = std::cos (heading_err_rad) * 0.25f;
        float speed_reward = forward_speed_mps * 0.15f;

        float min_clearance = 5.0f;
        for (const auto &c : clusters)
        {
            float d = compute_inflated_clearance (c.x, c.y);
            if (d < min_clearance)
                min_clearance = d;
        }

        const float safety_margin = 0.30f;
        float clearance_penalty = 0.0f;
        if (min_clearance < safety_margin)
        {
            float ratio = (safety_margin - std::max (min_clearance, 0.0f))
                          / safety_margin;
            clearance_penalty = -2.5f * (ratio * ratio);
        }

        float steer_penalty = -0.08f * std::abs (prev_action_.item<float> ());
        return progress_reward + heading_reward + speed_reward
               + clearance_penalty + steer_penalty;
    }

    void init_traces ()
    {
        torch::NoGradGuard no_grad;
        actor_traces_.clear ();
        critic_traces_.clear ();
        for (const auto &p : policy_->parameters ())
        {
            actor_traces_.push_back (torch::zeros_like (p));
            critic_traces_.push_back (torch::zeros_like (p));
        }
    }

    void reset_traces ()
    {
        torch::NoGradGuard no_grad;
        for (auto &z : actor_traces_)
            z.zero_ ();
        for (auto &z : critic_traces_)
            z.zero_ ();
    }

    void update_td_lambda (float reward, float next_val, bool done)
    {
        const float gamma = 0.96f;
        const float lambda = 0.85f;
        const float lr_actor = 1.5e-4f;
        const float lr_critic = 5.0e-4f;

        auto [mean, value] = policy_->forward (prev_clusters_, prev_state_);
        float curr_val = value.item<float> ();

        float raw_delta = reward + (done ? 0.0f : gamma * next_val) - curr_val;
        float delta = std::clamp (raw_delta, -2.5f, 2.5f);

        auto params = policy_->parameters ();

        // 1. Critic backward pass (accumulate critic traces ONLY, do NOT modify weights yet)
        policy_->zero_grad ();
        value.backward ({}, /*retain_graph=*/true);
        {
            torch::NoGradGuard no_grad;
            for (size_t i = 0; i < params.size (); ++i)
            {
                if (params[i].grad ().defined ())
                {
                    critic_traces_[i]
                        .mul_ (gamma * lambda)
                        .add_ (params[i].grad ());
                }
                else
                {
                    critic_traces_[i].mul_ (gamma * lambda);
                }
            }
        }

        // 2. Actor backward pass (safe to run now because weights are still version 4)
        auto std = torch::exp (policy_->log_std);
        auto var = std.pow (2);
        auto log_prob = -0.5f
                        * (((prev_action_ - mean).pow (2) / var)
                           + 2.0f * policy_->log_std + std::log (2.0f * M_PI));

        policy_->zero_grad ();
        log_prob.backward ();
        {
            torch::NoGradGuard no_grad;
            for (size_t i = 0; i < params.size (); ++i)
            {
                if (params[i].grad ().defined ())
                {
                    actor_traces_[i]
                        .mul_ (gamma * lambda)
                        .add_ (params[i].grad ());
                }
                else
                {
                    actor_traces_[i].mul_ (gamma * lambda);
                }
            }

            // 3. Apply both parameter updates in-place AFTER all backward passes complete
            for (size_t i = 0; i < params.size (); ++i)
            {
                params[i].add_ (critic_traces_[i], lr_critic * delta);
                params[i].add_ (actor_traces_[i], lr_actor * delta);
            }
            policy_->log_std.clamp_ (-2.0f, -0.5f);
        }
    }

    void update_td_lambdaaaa (float reward, float next_val, bool done)
    {
        const float gamma = 0.96f;
        const float lambda = 0.85f;
        const float lr_actor = 1.5e-4f;
        const float lr_critic = 5.0e-4f;
        auto [mean, value] = policy_->forward (prev_clusters_, prev_state_);
        float curr_val = value.item<float> ();
        float raw_delta = reward + (done ? 0.0f : gamma * next_val) - curr_val;
        float delta = std::clamp (raw_delta, -2.5f, 2.5f);
        // Critic eligibility trace update
        policy_->zero_grad ();
        value.backward ({}, true);
        {
            torch::NoGradGuard no_grad;
            auto params = policy_->parameters ();
            for (size_t i = 0; i < params.size (); ++i)
            {
                if (params[i].grad ().defined ())
                {
                    critic_traces_[i]
                        .mul_ (gamma * lambda)
                        .add_ (params[i].grad ());
                    params[i].add_ (critic_traces_[i], lr_critic * delta);
                }
            }
        }
        // Actor eligibility trace update
        auto std = torch::exp (policy_->log_std);
        auto var = std.pow (2);
        auto log_prob = -0.5f
                        * (((prev_action_ - mean).pow (2) / var)
                           + 2.0f * policy_->log_std + std::log (2.0f * M_PI));
        policy_->zero_grad ();
        log_prob.backward ();
        {
            torch::NoGradGuard no_grad;
            auto params = policy_->parameters ();
            for (size_t i = 0; i < params.size (); ++i)
            {
                if (params[i].grad ().defined ())
                {
                    actor_traces_[i]
                        .mul_ (gamma * lambda)
                        .add_ (params[i].grad ());
                    params[i].add_ (actor_traces_[i], lr_actor * delta);
                }
            }
            policy_->log_std.clamp_ (-2.0f, -0.5f);
        }
    }
    float max_steer_rad_;
    bool inference_only_;
    ActorCritic policy_;
    std::vector<torch::Tensor> actor_traces_;
    std::vector<torch::Tensor> critic_traces_;
    bool has_prev_step_ = false;
    float prev_goal_dist_ = -1.0f;
    torch::Tensor prev_clusters_, prev_state_, prev_action_;
};
} // namespace rl_avoider
