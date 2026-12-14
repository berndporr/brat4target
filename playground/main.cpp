#include "ActorCriticTD0.h"
#include <iostream>
#include <torch/torch.h>
#include <vector>

// ---------------------------------------------------------
// 1. Environment & Reward Logic
// ---------------------------------------------------------
struct Cluster2D
{
    float x; // Ego-centric X (forward, normalized by max LiDAR range)
    float y; // Ego-centric Y (left, normalized by max LiDAR range)
};
// Keep empty cluster slots padded with (0.0f, 0.0f) (or (-5.0f, 0.0f) if behind the robot):
//
// With (0.0f, 0.0f), both ReLU(-0.2*0 + 1.0*0) and ReLU(-0.2*0 - 1.0*0)
// evaluate to 0.0f, so empty slots never trigger false left or right steering.

struct EnvStepOutput
{
    torch::Tensor next_clusters; // [1, K, 2]
    torch::Tensor next_state;    // [1, 4]
    float reward;
    bool done;
    bool timeout;
};

class AvoidanceEnv
{
  public:
    int K = 10;
    int state_dim
        = 4; // e.g., [heading_error_rad, current_speed, goal_dx, goal_dy]
    int step_count = 0;
    const int max_steps = 100;

    std::pair<torch::Tensor, torch::Tensor> reset ()
    {
        step_count = 0;
        // TODO: Reset your simulator and return initial normalized {clusters [1, K, 2], robot_state}
        return { torch::zeros ({ 1, K, 2 }), torch::zeros ({ 1, state_dim }) };
    }

    EnvStepOutput step (float steering_cmd, bool signaled_success)
    {
        step_count++;

        // TODO: 1. Advance your robot physics using steering_cmd (scaled to max steer angle)
        // TODO: 2. Run k-means on 2D LiDAR points -> get ego-centric clusters
        // TODO: 3. Check ground-truth simulator flags:
        bool hard_crash = false; // True if collision occurred
        bool obstacle_passed
            = false; // True if obstacle is cleared/behind robot
        float heading_error_rad = 0.0f; // abs(current_heading - goal_heading)
        std::vector<Cluster2D> clusters (K, { 1.0f, 1.0f });

        auto [reward, terminated] = compute_reward (
            steering_cmd, signaled_success, heading_error_rad, clusters,
            hard_crash, obstacle_passed);

        bool timeout = (!terminated && step_count >= max_steps);
        bool done = terminated || timeout;

        // Convert clusters & robot state to tensors
        auto next_clusters = torch::zeros ({ 1, K, 2 }, torch::kFloat32);
        auto next_state = torch::zeros ({ 1, state_dim }, torch::kFloat32);
        // TODO: Populate next_clusters and next_state tensors

        return { next_clusters, next_state, reward, done, timeout };
    }

  private:
    std::pair<float, bool> compute_reward (
        float steering_cmd, bool signaled_success, float heading_error_rad,
        const std::vector<Cluster2D> &clusters, bool hard_crash,
        bool obstacle_passed, float heading_tol_rad = 0.08f,
        float safe_margin_norm = 0.15f // e.g., 0.4m / max_lidar_range
    )
    {
        if (hard_crash)
        {
            return { -10.0f, true };
        }

        bool aligned_with_goal
            = std::abs (heading_error_rad) < heading_tol_rad;
        bool truly_complete = obstacle_passed && aligned_with_goal;

        if (signaled_success)
        {
            if (truly_complete)
            {
                return {
                    +10.0f, true
                }; // True Positive: obstacle cleared, heading aligned, signaled
            }
            else
            {
                return { -2.0f,
                         false }; // False Positive: premature signal penalty
            }
        }

        float reward = 0.0f;
        float heading_weight = obstacle_passed ? 0.5f : 0.1f;
        reward -= heading_weight * std::abs (heading_error_rad);
        reward -= 0.05f * (steering_cmd * steering_cmd);

        for (const auto &c : clusters)
        {
            float dist = std::hypot (c.x, c.y);
            if (dist < safe_margin_norm)
            {
                reward -= 0.5f * (safe_margin_norm - dist);
            }
        }

        // Encourage timely signaling once truly complete
        reward -= truly_complete ? 0.05f : 0.01f;
        return { reward, false };
    }
};

int main ()
{
    torch::set_num_threads (1);

    // Hyperparameters for 100-step max episodes with TD(lambda)
    const int total_episodes = 3000;
    const float gamma = 0.975f;
    const float lambda
        = 0.85f; // Trace decay (0.8 - 0.9 works great for 100-step episodes)
    const float lr = 5e-4f;
    const float ent_coef = 0.01f;

    AvoidanceEnv env;
    ActorCriticTD0 policy (env.state_dim);

    // Use plain SGD without momentum (eligibility traces already provide temporal smoothing)
    torch::optim::SGD optimizer (policy->parameters (),
                                 torch::optim::SGDOptions (lr));

    auto params = policy->parameters ();

    // Allocate eligibility trace tensors matching every parameter shape
    std::vector<torch::Tensor> z_actor, z_critic;
    for (const auto &p : params)
    {
        z_actor.push_back (torch::zeros_like (p));
        z_critic.push_back (torch::zeros_like (p));
    }

    float running_reward = 0.0f;

    for (int ep = 1; ep <= total_episodes; ++ep)
    {
        // 1. Reset eligibility traces at the start of every episode
        for (size_t i = 0; i < params.size (); ++i)
        {
            z_actor[i].zero_ ();
            z_critic[i].zero_ ();
        }

        auto [clusters, state] = env.reset ();
        float ep_reward = 0.0f;
        bool done = false;

        while (!done)
        {
            auto start = std::chrono::steady_clock::now ();
            // 2. Forward pass on current state s_t
            auto [steer_t, succ_t, log_prob, entropy, value]
                = policy->forward_step (clusters, state);

            // 3. Step simulator
            float steer_cmd = steer_t.item<float> ();
            bool signaled_success = succ_t.item<float> () > 0.5f;
            auto out = env.step (steer_cmd, signaled_success);

            // 4. Compute 1-step TD error: delta = r_t + gamma * V(s_{t+1}) - V(s_t)
            bool true_terminal = out.done && !out.timeout;
            float next_value
                = true_terminal
                      ? 0.0f
                      : policy
                            ->predict_value (out.next_clusters, out.next_state)
                            .item<float> ();
            float td_error
                = out.reward + gamma * next_value - value.item<float> ();

            // 5. Compute Critic gradient: grad V(s_t) and update Critic trace
            optimizer.zero_grad ();
            value.backward ({}, /*retain_graph=*/true);
            {
                torch::NoGradGuard no_grad;
                for (size_t i = 0; i < params.size (); ++i)
                {
                    if (params[i].grad ().defined ())
                    {
                        z_critic[i]
                            .mul_ (gamma * lambda)
                            .add_ (params[i].grad ());
                    }
                }
            }

            // 6. Compute Actor gradient: grad log_pi(a_t|s_t) and update Actor trace
            optimizer.zero_grad ();
            log_prob.backward ({}, /*retain_graph=*/true);
            {
                torch::NoGradGuard no_grad;
                for (size_t i = 0; i < params.size (); ++i)
                {
                    if (params[i].grad ().defined ())
                    {
                        z_actor[i]
                            .mul_ (gamma * lambda)
                            .add_ (params[i].grad ());
                    }
                }
            }

            // 7. Compute Entropy gradient (for exploration bonus)
            optimizer.zero_grad ();
            auto ent_loss = -ent_coef * entropy;
            ent_loss.backward ();

            // 8. Combine TD-scaled traces into parameter .grad() for SGD step
            {
                torch::NoGradGuard no_grad;
                for (size_t i = 0; i < params.size (); ++i)
                {
                    // Total gradient = -td_error * (z_actor + z_critic) + ent_grad
                    auto trace_grad = -td_error * (z_actor[i] + z_critic[i]);
                    if (params[i].grad ().defined ())
                    {
                        params[i].mutable_grad ().add_ (trace_grad);
                    }
                    else
                    {
                        params[i].mutable_grad () = trace_grad;
                    }
                }
            }

            // 9. Clip combined gradient & step SGD (Batch Size = 1)
            torch::nn::utils::clip_grad_norm_ (params, 0.5f);
            optimizer.step ();

            clusters = out.next_clusters;
            state = out.next_state;
            ep_reward += out.reward;
            done = out.done;
            auto end = std::chrono::steady_clock::now ();
            std::chrono::duration<double> elapsed = end - start;
            std::cout << std::format (
                "{} sec.\n",
                elapsed.count ());
        }

        running_reward = (ep == 1)
                             ? ep_reward
                             : (0.98f * running_reward + 0.02f * ep_reward);

        if (ep % 100 == 0)
        {
            std::cout << "Episode: " << ep << "/" << total_episodes
                      << " | Running Reward: " << running_reward << std::endl;
        }

        if (ep % 500 == 0)
        {
            torch::save (policy, "td_lambda_avoidance_policy.pt");
        }
    }

    return 0;
}
