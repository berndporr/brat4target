struct ActorCriticImpl : torch::nn::Module {
    // PointNet feature extractor
    torch::nn::Linear point_fc1{nullptr}, point_fc2{nullptr};
    
    // Separate heads prevent actor/critic trace interference during online updates
    torch::nn::Linear actor_fc{nullptr}, actor_mean{nullptr};
    torch::nn::Linear critic_fc{nullptr}, critic_val{nullptr};
    torch::Tensor log_std;

    ActorCriticImpl() {
        point_fc1  = register_module("point_fc1",  torch::nn::Linear(2, 32));
        point_fc2  = register_module("point_fc2",  torch::nn::Linear(32, 64));

        // Dedicated Actor branch
        actor_fc   = register_module("actor_fc",   torch::nn::Linear(64 + 4, 64));
        actor_mean = register_module("actor_mean", torch::nn::Linear(64, 1));

        // Dedicated Critic branch
        critic_fc  = register_module("critic_fc",  torch::nn::Linear(64 + 4, 64));
        critic_val = register_module("critic_val", torch::nn::Linear(64, 1));

        log_std    = register_parameter("log_std", torch::full({1, 1}, -1.2f));
    }

    struct ActorCriticImpl : torch::nn::Module {
    torch::nn::Linear point_fc1{nullptr}, point_fc2{nullptr};
    torch::nn::Linear actor_fc{nullptr}, actor_mean{nullptr};
    torch::nn::Linear critic_fc{nullptr}, critic_val{nullptr};
    torch::Tensor log_std;

    ActorCriticImpl() {
        point_fc1  = register_module("point_fc1",  torch::nn::Linear(2, 32));
        point_fc2  = register_module("point_fc2",  torch::nn::Linear(32, 64));

        actor_fc   = register_module("actor_fc",   torch::nn::Linear(64 + 4, 64));
        actor_mean = register_module("actor_mean", torch::nn::Linear(64, 1));

        critic_fc  = register_module("critic_fc",  torch::nn::Linear(64 + 4, 64));
        critic_val = register_module("critic_val", torch::nn::Linear(64, 1));

        log_std    = register_parameter("log_std", torch::full({1, 1}, -1.2f));

        prewire_reflex_weights();
    }

    void prewire_reflex_weights() {
        torch::NoGradGuard no_grad;

        // 1. Initialize all layers with small noise so unused neurons remain plastic for RL
        for (auto& p : parameters()) {
            torch::nn::init::normal_(p, 0.0, 0.03);
        }
        log_std.fill_(-1.2f);

        // 2. point_fc1: [32, 2] -> Input is tanh([x/3, y/3])
        // Neuron 0: fires strongly when obstacle is on LEFT (+x) and CLOSE (+y small)
        // Neuron 1: fires strongly when obstacle is on RIGHT (-x) and CLOSE (+y small)
        point_fc1->weight.index_put_({0, 0},  2.5f); // +x (left)
        point_fc1->weight.index_put_({0, 1}, -1.5f); // closer y -> higher activation
        point_fc1->bias.index_put_({0},       0.2f);

        point_fc1->weight.index_put_({1, 0}, -2.5f); // -x (right)
        point_fc1->weight.index_put_({1, 1}, -1.5f); // closer y -> higher activation
        point_fc1->bias.index_put_({1},       0.2f);

        // 3. point_fc2: [64, 32] -> Pass through strongest left (0) and right (1) threats to max-pool
        point_fc2->weight.index_put_({0, 0}, 2.0f);
        point_fc2->weight.index_put_({1, 1}, 2.0f);

        // 4. actor_fc: [64, 68] -> Combine pooled[0..63] + norm_state[64..67]
        // Neuron 0 computes net lateral threat: (Left Threat - Right Threat) + gentle goal heading pull
        actor_fc->weight.index_put_({0, 0},   1.5f);  // Left obstacle threat
        actor_fc->weight.index_put_({0, 1},  -1.5f);  // Right obstacle threat
        actor_fc->weight.index_put_({0, 64},  0.8f);  // state[0]: heading_error_rad / pi

        // 5. actor_mean: [1, 64] -> Invert net threat so Left Threat (+1) -> Steer Right (-1)
        actor_mean->weight.index_put_({0, 0}, -1.2f);
        actor_mean->bias.index_put_({0},       0.0f);
    }

    torch::Tensor normalize_state(const torch::Tensor& state_t) {
        auto s = state_t.clone();
        s.index_put_({0, 0}, s.index({0, 0}) / static_cast<float>(M_PI));
        s.index_put_({0, 1}, s.index({0, 1}) / 1.5f);
        s.index_put_({0, 2}, torch::tanh(s.index({0, 2}) / 2.0f));
        s.index_put_({0, 3}, torch::tanh(s.index({0, 3}) / 2.0f));
        return s;
    }

    std::pair<torch::Tensor, torch::Tensor> forward(const torch::Tensor& clusters_t, const torch::Tensor& state_t) {
        torch::Tensor pooled;
        if (clusters_t.size(1) > 0) {
            auto c_norm = torch::tanh(clusters_t / 3.0f);
            // tanh keeps eligibility traces smooth and prevents dead ReLUs online
            auto p = torch::tanh(point_fc1->forward(c_norm));
            p = torch::tanh(point_fc2->forward(p));
            pooled = std::get<0>(p.max(1));
        } else {
            pooled = torch::zeros({1, 64}, state_t.options());
        }

        auto norm_s   = normalize_state(state_t);
        auto combined = torch::cat({pooled, norm_s}, /*dim=*/1);

        auto a_hid = torch::tanh(actor_fc->forward(combined));
        auto mean  = torch::tanh(actor_mean->forward(a_hid));

        auto c_hid = torch::tanh(critic_fc->forward(combined));
        auto value = critic_val->forward(c_hid);

        return {mean, value};
    }
};
TORCH_MODULE(ActorCritic);

class Pi5TDLambdaObstacleAvoider {
public:
    Pi5TDLambdaObstacleAvoider(
        float max_steer_rad = 0.5236f,
        bool inference_only = false,
        float residual_blend = 0.5f
    ) : max_steer_rad_(max_steer_rad),
        inference_only_(inference_only),
        residual_blend_(residual_blend),
        policy_(ActorCritic())
    {
        at::set_num_threads(1);
        at::set_num_interop_threads(1);

        warmstart_behavioral_cloning(150);
        init_traces();
    }

    float on_lidar_clusters_callback(
        const std::vector<Cluster2D>& clusters,
        torch::Tensor clusters_t,   // [1, K, 2]
        torch::Tensor state_t,      //: heading_err, speed, goal_dx, goal_dy
        float heading_err_rad,
        float forward_speed_mps,
        bool hard_crash,
        bool trap_detected
    ) {
        bool done       = hard_crash || trap_detected;
        float goal_dx   = state_t.index({0, 2}).item<float>();
        float goal_dy   = state_t.index({0, 3}).item<float>();
        float goal_dist = std::hypot(goal_dx, goal_dy);

        // 1. Online TD(lambda) Update using transition (s_{t-1}, a_{t-1}) -> (r_t, s_t)
        if (!inference_only_ && has_prev_step_) {
            float r = compute_reward(
                clusters, heading_err_rad, forward_speed_mps,
                goal_dist, hard_crash, trap_detected
            );

            float next_val = 0.0f;
            if (!done) {
                torch::NoGradGuard no_grad;
                next_val = std::get<1>(policy_->forward(clusters_t, state_t)).item<float>();
            }

            update_td_lambda(r, next_val, done);
        }

        if (done) {
            has_prev_step_  = false;
            prev_goal_dist_ = -1.0f;
            reset_traces(); // Prevent crash traces from leaking into next run
            return 0.0f;
        }

        // 2. Forward pass & Action Selection
        float prior_norm = compute_heuristic_steer(clusters, heading_err_rad);
        torch::Tensor chosen_nn_action;

        {
            torch::NoGradGuard no_grad;
            auto [nn_mean, _] = policy_->forward(clusters_t, state_t);
            if (inference_only_) {
                chosen_nn_action = nn_mean;
            } else {
                auto std   = torch::exp(policy_->log_std);
                auto noise = torch::randn_like(nn_mean);
                chosen_nn_action = torch::clamp(nn_mean + std * noise, -1.0f, 1.0f);
            }
        }

        if (!inference_only_) {
            prev_clusters_  = clusters_t.detach().clone();
            prev_state_     = state_t.detach().clone();
            prev_action_    = chosen_nn_action.detach().clone();
            prev_goal_dist_ = goal_dist;
            has_prev_step_  = true;
        }

        float nn_val = chosen_nn_action.item<float>();
        float final_norm_steer = std::clamp(
            residual_blend_ * prior_norm + (1.0f - residual_blend_) * nn_val,
            -1.0f, 1.0f
        );

        return final_norm_steer * max_steer_rad_;
    }

    void save_weights(const std::string& path) { torch::save(policy_, path); }
    void load_weights(const std::string& path) { torch::load(policy_, path); }

private:
    void init_traces() {
        torch::NoGradGuard no_grad;
        actor_traces_.clear();
        critic_traces_.clear();
        for (const auto& p : policy_->parameters()) {
            actor_traces_.push_back(torch::zeros_like(p));
            critic_traces_.push_back(torch::zeros_like(p));
        }
    }

    void reset_traces() {
        torch::NoGradGuard no_grad;
        for (auto& z : actor_traces_)  z.zero_();
        for (auto& z : critic_traces_) z.zero_();
    }

    void update_td_lambda(float reward, float next_val, bool done) {
        const float gamma        = 0.96f;
        const float lambda       = 0.85f; // Trace decay (~0.65s memory at 10Hz)
        const float lr_actor     = 1.5e-4f;
        const float lr_critic    = 5.0e-4f;

        // Forward pass on previous state WITH gradients enabled
        auto [mean, value] = policy_->forward(prev_clusters_, prev_state_);
        float curr_val = value.item<float>();

        // TD Error: delta = r + gamma * V(s') - V(s)
        float raw_delta = reward + (done ? 0.0f : gamma * next_val) - curr_val;
        // Clamp TD error so crash penalties (-20) don't blow up neural weights
        float delta = std::clamp(raw_delta, -2.5f, 2.5f);

        // 1. Compute Critic Gradients: grad(V(s))
        policy_->zero_grad();
        value.backward({}, /*retain_graph=*/true);

        {
            torch::NoGradGuard no_grad;
            auto params = policy_->parameters();
            for (size_t i = 0; i < params.size(); ++i) {
                if (params[i].grad().defined()) {
                    // z_v <- gamma * lambda * z_v + grad(V(s))
                    critic_traces_[i].mul_(gamma * lambda).add_(params[i].grad());
                    // w <- w + lr_critic * delta * z_v
                    params[i].add_(critic_traces_[i], lr_critic * delta);
                }
            }
        }

        // 2. Compute Actor Gradients: grad(log pi(a|s))
        auto std = torch::exp(policy_->log_std);
        auto var = std.pow(2);
        auto log_prob = -0.5f * (((prev_action_ - mean).pow(2) / var) +
                                 2.0f * policy_->log_std + std::log(2.0f * M_PI));

        policy_->zero_grad();
        log_prob.backward();

        {
            torch::NoGradGuard no_grad;
            auto params = policy_->parameters();
            for (size_t i = 0; i < params.size(); ++i) {
                if (params[i].grad().defined()) {
                    // z_theta <- gamma * lambda * z_theta + grad(log pi(a|s))
                    actor_traces_[i].mul_(gamma * lambda).add_(params[i].grad());
                    // theta <- theta + lr_actor * delta * z_theta
                    params[i].add_(actor_traces_[i], lr_actor * delta);
                }
            }
            // Keep exploration std bounded so it doesn't collapse or explode
            policy_->log_std.clamp_(-2.0f, -0.5f);
        }
    }

    float compute_reward(
        const std::vector<Cluster2D>& clusters,
        float heading_err_rad,
        float forward_speed_mps,
        bool hard_crash,
        bool trap_detected
	) {
        if (hard_crash) return -15.0f;
        if (trap_detected) return -10.0f;
	
        // Find closest cluster distance
        float min_dist = 10.0f;
        for (const auto& c : clusters) {
            float d = std::hypot(c.x, c.y);
            if (d < min_dist) min_dist = d;
        }
	
        // Progress toward goal + speed incentive
        float heading_reward = std::cos(heading_err_rad) * 0.5f;
        float speed_reward = forward_speed_mps * 0.2f;
	
        // Smooth proximity penalty when closer than 1.5m
	
	float clearance_penalty = (min_dist < 1.5f) ? -1.5f * (1.5f - min_dist) : 0.0f;
	
        // Penalize jerky steering changes
        float steer_penalty = -0.05f * std::abs(prev_action_.item<float>());
	
        return heading_reward + speed_reward + clearance_penalty + steer_penalty;
    }

    float max_steer_rad_;
    bool inference_only_;
    float residual_blend_;
    ActorCritic policy_;

    std::vector<torch::Tensor> actor_traces_;
    std::vector<torch::Tensor> critic_traces_;

    bool has_prev_step_ = false;
    float prev_goal_dist_ = -1.0f;
    torch::Tensor prev_clusters_, prev_state_, prev_action_;
};
