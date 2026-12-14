# TD avoider
Work in progress. This is a candiated to be used as a smart avoider which learns about obstacle constellations.

This architecture is a PointNet-style Actor-Critic network designed to process a variable number of 2D obstacle clusters (K) alongside a fixed-size robot state vector (S).

## Key Architectural Stages

 - Permutation-Invariant Obstacle Encoder:
	* Point-wise Convolutions: By transposing the input clusters to [1, 2, K] and applying 1x1 convolutions (conv1 and conv2), the network processes each of the K obstacle points independently using shared weights.
	* Symmetric Aggregation: Global max pooling (torch::max(x, 2)) collapses the K dimension into a fixed [1, 64] embedding, making the representation invariant to the ordering and count of detected obstacles.
• Multimodal Feature Fusion:
	* The [1, 64] spatial obstacle embedding is concatenated with the robot's internal state (robot_state) and passed through fc_shared to produce a unified [1, 64] latent representation.
	
 - Multi-Head Actor-Critic Outputs:
	* Continuous Steering Actor: Predicts a bounded mean action via tanh and samples from a diagonal Gaussian distribution parameterised by the standalone learnable scalar steering_log_std.
	* Discrete Success Head: Outputs a logit passed through sigmoid to sample a binary termination or success flag.
	* Value Critic: Estimates the scalar state value V(s) directly from the shared latent features for TD(0) updates.


![alt tag](network.png)


Here is the network topology annotated with exact tensor shapes at every operation, assuming a batch size of 1, K obstacle clusters, and a robot state vector of dimension S (robot_state_dim).

## Tensor Shape Breakdown


|Stage / Operation|Layer / Function|Input Shape|Output Shape|
|-----------------|----------------|-----------|------------|
|Obstacle Input   |clusters        |—          |[1, K, 2]   |
|Axis Swap        |clusters.transpose(1, 2)|[1, K, 2]|[1, 2, K]|
|Point Feature 1  |relu(conv1(x))  |[1, 2, K]  |[1, 32, K]|
|Point Feature 2  |relu(conv2(x))  |[1, 32, K] |[1, 64, K]|
|Symmetric Pool   |std::get<0>(torch::max(x, 2))|[1, 64, K]|[1, 64]|
|State Input      |robot_state     |—          |[1, S]|
|Feature Concat|torch::cat({obstacle_feat, robot_state}, -1)|[1, 64], [1, S]|[1, 64 + S]|
|Shared Latent|relu(fc_shared(combined))|[1, 64 + S]|[1, 64]|
|Steering Mean|tanh(steering_mean(feat))|[1, 64]|[1, 1]|
|Steering Sample|(mean + exp(log_std) * randn).detach()|[1, 1], [1]|[1, 1] (detached)|
|Success Output|sigmoid(success_logit(feat)) → sample|[1, 64]|[1, 1]|
|Critic Value|critic_value(feat)|[1, 64]|[1, 1]|


## Key Shape Details

 - Broadcasting steering_log_std: Your learnable parameter steering_log_std has shape [1] (1D), while mean has shape [1, 1] (2D). LibTorch automatically broadcasts std across the batch dimension during mean + std * torch::randn_like(mean) to produce [1, 1].
 - Edge Case (K = 0): Because torch::max(x, 2) reduces over the K axis, passing an empty obstacle tensor ([1, 0, 2]) will throw a runtime error in LibTorch unless guarded with a dummy zero-padded cluster ([1, 1, 2]).

Yes, this network is well-suited for transfer and reuse across similar environments, primarily because its PointNet encoder decouples spatial obstacle processing from fixed sensor layouts.

## Why It Generalizes Well

• Obstacle Count & Order Invariance: Because conv1 and conv2 share weights across every cluster and torch::max aggregates globally, the model handles any number of obstacles (K) in any order without retraining.
• Spatial Feature Reuse: As long as the 2D cluster coordinates remain in the same reference frame (e.g., ego-centric relative (x, y)), the learned obstacle features transfer directly to new layouts, room shapes, or obstacle densities.

## Constraints & When It Will Fail

To reuse the weights without retraining, the target environment must preserve these exact invariants:
• Coordinate Frame & Units: If clusters are normalized (e.g., to meters or sensor range), the new scenario must use the exact same scaling and origin.
• Robot State Definition (S): The robot_state vector must keep the same size, feature ordering, and physical units (e.g., velocity, heading error).
• Kinematics & Action Scale: Because steering_mean uses tanh ([-1, 1]), the physical steering limits and turning dynamics of the robot must remain comparable; otherwise, the policy will over- or under-steer.
• Task Horizon & Reward Structure: The critic_value and success_logit heads are calibrated to the original goal distance and reward scale. Significantly longer paths or altered success criteria will cause value estimation drift until fine-tuned.

## Recommended Reuse Strategies

1. Zero-Shot Deployment: If only the obstacle positions, shapes, or counts change (e.g., moving from a sparse test course to a cluttered corridor with the same robot), deploy the trained weights directly.
2. Fine-Tuning with Frozen Encoder: If the robot's dynamics, goal criteria, or reward weights change slightly, freeze conv1 and conv2 so the model retains its spatial obstacle perception, and fine-tune fc_shared and the output heads on the new task.
3. Domain Randomization: If you have not finished training yet, varying obstacle density, sensor noise, and dynamics slightly during training will make the resulting weights much more transferable.
If you'd like, let me know:
• What changes in the new scenario (e.g., different robot hardware, new sensor type, or denser obstacles)
• How your clusters and robot_state inputs are normalized
I can help you plan whether to deploy zero-shot or fine-tune specific layers.
