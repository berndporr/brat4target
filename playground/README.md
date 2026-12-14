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
