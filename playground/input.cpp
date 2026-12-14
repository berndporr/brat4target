// Allocate once before the 100ms control/training loop
auto clusters_t = torch::zeros({1, K, 2}, torch::kFloat32);
auto state_t    = torch::zeros({1, 4}, torch::kFloat32);

float* c_ptr = clusters_t.data_ptr<float>();
float* s_ptr = state_t.data_ptr<float>();

// Inside your 100ms loop: overwrite in-place (0 heap allocations)
for (int i = 0; i < K; ++i) {
    c_ptr[i * 2 + 0] = clusters[i].x;
    c_ptr[i * 2 + 1] = clusters[i].y;
}
s_ptr[0] = heading_error_rad;
s_ptr[1] = current_speed;
s_ptr[2] = goal_dx;
s_ptr[3] = goal_dy;
