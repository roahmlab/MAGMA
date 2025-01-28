%% Regular Kinova Constraints

q_min_i = (2 * pi / 360) * [-1e19, -128.9, -1e19, -147.8, -1e19, -120.3, -1e19];
q_max_i = (2 * pi / 360) * [1e19, 128.9, 1e19, 147.8, 1e19, 120.3, 1e19];

qd_min_i = (2 * pi / 360) * [-100, -100, -100, -100, -180, -180, -180];
qd_max_i = (2 * pi / 360) * [100, 100, 100, 100, 180, 180, 180];

u_min_i = [-56.7, -56.7, -56.7, -56.7, -29.4, -29.4, -29.4];
u_max_i = [56.7, 56.7, 56.7, 56.7, 29.4, 29.4, 29.4];

%% Bimanual Problem Setup

x_max = [q_max_i, q_max_i, qd_max_i, qd_max_i];
x_min = [q_min_i, q_min_i, qd_min_i, qd_min_i];

u_max = [u_max_i, u_max_i];
u_min = [u_min_i, u_min_i];

q_start = [0.8470, -0.6344, -1.1506, -0.9203, -0.9455,...
            0.7038, -0.5186, -0.6639, -0.9763, 0,...
            -0.5299, -0.2403 ,-0.0501, 0];

q_goal = [-0.2106, -0.6048, -1.2744, -1.9789, 0.0967,...
          -1.6139, -1.3746, 1.2938, -0.3566, -1.8562,...
           0.8125, -0.1583, 0, 0];

qd_start = zeros(size(q_goal,2),1);
qd_end = zeros(size(q_goal,2),1);

q_start_end = [q_start; q_goal];

num_pts = 201;

% Define the grid for the original matrix
[x_original, y_original] = meshgrid(1:size(q_start_end,2), 1:size(q_start_end,1));

% Define the grid for the new finer matrix
[x_finer, y_finer] = meshgrid(1:size(q_start_end,2), linspace(1, size(q_start_end,1), num_pts));

q_traj = interp2(x_original, y_original, q_start_end, x_finer, y_finer, 'linear');

save("bimanual_and_trimanual_kinova/scenario_bimanual_kinova_experiment1.mat", ...
    "q_traj","qd_start","qd_end","u_min","u_max","x_min","x_max")

%% Trimanual Problem Setup

x_max = [q_max_i, q_max_i, q_max_i, qd_max_i, qd_max_i, qd_max_i];
x_min = [q_min_i, q_min_i, q_max_i, qd_min_i, qd_min_i, qd_min_i];

u_max = [u_max_i, u_max_i, u_max_i];
u_min = [u_min_i, u_min_i, u_min_i];

q_start = [0.8470, -0.6344, -1.1506, -0.9203, -0.9455,...
            0.7038, -0.5186, -0.6639, -0.9763, 0,...
            -0.5299, -0.2403 ,-0.0501, 0, -1.3746,...
            0, -0.3566, -0.1103, 0.8125, 0, 0];

q_goal = [-0.2106, -0.6048, -1.2744, -1.9789, 0.0967,...
          -1.6139, -1.3746, 1.2938, -0.3566, -1.8562,...
           0.8125, -0.1583, 0, 0, -0.6639, -0.9763,...
           0, -0.5299, -0.2403, -0.0501, 0];

qd_start = zeros(size(q_goal,2),1);
qd_end = zeros(size(q_goal,2),1);

q_start_end = [q_start; q_goal];

num_pts = 201;

% Define the grid for the original matrix
[x_original, y_original] = meshgrid(1:size(q_start_end,2), 1:size(q_start_end,1));

% Define the grid for the new finer matrix
[x_finer, y_finer] = meshgrid(1:size(q_start_end,2), linspace(1, size(q_start_end,1), num_pts));

q_traj = interp2(x_original, y_original, q_start_end, x_finer, y_finer, 'linear');

save("bimanual_and_trimanual_kinova/scenario_trimanual_kinova_experiment1.mat", ...
    "q_traj","qd_start","qd_end","u_min","u_max","x_min","x_max")