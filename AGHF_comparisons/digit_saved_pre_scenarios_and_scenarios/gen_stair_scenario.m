data = load("scenario_30_height_obstacles.mat");
obs_mat_values = data.obs_mat_values;
q_traj = data.q_traj(1 : 150, :);
qd_end = data.qd_end;
qd_start = data.qd_start;
save("scenario_stair_1.mat", "obs_mat_values", "q_traj", "qd_end", "qd_start");