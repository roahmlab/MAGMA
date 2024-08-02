function [n_pos_fk_sto, q_sto, after_check_sto] = solve_for_trajectory_w_frame_names(obs_mat_values, pos_fk_sto, init_q, ...
    ik_parameters, robot, robot_col, frame_names, scaling)
% Given obstacles `obs_mat_values` , initial joint configuration `init_q`,
% initial FK `pos_fk_sto` for all times, compute a collision free FK and
% its associated joint angles for all time.


if nargin < 7
    scaling = 1.1;
end

[n_times, NB, ~] = size(pos_fk_sto);
n_obstacles = size(obs_mat_values, 2);

% containers for the results
n_pos_fk_sto = zeros(size(pos_fk_sto));
q_sto = zeros(n_times, NB);
after_check_sto = zeros(n_times, NB, n_obstacles);

[new_pos_fk_f, ~, ~, obs_check] = get_new_fk(obs_mat_values, pos_fk_sto, scaling);
should_move = get_should_move_mat(obs_check);

for idx_time = 1 : n_times
    if idx_time == 52
        a = 3
    end
    fprintf("Finished time : %d \n", idx_time);
    curr_pos_fk = squeeze( new_pos_fk_f(idx_time, :, :) );
    vec_should_move = should_move(idx_time, :).';
    q_guess = init_q(idx_time, :).';
    [q_sto(idx_time, :), ~, after_check_sto(idx_time, :, :), n_pos_fk_sto(idx_time, :, :)] =  ...
        solve_gik_w_obstacles_w_joint_names(curr_pos_fk, vec_should_move, q_guess, robot, robot_col, ik_parameters, ...
        obs_mat_values, frame_names);
end



end