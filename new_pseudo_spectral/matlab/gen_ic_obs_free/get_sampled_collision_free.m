function [n_pos_fk_sto, q_sto, after_check_sto] = get_sampled_collision_free(obs_mat_values, init_q, robot, radial_offset)

% Generates a collision free trajectory by randomly sampling offsets for
% joint positions until there are no collisions.
% Inputs:
% -------
% obs_mat_values: (4, n_obstacles)
% init_q: (n_samples. NB)
% robot: loaded with importrobot, assumed col data format
% radial offset: the loop will run until 
%  ||robot.joint_frame_position-sphere_center||^2 > sphere_radius +
%  radial_offset




end