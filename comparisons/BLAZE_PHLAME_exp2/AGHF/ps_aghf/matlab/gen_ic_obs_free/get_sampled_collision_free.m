function [n_pos_fk_sto, q_sto, n_collisions] = get_sampled_collision_free(obs_mat_values, init_q, robot, radial_offset, frame_names)

% Generates a collision free trajectory by randomly sampling offsets for
% joint positions until there are no collisions.
% Note:it is assumed that the initial and final configuration are collision
% free and thus won't be modified.
% Inputs:
% -------
% obs_mat_values: (4, n_obstacles)
% init_q: (n_samples. NB)
% robot: loaded with importrobot, assumed struct data format
% radial offset: the loop will run until 
%  ||robot.joint_frame_position-sphere_center||^2 > sphere_radius +
%  radial_offset

% verify that the initial and final configuration are collision free

q_ex = init_q(2:end-1, :);

[n_samples, NB] = size(init_q);
pos_fk_sto = get_fk_matrix_with_joint_names(q_ex , robot, frame_names);

n_collisions = get_n_collisions(obs_mat_values, pos_fk_sto, radial_offset);
fprintf("n_collisions: %d \n", n_collisions)

min_value = -pi/4;
max_value = pi/4;

 while n_collisions > 0
     joint_offset = min_value + (max_value-min_value) .* rand(n_samples-2, NB);
     new_q_ex = q_ex + joint_offset;
     new_fk = get_fk_matrix_with_joint_names(new_q_ex , robot, frame_names);
     n_collisions = get_n_collisions(obs_mat_values, new_fk, radial_offset);

     fprintf("n_collisions: %d \n", n_collisions)
 end

 q_sto = init_q;
 q_sto(2 : end-1, :) = q_sto(2 : end-1, :) + joint_offset;
 n_pos_fk_sto = get_fk_matrix_with_joint_names(q_sto , robot, frame_names);


end
