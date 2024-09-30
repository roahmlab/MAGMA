function [q_traj, after_check_sto, n_pos_fk_sto, pos_fk_sto] = get_traj_obs_direct(q0, qf, obs_mat_values, ...
    n_waypoints, t_ini, t_fin, fp_urdf, ik_parameters, scaling)

% Compute a collision free trajectory for the initial and final
% configuration q0, qf and obstacles `obs_mat_values`
% Inputs:
% -------
% obs_mat_values: obstacles in python format (4, n_obstacles)
% N: number of bodies
% Outputs:
% -------
% q_traj: collision free trajectories in joint space, first row corresponds
%    to the first configuration.
% after_check_sto: matrix that checks collisions: (n_waypoints, NB, n_obstacles)
% n_pos_fk_sto: FK tensor of all joints after running our algorithm : (n_waypoints, NB, 3)
% pos_fk_sto: FK tensor of all joints before running our algorithm: (n_waypoints, NB, 3)


robot = importrobot( fp_urdf );
robot_col = importrobot( fp_urdf );
robot_col.DataFormat = "col";

config_standing = homeConfiguration(robot);
N = size( config_standing, 2 );
frame_names = cell(1, N);

for ii = 1: N
    frame_names{ii} = config_standing(ii).JointName;
end


% robot.DataFormat = 'col';

% time for the trajectory(the important part is `n_waypoints`)
t = linspace(t_ini, t_fin, n_waypoints);

% create a straight line
init_q = interp1([t_ini, t_fin], [q0; qf], t);

[pos_fk_sto] = get_fk_matrix_with_joint_names( init_q, robot, frame_names);

% obtain solution for all joints
[n_pos_fk_sto, q_traj, after_check_sto] = solve_for_trajectory_w_frame_names(obs_mat_values, pos_fk_sto, init_q, ik_parameters, ...
    robot, robot_col, frame_names, scaling);

% Don't forget to not modify the first and final configuration as they are
% boundary conditions.
n_pos_fk_sto(1, :, :) = pos_fk_sto(1, :, :);
n_pos_fk_sto(end, :, :) = pos_fk_sto(end, :, :);

q_traj(1, :) = init_q(1, :);
q_traj(end, :) = init_q(end, :);


end