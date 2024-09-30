function [q_traj, obs_mat_values, after_check_sto, n_pos_fk_sto, pos_fk_sto] = get_traj_obs_free_from_scenario(scenario_idx, ...
    folder_scenarios, n_waypoints, t_ini, t_fin, fp_urdf, ik_parameters, scaling)
% Compute a collision free trajectory for the initial and final
% configuration associated to the world with number `scenario_idx
% Outputs:
% -------
% q_traj: collision free trajectories in joint space, first row corresponds
%    to the first configuration.
% obs_mat_values: obstacles in python format (4, n_obstacles)
% after_check_sto: matrix that checks collisions: (n_waypoints, NB, n_obstacles)
% n_pos_fk_sto: FK tensor of all joints after running our algorithm : (n_waypoints, NB, 3)
% pos_fk_sto: FK tensor of all joints before running our algorithm: (n_waypoints, NB, 3)

% load robot
robot = importrobot(fp_urdf);
robot.DataFormat = 'col';
model = create_model_from_urdf(fp_urdf);

NB = model.NB;

% load world: contains the obstacles
fp_world = fullfile(folder_scenarios, "world_" + num2str(scenario_idx) + ".mat");
data_world = load(fp_world);

% load trail
fp_trail = fullfile(folder_scenarios, "trail_" + num2str(scenario_idx) + ".mat");
data_trail = load(fp_trail);

    
% Load obstacles into the appropriate format
obstacles_array = data_world.obstacles_array;
[obs_mat_values] = reformat_obstacles(obstacles_array);

% form BCs
q0 = reshape(data_trail.q(1, :), [NB, 1]);
qf = reshape(data_trail.q(end, :), [NB, 1]);

% time for the trajectory(the important part is `n_waypoints`)
t = linspace(t_ini, t_fin, n_waypoints);

% create a straight line
init_q = interp1([t_ini, t_fin], [q0, qf].', t);

% Do FK for all joints for all time
% pos_fk_sto = zeros( n_waypoints, NB, 3);
% for ii = 1 : model.NB
%     for jj = 1 : n_waypoints
%         [~, pos_fk_sto(jj, ii, :)] = spatialForwardKinematics(model, init_q(jj, :), ii, 0);
%     end
% end

[pos_fk_sto] = get_fk_matrix(init_q, model);

% obtain solution for all joints
[n_pos_fk_sto, q_traj, after_check_sto] = solve_for_trajectory(obs_mat_values, pos_fk_sto, init_q, ik_parameters, robot, model, scaling);

% Don't forget to not modify the first and final configuration as they are
% boundary conditions.
n_pos_fk_sto(1, :, :) = pos_fk_sto(1, :, :);
n_pos_fk_sto(end, :, :) = pos_fk_sto(end, :, :);

q_traj(1, :) = init_q(1, :);
q_traj(end, :) = init_q(end, :);

end




























