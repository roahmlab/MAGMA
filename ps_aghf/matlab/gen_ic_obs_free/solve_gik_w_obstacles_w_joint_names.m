function [config_sol, sol_info, after_check, new_pos_fk] =  solve_gik_w_obstacles_w_joint_names(pos_fk, vec_should_move, ...
    q_guess, robot, robot_col, ik_parameters, obs_mat_values, frame_names)
% Generates joint angular positions `config_sol` and corresponding FK 3D
% positions`new_pos_fk` such that the 3D positions do not collide with
% `obs_mat_values`.
% Input:
% -----
% pos_fk: (NB, 3)
% vec_should_move: (NB, 1): indicates which joints to move
% q_guess: (NB, 1) : initial guess to solve the IK
% robot
% ik_parameters
% model
% obs_mat_values: (4, n_obstacles)

n_obstacles = size(obs_mat_values, 2);
[NB, ~] = size(pos_fk);
% num_constraints = sum(vec_should_move);
% constraints_inputs = repmat({"position"}, 1, num_constraints);
num_constraints = NB;
constraints_inputs = repmat({"position"}, 1, num_constraints);

gik_solver = generalizedInverseKinematics("RigidBodyTree", robot_col, "ConstraintInputs", constraints_inputs, "SolverParameters", ik_parameters);

position_targets = cell(num_constraints, 1);
idx = 1;
for ii = 1 : NB
    joint_name = frame_names{ii};

    % if vec_should_move(ii) == 1 % only move the ones that are in collision
        position_targets{idx} = constraintPositionTarget(joint_name, "TargetPosition", pos_fk(ii, :).');
        idx = idx + 1;
    % end

end
[config_sol, sol_info] = gik_solver(q_guess, position_targets{:});


% get FK and after_check given the configuration solved by the IK
after_check = zeros(NB, n_obstacles);
new_pos_fk = zeros(NB, 3);
for ii = 1 : n_obstacles
    obs_center = obs_mat_values(1 : 3, ii).';
    obs_radius = obs_mat_values( 4, ii);
    % new_pos_fk = get_fk_pos(model, config_sol);

    new_pos_fk = squeeze( get_fk_matrix_with_joint_names( config_sol.', robot, frame_names) );

    if ndims(new_pos_fk) == 3
        a = 1;
    end

    [new_pos_fk, ~, ~, curr_check] = get_new_fk_single(obs_center, obs_radius, new_pos_fk);
    after_check(:, 1) = curr_check;
end


end