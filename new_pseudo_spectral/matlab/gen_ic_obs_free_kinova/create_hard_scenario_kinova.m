% Create the scenario 101
% This scenario corresponds to the kinova arm going below the spheres
% from one to the other side.

%% 
clear all;
clc;
close all;

%% paths

addpath('../../../AGHF_comparisons/urdfs/');
addpath(genpath('../../../AGHF_pinnochio/'));

%% parameters
SCENARIO_IDX = 101;
FOLDER_SCENARIOS = "../../../AGHF_comparisons/kinova_saved_random_worlds";
NB = 7;
N_WAYPOINTS = 200;
T_INI = 0;
T_FINAL = 2.0;
FP_URDF = "../../../AGHF_comparisons/urdfs/kinova.urdf";
IK_PARAMETERS = struct("MaxIterations", 1e6, "EnforceJointLimits", true, "SolutionTolerance", 1e-5, "MaxTime", 5 );
SCALING = 2.5;

% the following lines are based on `get_traj_obs_free_from_scenario`
robot = importrobot(FP_URDF);
robot.DataFormat = 'col';
model = create_model_from_urdf(FP_URDF);

NB = model.NB;

% predefine obstacles
obs_mat_values = [[0, 0, 0.9, 0.05]
             [0, -0.3, 0.9, 0.05]
             [0, -0.6, 0.9, 0.05]
             [0, 0.3, 0.9, 0.05]
             [0, 0.6, 0.9, 0.05]].';

% boundary conditions
q0 = [0, 0.5, 0, -0.5, 0, 0, 0].';
qf = [0, -0.5, 0, 0.5, 0, 0, 0].';
x0 = [ q0; zeros(NB, 1) ]; % first NB are positions, next NB are speed
xf = [ qf; zeros(NB, 1) ];

n_obstacles = size(obs_mat_values, 2);

% time for the trajectory(the important part is `n_waypoints`)
t = linspace(T_INI, T_FINAL, N_WAYPOINTS);

% create a straight line
init_q = interp1([T_INI, T_FINAL], [q0, qf].', t);

[pos_fk_sto] = get_fk_matrix(init_q, model);

% obtain solution for all joints
[n_pos_fk_sto, q_traj, after_check_sto] = solve_for_trajectory(obs_mat_values, pos_fk_sto, init_q, IK_PARAMETERS, ...
    robot, model, SCALING);

% Don't forget to not modify the first and final configuration as they are
% boundary conditions.
n_pos_fk_sto(1, :, :) = pos_fk_sto(1, :, :);
n_pos_fk_sto(end, :, :) = pos_fk_sto(end, :, :);

q_traj(1, :) = init_q(1, :);
q_traj(end, :) = init_q(end, :);

%% Store the result

fp_scenario = fullfile(FOLDER_SCENARIOS, "scenario_" + num2str(SCENARIO_IDX) + ".mat");
qd_start = zeros(NB, 1);
qd_end = zeros(NB, 1);

pass_collision = sum(after_check_sto, "all") == 0;
fprintf("idx: %d, pass_collision= %d \n", 1, pass_collision);
save(fp_scenario, "obs_mat_values", "q_traj", "qd_start", "qd_end");

















































