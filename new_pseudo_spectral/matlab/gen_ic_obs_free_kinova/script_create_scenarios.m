% Given the BCs of a trail we create `n_waypoints` collision free
% configurations and an obstacles matrix in the format expected by the
% python code.
% Output: .mat called scenario_{idx}.mat

%% 
clear all;
clc;
close all;

%% Paths
addpath('../../../AGHF_comparisons/urdfs/');
addpath(genpath('../../../AGHF_pinnochio/'))

%% Parameters

% SCENARIO_IDX = 8;
% SCENARIO_INDICES = [8, 15, 18, 11, 22, 84, 48, 80, 90];
% SCENARIO_INDICES = [1, 8, 11, 15, 18, 19, 22, 27, 40, 45, 48, 49, 54, 80, 84, 90, 91, 92];
SCENARIO_INDICES =  1 : 1 : 100;
FOLDER_SCENARIOS = "../../../AGHF_comparisons/kinova_saved_random_worlds";
NB = 7;
N_WAYPOINTS = 200;
T_INI = 0;
T_FINAL = 2.0;
FP_URDF = "../../../AGHF_comparisons/urdfs/kinova.urdf";
IK_PARAMETERS = struct("MaxIterations", 1e6, "EnforceJointLimits", true, "SolutionTolerance", 1e-5, "MaxTime", 5 );
SCALING = 2.5;

for ii = 1 : length(SCENARIO_INDICES)
    scenario_idx = SCENARIO_INDICES(ii);
    fp_scenario = fullfile(FOLDER_SCENARIOS, "scenario_" + num2str(scenario_idx) + ".mat");
    [q_traj, obs_mat_values, after_check_sto, n_pos_fk_sto, pos_fk_sto] = get_traj_obs_free_from_scenario(scenario_idx, ...
        FOLDER_SCENARIOS, N_WAYPOINTS, T_INI, T_FINAL, FP_URDF, IK_PARAMETERS, SCALING);
    % q_traj is reversed in time
    pass_collision = sum(after_check_sto, "all") == 0;

    % get velocity from trail
    fp_trail = fullfile(FOLDER_SCENARIOS, "trail_" + num2str(scenario_idx) + ".mat");
    data_trail = load(fp_trail);    
    qd_start = reshape( data_trail.q_d(1, :), [NB, 1]);
    qd_end = reshape( data_trail.q_d(end, :), [NB, 1]);


    fprintf("idx: %d, pass_collision= %d \n", ii, pass_collision);
    save(fp_scenario, "obs_mat_values", "q_traj", "qd_start", "qd_end");
end



%% Plot before and after for `idx_time`
% idx_time = 5;
% plot_two_configs(squeeze( pos_fk_sto(idx_time, :, :) ), squeeze( n_pos_fk_sto(idx_time, :, :) ), obs_mat_values );

























































