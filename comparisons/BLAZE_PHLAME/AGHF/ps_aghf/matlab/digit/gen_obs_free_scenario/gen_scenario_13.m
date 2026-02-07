% generate scenario 13

%%
clear all;
clc;
close all;

%%
addpath("../plotting/")
addpath(genpath('../../../../AGHF_pinnochio/'))
addpath(genpath('../../gen_ic_obs_free/'))

%% parameters
n_waypoints = 200;
t_ini = 0;  
t_fin = 2.0;
fp_urdf = '../../../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-v2.urdf';
ik_parameters = struct("MaxIterations", 1e6, "EnforceJointLimits", true, "SolutionTolerance", 1e-5, "MaxTime", 5 );
scaling = 2.5;
figure_width = 500;
figure_height = 500;

%%

folder_pre_scenarios = "../../../../AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios";

% scenario_list = 2 : 1 : 11;
scenario_idx = 13;
fn_pre_scenario = "pre_scenario_" + num2str(scenario_idx) + ".mat";
fp_pre_scenario = fullfile(folder_pre_scenarios, fn_pre_scenario);

data = load(fp_pre_scenario);
q_traj_ini = data.q_traj;
obs_mat_values = data.obs_mat_values;
q0 = q_traj_ini(1, :);
qf = q_traj_ini(end, :);
qd_start = data.qd_start;
qd_end = data.qd_end;

[q_traj, after_check_sto, n_pos_fk_sto, pos_fk_sto] = get_traj_obs_direct(q0, qf, obs_mat_values, ...
    n_waypoints, t_ini, t_fin, fp_urdf, ik_parameters, scaling);

fprintf("idx: %d, number of collisions: %d \n\f", scenario_idx, sum(after_check_sto, "all"));
fp_scenario = fullfile(folder_pre_scenarios, "scenario_" + num2str(scenario_idx) + ".mat" );
save(fp_scenario, "obs_mat_values", "q_traj", "qd_start", "qd_end");

%% is this actually obstacle free?
 [new_pos_fk, obs_diff, obs_dist, obs_check] = get_new_fk(obs_mat_values, n_pos_fk_sto, scaling);

 % see obs_dist, obs_check, at time=31, joint 17