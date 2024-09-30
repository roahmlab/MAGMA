% 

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
fp_urdf = '../../../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf';
ik_parameters = struct("MaxIterations", 1e6, "EnforceJointLimits", true, "SolutionTolerance", 1e-5, "MaxTime", 5 );
scaling = 2.5;
figure_width = 500;
figure_height = 500;


%%

folder_pre_scenarios = "../../../../AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios";
fp_pre_scenario = fullfile(folder_pre_scenarios, "pre_scenario_1_dist.mat");

data = load(fp_pre_scenario);

q_traj_ini = data.q_traj;
obs_mat_values = data.obs_mat_values;
q0 = q_traj_ini(1, :);
qf = q_traj_ini(end, :);
qd_start = data.qd_start;
qd_end = data.qd_end;

%% plotting initial trajectory final and initial config

robot = importrobot( fp_urdf );

config_standing = homeConfiguration(robot);
N = size( config_standing, 2 );
frame_names = cell(1, N);

for ii = 1: N
    frame_names{ii} = config_standing(ii).JointName;
end

ini_fk_sto = get_fk_matrix_with_joint_names( q_traj_ini, robot, frame_names) ;

xlim_val = [-1, 1];
ylim_val = [-1, 1];
zlim_val = [-0.5, inf];
mesh_flag = 'off';

[new_pos_fk, obs_diff, obs_dist, obs_check] = get_new_fk(obs_mat_values, ini_fk_sto, 1);
sum(obs_check, "all")


%% Generate collision free trajectory
% 
% [q_traj, after_check_sto, n_pos_fk_sto, pos_fk_sto] = get_traj_obs_direct(q0, qf, obs_mat_values, ...
%     n_waypoints, t_ini, t_fin, fp_urdf, ik_parameters, scaling);




%% store
q_traj = q_traj_ini;
fp_scenario = fullfile(folder_pre_scenarios, "scenario_1_dist.mat");
save(fp_scenario, "obs_mat_values", "q_traj", "qd_start", "qd_end");















