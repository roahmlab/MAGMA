% Makes a 4 view video of digit taking a step from a mat file that
% contains q_traj, obs_mat_values

%%
clear all;
clc;
close all;

%% paths
addpath("../plotting/")
addpath(genpath('../../../../AGHF_pinnochio/'))
addpath(genpath('../../gen_ic_obs_free/'))

%% folders and files
folder_pre_scenarios = "../../../../AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios";
fp_urdf = '../../../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf';
% fp_scenario = fullfile(folder_pre_scenarios, "scenario_11.mat");
% draft_scenario = fullfile(folder_pre_scenarios, "pre_scenario_stair.mat");

%% load robot and get frame names
robot = importrobot(fp_urdf);

config_standing = homeConfiguration(robot);
N = size( config_standing, 2 );
frame_names = cell(1, N);

for ii = 1: N
    frame_names{ii} = config_standing(ii).JointName;
end


%% make initial video
% data_scenario = load(draft_scenario);
% obs_mat_values = [];
% q_traj = data_scenario.q_traj;
% % downsample
% q_traj  = q_traj(1 : 25 : size(q_traj, 1), :);
% 
% figure_width = 2000;
% figure_height = 2e3;
% xlim_v = [-1, 1];
% ylim_v = [-1, 1];
% zlim_v = [0, inf];
% mesh_flag = 'off';
% fp_video = "draft_18_cm.avi";
% add_labels = false;
% 
% make_video_4view(fp_urdf, q_traj, obs_mat_values, figure_width, figure_height, xlim_v, ylim_v, zlim_v, mesh_flag, fp_video, ...
%     add_labels)

%% check for collisions in solution
% fp_fwd_mat = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/digit_scenario_1_dist_tune_u_sq/grid-search-over-obstacle-digit-tune-p=5-s_max=10-k=10000000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=22-t_solve=8.232-fn_urdf=digit-v3-modified-pinned-v2.urdf-c_cons=50-k_cons=1000000000.0-scenario_idx=1.-k_controller=10.mat";


% fp_fwd_mat = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/digit_scenario_5_tune/grid-search-over-obstacle-digit-tune-p=8-s_max=0.1-k=1000000000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=22-t_solve=9.123-fn_urdf=digit-v3-modified-pinned.urdf-c_cons=200-k_cons=1000000.0-scenario_idx=5.-k_controller=10.mat";
% fp_fwd_mat = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/test_scripts/digit/temp_storage/single_step_obstacle_manual_tune.mat";
fp_fwd_mat = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/test_scripts/digit/temp_storage/digit_single_step_obstacle_manual_tune.mat";

data_fwd = load(fp_fwd_mat);

q_traj_fin = data_fwd.q_traj_fwd.';
obs_mat_values = data_fwd.obstacles.';

%%% hard coded
% obs_mat_values(4) = 0.17;
%%%

[end_fk_sto] = get_fk_matrix_with_joint_names( q_traj_fin, robot, frame_names);
[~, ~, ~, obs_check] = get_new_fk(obs_mat_values, end_fk_sto, 1);
 sum(obs_check, "all")

 %% make the video

figure_width = 2000;
figure_height = 2e3;
xlim_v = [-1, 1];
ylim_v = [-1, 1];
zlim_v = [0, inf];
mesh_flag = 'off';
fp_video = "u_sq_scenario_1_dist_pos_inf_norm.avi";
add_labels = false;

make_video_4view(fp_urdf, q_traj_fin, obs_mat_values, figure_width, figure_height, xlim_v, ylim_v, zlim_v, mesh_flag, fp_video, ...
    add_labels)

















































