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
fp_urdf = '../../../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-fixed-meshes.urdf';
fp_scenario = fullfile(folder_pre_scenarios, "scenario_1.mat");

%% load robot and get frame names
robot = importrobot(fp_urdf);

config_standing = homeConfiguration(robot);
N = size( config_standing, 2 );
frame_names = cell(1, N);

for ii = 1: N
    frame_names{ii} = config_standing(ii).JointName;
end

%% make the video

% fp_fwd_mat = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/digit_kick_tune/grid-search-digit-tune-p=5-s_max=6-k=10000000000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=22-t_solve=4.151-fn_urdf=digit-v3-modified-pinned-v2.urdf-scenario_idx=None.-k_controller=10.mat";
% fp_fwd_mat = "/home/cesarramos/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/digit_wave_step_stretch_kick/kinova_constrained_id=0-sc_idx=scenario_step-k_cont=10.0-weight_x=1-weight_u=0.0001-weight_xf=10-w_obs=None-w_obs_fin=Nonealpha_log-=None-dt=0.01-robot_name=digit_pinneddata_m.mat";
fp_fwd_mat = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/digit_stretch_tune_fine/grid-search-digit-tune-p=6-s_max=20-k=100000000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=22-t_solve=5.581-fn_urdf=digit-v3-modified-pinned-v2.urdf-scenario_idx=None.-k_controller=10.mat";

data_fwd = load(fp_fwd_mat);

q_traj_fin = data_fwd.q_traj_fwd.';

 %% make the video

figure_width = 4e3;
figure_height = 4e3;
xlim_v = [-0.5, 1];
ylim_v = [-1, 1];
zlim_v = [0, inf];
mesh_flag = 'off';
% fp_video = "u_sq_select_stretch_digit.avi";
fp_video = "test_video.avi";
add_labels = false;

% make_video_4view(fp_urdf, q_traj_fin, [], figure_width, figure_height, xlim_v, ylim_v, zlim_v, mesh_flag, fp_video, ...
%     add_labels)

% to see results faster
q_traj_ds = q_traj_fin(10, :);
make_video_4view(fp_urdf, q_traj_ds , [], figure_width, figure_height, xlim_v, ylim_v, zlim_v, mesh_flag, fp_video, ...
    add_labels);
