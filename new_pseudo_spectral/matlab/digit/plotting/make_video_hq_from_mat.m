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
robot.DataFormat = 'col'; % this will break the FK  code

%% get joint configurations
% fp_fwd_mat = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/digit_stretch_tune_fine/grid-search-digit-tune-p=6-s_max=20-k=100000000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=22-t_solve=5.581-fn_urdf=digit-v3-modified-pinned-v2.urdf-scenario_idx=None.-k_controller=10.mat";

fp_fwd_mat = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/test_scripts/digit/temp_storage/single_step_obstacle_manual_tune.mat";
data_fwd = load(fp_fwd_mat);
q_traj_fin = data_fwd.q_traj_fwd.';
obstacles = data_fwd.obstacles;

%%% hard coded
% obstacles(4) = 0.17;
% obstacles = obstacles(:, 1 : 2);
% obstacles = obstacles.';
% obstacles = obstacles(1 : 2, :);


%% make the video

figure_width = 1e3;
figure_height = 1e3;
% xlim_v = [-0.5, 1];
% ylim_v = [-1, 1];
xlim_v = [-2, 2];
ylim_v = [-2, 2];
zlim_v = [0, inf];

% fp_video = "test_video_bl.avi";
fn_video_base = "test_video_bl_";

% downsample
q_traj_ds = q_traj_fin(1 : 10 : size(q_traj_fin, 1), :);
% q_traj_ds = q_traj_fin(1, :);


views = {
    [3], 'isometric';
    [2], 'top_view';
    [-1 0 0], 'side_view_1';
    [0 -1 0], 'side_view_2';
};
%%
% make_video_hq_1view(fp_urdf, q_traj_ds, obstacles.', figure_width, figure_height, xlim_v, ylim_v, zlim_v, fp_video, false, [3]);
for ii = 1 : 4
    curr_fn = fn_video_base + views{ii, 2} + ".avi";
    
    make_video_hq_1view(fp_urdf, q_traj_ds, obstacles.', figure_width, figure_height, xlim_v, ylim_v, zlim_v, curr_fn, false, views{ii, 1});
end
% make_video_hq_1view(fp_urdf, q_traj_ds, obstacles.', figure_width, figure_height, xlim_v, ylim_v, zlim_v, fp_video, false, [2]);
% make_video_hq_1view(fp_urdf, q_traj_ds, obstacles.', figure_width, figure_height, xlim_v, ylim_v, zlim_v, fp_video, false, [-1 0 0]);
% make_video_hq_1view(fp_urdf, q_traj_ds, obstacles.', figure_width, figure_height, xlim_v, ylim_v, zlim_v, fp_video, false, [0 -1 0]);


% make_video_hq_1view(fp_urdf, q_traj_ds, [], figure_width, figure_height, xlim_v, ylim_v, zlim_v, fp_video, true);