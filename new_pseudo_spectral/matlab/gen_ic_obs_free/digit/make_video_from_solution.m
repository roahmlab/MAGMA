%%
clear all;
clc;
close all;

%%
addpath(genpath("../../digit/"))
%%
% fp_mat = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/digit_step_over_obstacle_tune/grid-search-over-obstacle-digit-tune-p=7-s_max=50-k=100000000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=22-t_solve=14.7463538646698-fn_urdf=digit-v3-modified-pinned.urdf-c_cons=50-k_cons=10000.0-scenario_idx=None.-k_controller=10.mat";
fp_mat = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/test_scripts/digit/temp_storage/single_step_obstacle_manual_tune.mat";

%% add obstacle, for digit only
obs_mat_values = [-0.18; -0.2; 0.0; 0.1];

data = load(fp_mat);

q_traj_fwd = data.q_traj_fwd.'; % (n_samples, N=22)
N = 22;

fp_urdf = '../../../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-v2.urdf';
robot = importrobot(fp_urdf);


config_standing = homeConfiguration(robot);
frame_names = cell(1, N);

for ii = 1: N
    frame_names{ii} = config_standing(ii).JointName;
end

% [fk_sto] = get_fk_matrix_with_joint_names( q_traj_fwd, robot, frame_names);

%%
xlim_val = [-1, 1];
ylim_val = [-1, 1];
zlim_val = [0, inf];
mesh_flag = 'off';

% multi_plot_config(robot, mesh_flag, q_traj_fwd(end, :), xlim_val, ylim_val, zlim_val, obs_mat_values, false)
% Set figure size
figure_width = 2000;
figure_height = 2000;

[n_samples, ~] = size( q_traj_fwd );
% for ii = 1 : n_samples
% video = VideoWriter('output_video.mp4', 'MPEG-4');
video = VideoWriter("digit_small_obstacle.avi");
%%
video.FrameRate = 30; % Set the frame rate (e.g., 30 frames per second)
open(video);
for ii = 1 : n_samples
    fprintf("%d / %d \n", ii, n_samples);
    multi_plot_config(robot, mesh_flag, q_traj_fwd(ii, :), xlim_val, ylim_val, zlim_val, obs_mat_values, false, ...
        figure_width, figure_height, false)
    frame = getframe(gcf);
    frame.cdata = imresize(frame.cdata, [figure_height, figure_width]);
    writeVideo(video, frame);
    close(gcf);
end

close(video);




























