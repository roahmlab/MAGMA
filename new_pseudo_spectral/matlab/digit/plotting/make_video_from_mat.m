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
fp_urdf = '../../../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-v2.urdf';
fp_scenario = fullfile(folder_pre_scenarios, "scenario_1.mat");

%% load robot and get frame names
robot = importrobot(fp_urdf);

config_standing = homeConfiguration(robot);
N = size( config_standing, 2 );
frame_names = cell(1, N);

for ii = 1: N
    frame_names{ii} = config_standing(ii).JointName;
end


%% make initial video
data_scenario = load(fp_scenario);
obs_mat_values = data_scenario.obs_mat_values;
q_traj = data_scenario.q_traj;

figure_width = 2000;
figure_height = 2e3;
xlim_v = [-1, 1];
ylim_v = [-1, 1];
zlim_v = [0, inf];
mesh_flag = 'off';
fp_video = "scenario_init_traj.avi";
add_labels = false;

make_video_4view(fp_urdf, q_traj, obs_mat_values, figure_width, figure_height, xlim_v, ylim_v, zlim_v, mesh_flag, fp_video, ...
    add_labels)

%% check for collisions in solution

[end_fk_sto] = get_fk_matrix_with_joint_names( q_traj_fin, robot, frame_names);


