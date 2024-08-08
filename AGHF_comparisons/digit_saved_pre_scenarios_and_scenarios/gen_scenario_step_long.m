% Given the .txt files joint_positions_018.txt, joint_positions_021.txt
% generates scenario_height_18_cm, scenario_height_21_cm


%%
addpath(genpath("/home/cesarramos/repos/AGHF/new_pseudo_spectral/matlab/digit/plotting"));
addpath(genpath("/home/cesarramos/repos/AGHF/new_pseudo_spectral/matlab/digit"));
addpath(genpath("/home/cesarramos/repos/AGHF/new_pseudo_spectral/matlab/gen_ic_obs_free"));

fp_urdf = '/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-fixed-meshes.urdf';

% Example usage
fn_18 = 'joint_positions_018.txt';
fn_21 = 'joint_positions_021.txt';


joint_names_bz = {'Px', 'Py', 'Pz', 'Rx', 'Ry', 'Rz', 'left_hip_roll', 'left_hip_yaw', 'left_hip_pitch', ...
        'left_achilles_rod', 'left_ach2', 'left_knee', 'left_tarsus', 'left_toe_A', 'left_toe_A_rod', ...
        'left_A2', 'left_toe_B', 'left_toe_B_rod', 'left_B2', 'left_toe_pitch', 'left_toe_roll', ...
        'right_hip_roll', 'right_hip_yaw', 'right_hip_pitch', 'right_achilles_rod', 'right_ach2', ...
        'right_knee', 'right_tarsus', 'right_toe_A', 'right_toe_A_rod', 'right_A2', 'right_toe_B', ...
        'right_toe_B_rod', 'right_B2', 'right_toe_pitch', 'right_toe_roll'};
joint_name_to_bz_idx = containers.Map(joint_names_bz, num2cell(1:36));

joint_names_us = {...
    'left_toe_roll', 'left_toe_pitch', 'left_tarsus', 'left_knee', ...
    'left_hip_pitch', 'left_hip_yaw', 'left_hip_roll', 'left_shoulder_roll', ...
    'left_shoulder_pitch', 'left_shoulder_yaw', 'left_elbow', ...
    'right_hip_roll', 'right_hip_yaw', 'right_hip_pitch', 'right_knee', ...
    'right_tarsus', 'right_toe_pitch', 'right_toe_roll', 'right_shoulder_roll', ...
    'right_shoulder_pitch', 'right_shoulder_yaw', 'right_elbow'};
joint_name_to_us_idx = containers.Map(joint_names_us, num2cell(1:22));

%%
% Process the files and store the results
q_traj_18 = process_joint_positions(fn_18, 'draft_scenario_18_cm.mat', joint_name_to_bz_idx, joint_name_to_us_idx, joint_names_us, joint_names_bz);
q_traj_22 = process_joint_positions(fn_21, 'draft_scenario_21_cm.mat', joint_name_to_bz_idx, joint_name_to_us_idx, joint_names_us, joint_names_bz);

%% visualize and add obstacle
robot = importrobot(fp_urdf);
robot.DataFormat = 'col';

%%
joint_ini = q_traj_22(1, :).';
joint_end = q_traj_22(end, :).';
joint_mid = q_traj_22(160, :).';
xlim_val = [-0.5, 1];
ylim_val = [-0.5, 0.5];
zlim_val = [0, 1.2];

obstacle_1 = [0; -0.2; 0; 0.06];
obstacle_2 = [0; -0.2; 0.06; 0.06];
obstacle_3 =[0; -0.2; 0.12; 0.06]; 

obstacle_4 = [0; -0.32; 0; 0.06];
obstacle_5 = [0; -0.32; 0.06; 0.06];
obstacle_6 = [0; -0.32; 0.12; 0.06];

obstacles(1, :) = obstacles(1, :) -0.1;

obstacles = [obstacle_1, obstacle_2, obstacle_3, obstacle_4, obstacle_5, obstacle_6];

figure_width = 1000;
figure_height = 1000;
show_figure = true;
view_val  = [0 -1 0];
% view_val = 2;
title_str = "a";
single_show_config(robot, joint_ini, xlim_val, ylim_val, zlim_val, obstacles, figure_width, ...
    figure_height, show_figure, view_val, title_str)

single_show_config(robot, joint_mid, xlim_val, ylim_val, zlim_val, obstacles, figure_width, ...
    figure_height, show_figure, view_val, title_str)
% 
% single_show_config(robot, joint_end, xlim_val, ylim_val, zlim_val, obstacles, figure_width, ...
%     figure_height, show_figure, view_val, title_str)

%% generate scenario step
qd_start = zeros(22, 1);
qd_end = zeros(22, 1);
fn_store = "pre_scenario_stair.mat";
q_traj = q_traj_22;
obs_mat_values = obstacles;
save(fn_store, "q_traj", "qd_start", "qd_end", "obs_mat_values");

% process_txt(fn_18, selected_indices, "draft_scenario_18_cm.mat");
% % process_txt(fn_21, selected_indices, "draft_scenario_21_cm.mat");
% joint_name_to_idx = 

%% process txt

function [q_traj] =  process_joint_positions(txt_fn, fn_store, joint_name_to_bz_idx, joint_name_to_us_idx, joint_names_us, joint_names_bz)
data = load(txt_fn).';
q_traj = zeros(200, 22);

for ii = 1 : 22
    joint_name = joint_names_us{ii};
    
    if ismember(joint_name, joint_names_bz)
        idx_us = joint_name_to_us_idx(joint_name);
        idx_bz = joint_name_to_bz_idx(joint_name);
        if startsWith(joint_name, "left")
            q_traj(:, idx_us) = -data(:, idx_bz);
        else
            q_traj(:, idx_us) = data(:, idx_bz);
        end
    end

end

% qd_start = zeros(22, 1);
% qd_end = zeros(22, 1);

% save(fn_store, "q_traj", "qd_start", "qd_end");

end


























