%%
clear all;
clc;
close all;

%%
addpath("../plotting/")
addpath(genpath('../../../../AGHF_pinnochio/'))
addpath(genpath('../../gen_ic_obs_free/'))


%%
fp_urdf = '../../../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-fixed-meshes.urdf';

robot_col = importrobot(fp_urdf);
robot_struct = importrobot(fp_urdf);
robot_col.DataFormat = 'col';


% get frame names
config_standing = homeConfiguration(robot_struct);
N_digit = size( config_standing, 2 );
frames_digit = cell(1, N_digit);

for ii = 1: N_digit
    frames_digit{ii} = config_standing(ii).JointName;
end



%% create line
% Example usage
fn_18 = '/home/cesarramos/repos/AGHF/AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios/joint_positions_018.txt';
fn_21 = '/home/cesarramos/repos/AGHF/AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios/joint_positions_021.txt';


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

% Process the files and store the results
q_traj_18 = process_joint_positions(fn_18, joint_name_to_bz_idx, joint_name_to_us_idx, joint_names_us, joint_names_bz);
q_traj_21 = process_joint_positions(fn_21, joint_name_to_bz_idx, joint_name_to_us_idx, joint_names_us, joint_names_bz);


%% visualize
% xlim_val = [-0.5, 1];
% ylim_val = [-0.5, 0.5];
% zlim_val = [0, 1.2];
% figure_width = 1000;
% figure_height = 1000;
% show_figure = true;
% view_val  = [0 -1 0];
% % view_val = 2;
% title_str = "a";
% joint_ini = q_traj_21(1, :).';
% joint_end = q_traj_21(end, :).';
% single_show_config(robot_col, joint_end, xlim_val, ylim_val, zlim_val, obstacles_all, figure_width, ...
%     figure_height, show_figure, view_val, title_str)


%% rrt to generate collision free trajectory

robot = importrobot(fp_urdf, "DataFormat", "row");

%% obstacles

% obstacle_1 = [0; -0.2; 0; 0.06];
% obstacle_2 = [0; -0.2; 0.06; 0.06];
% obstacle_3 =[0; -0.2; 0.12; 0.06]; 
% 
% lvl_1 = [obstacle_1, obstacle_2, obstacle_3];

t1 = create_obstacle_tower(0.06, 0, -0.23, 0.0, 4);
t2 = create_obstacle_tower(0.06, 0, -0.35, 0.0, 6);
t3 = create_obstacle_tower(0.06, 0, -0.47, 0, 6);
t4 = create_obstacle_tower(0.04, 0.06, -0.23, 0.0, 5); % addendum to t1

t5 =  create_obstacle_tower(0.04, 0, -0.15, 0.12, 3);
% t6 =  create_obstacle_tower(0.06, 0, 0., 0.0, 3);

back = [t1, t2, t3, t5];

front = [t2, t3];
front(1, :) = front(1, :) + 0.12;

% obstacle_4 = [0; -0.32; 0; 0.06];
% obstacle_5 = [0; -0.32; 0.06; 0.06];
% obstacle_6 = [0; -0.32; 0.12; 0.06];
% lvl_2 = [obstacle_4, obstacle_5, obstacle_6];
% 
% obstacle_7 = [0; -0.44; 0; 0.06];
% obstacle_8 = [0; -0.44; 0.06; 0.06];
% obstacle_9 = [0; -0.44; 0.12; 0.06];
% lvl_3 = [obstacle_7, obstacle_8, obstacle_9];
% 
% obs_10 = [0; -0.2; 0.18; 0.06];
% obs_11 = [0; -0.32; 0.18; 0.06];
% obs_12 = [0; -0.44; 0.18; 0.06];
% lvl_4 = [obs_10, obs_11, obs_12];
% lvl_5 = lvl_4;
% lvl_5(1, :) = lvl_4(1, :) + 0.12;
% 
% obstacles_real = [lvl_1, lvl_2, lvl_3, lvl_4, lvl_5 ];
% obstacles_front = [lvl_1, lvl_2, lvl_3];
% obstacles_front(1, :) = obstacles_front(1, :) + 0.12 ;
% obstacles_all = [obstacles_real, obstacles_front];


obstacles_all = [back, front, t4];
% obstacles_all = [t1, t2];

use_obstacles = obstacles_all;

[~, n_obstacles] = size(use_obstacles);
env = cell(n_obstacles, 1);
for ii = 1 : n_obstacles
    obs_radius = use_obstacles(4, ii);
    obs_center = use_obstacles(1:3, ii);
    env{ii} = collisionSphere(obs_radius);
    env{ii}.Pose(1:3, end) = obs_center;
end

show(robot, q_traj_21(1, :), "Visuals", "on");
hold on;
for ii = 1:n_obstacles
    show(env{ii});
end

%%
rrt = manipulatorRRT(robot, env);
rrt.IgnoreSelfCollision = true;
% rrt.ValidationDistance = 0.1;
% rrt.MaxIterations = 1;

start_config = q_traj_21(1, :);
goal_config =  q_traj_21(end, :);

rng(0)
[path, sol_info] = plan(rrt, start_config, goal_config);
% sol_info

%%

interpPath = interpolate(rrt, path);
originalSize = size(interpPath, 1);

% Generate 200 evenly spaced indices from the original array
downsampledIndices = round(linspace(1, originalSize, 200));

% Select the rows corresponding to those indices
downsampledInterpPath = interpPath(downsampledIndices, :);

%%
clf
% show(robot,downsampledInterpPath(end,:));
%%
for i = 1:49:size(downsampledInterpPath,1)
    fprintf("i: %d \n ", i)
    show(robot,downsampledInterpPath(i,:));
    hold on
end
for ii = 1:n_obstacles
    show(env{ii});
end
hold off

%% store scenario
q_traj = downsampledInterpPath;
qd_start = zeros(22, 1);
qd_end = zeros(22, 1);
obs_mat_values = use_obstacles;
fp_store = "/home/cesarramos/repos/AGHF/AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios/scenario_tall_step_1.mat";
save(fp_store, "q_traj", "qd_start", "qd_end", "obs_mat_values");
%% process txt

function [q_traj] =  process_joint_positions(txt_fn,  joint_name_to_bz_idx, joint_name_to_us_idx, joint_names_us, joint_names_bz)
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
% create_obstacle_tower(obs_radius, obs_x, obs_y, obs_z, n_obs)
% save(fn_store, "q_traj", "qd_start", "qd_end");

end

function obstacles = create_obstacle_tower(obs_radius, obs_x, obs_y, obs_z, n_obs)

obstacles = zeros(4, n_obs);

for ii = 1 : n_obs
    obstacles(:, ii) = [obs_x; obs_y; obs_z + (ii-1)*obs_radius; obs_radius];
end

end




















































