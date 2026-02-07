% Manually compute the initial and final configuration of digit waving.

%%
clear all;
clc;
% close all;

%% Parameters for plotting
xlim_val = [-1, 1];
ylim_val = [-1, 1];
zlim_val = [-0.5, inf];

%% Show default pose

% Load the URDF file
urdfFile = '../../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-fixed-meshes.urdf';

% urdf_fb = "../../../AGHF_comparisons/urdfs/digit/digit-v3-armfixed-floatingbase.urdf";
robot = importrobot(urdfFile);
robot.DataFormat = 'col';

% robot_fb = importrobot(urdf_fb);
% meshes_on = 1;
% 
% if meshes_on 
%     mesh_flag = 'on';
% else
%     mesh_flag = 'off';
% end

%%
joint_values_ini =[0.03358,
 -0.221485,
 0.877359,
 0.0115728,
 0.448144,
 0.017877,
 -0.337767,
 0,
 0,
 0,
 0,
 -0.342536,
 0.0181872,
 -0.0867913,
 -0.0173879,
 0.72856,
 -0.57865,
 0.0453272,
 0,
 0,
 0,
 0];




joint_values_end = [0.0453272,
 -0.57865,
 0.72856,
 -0.0173877,
 -0.0867914,
 0.0181872,
 -0.342536,
 0,
 0,
 0,
 0,
 -0.337767,
 0.017877,
 0.448144,
 0.0115727,
 0.877358,
 -0.221485,
 0.03358,
 0,
 0,
 0,
 0];

%% Plot with meshes
% joint_standing = [0.10; 0; 0; 0; -0.20; 0; -0.30; 0; 0; 0; 0; -0.20; 0; -0.10; 0.080; 0.020; -0.10; -0.10; 0; 0; 0; 0]; 
joint_standing = joint_values_ini;
figure_width = 1e3;
figure_height = 1e3;
% xlim_v = [-0.5, 1];
% ylim_v = [-1, 1];
xlim_v = [-2, 2];
ylim_v = [-2, 2];
zlim_v = [-0.5, inf];
show_figure = true;
view_val = 3;
% view_val = 2;

obs_1 = [-0.18; -0.2; 0; 0.13];
obs_2 = [-0.18; -0.2; 0.17; 0.13];
obs_3 = [-0.18; -0.4; 0; 0.15];
obs_4 = [-0.18; -0.4; 0.2; 0.15];
obs_5 = [-0.18; -0.4; 0.4; 0.15];
obs_6 = [-0.18; -0.4; 0.6; 0.15];
obstacles = [obs_1, obs_2, obs_3, obs_4, obs_5, obs_6];
single_show_config( robot, joint_standing, xlim_v, ylim_v, zlim_v, obstacles, figure_width, figure_height, show_figure, view_val);

%% plot digit with correct meshes
% robot_fb.DataFormat = 'col';
% x0_fb = zeros(40, 1);

% plot_config(robot_fb, 'on', x0_fb, [-inf, inf], [-inf, inf], [-1, 1]);


%% Joint configurations
% joint_standing = [0.10; 0; 0; 0; -0.20; 0; -0.30; 0; 0; 0; 0; -0.20; 0; -0.10; 0.080; 0.020; -0.10; -0.10; 0; 0; 0; 0]; 
% joint_standing = zeros(22, 1);
% 
% config_standing = homeConfiguration(robot);
% for i = 1:numel(22)
%     % config_standing(i).JointPosition = joint_standing(i);
%     joint_standing(i, 1) = config_standing(i).JointPosition;
% end

% for ii = 1: numel(joint_standin   g)
%     fprintf("%d : %s \n", ii, config_standing(ii).JointName)
% end

%% show config
% figure_width = 1000;
% figure_height = 1000;
% show_figure = true;
% view_val = 3;
% title_str= '';
% single_show_config(robot, joint_standing, xlim_val, ylim_val, zlim_val, [], figure_width, ...
%     figure_height, show_figure, view_val, title_str)


%%
% robot.DataFormat = 'struct';
% plot_config(robot, 'on', joint_standing, xlim_val, ylim_val, zlim_val);
% plot_config(robot, 'off', joint_wave_ini, xlim_val, ylim_val, zlim_val);

%%  helper functions
% function plot_config(robot, mesh_flag, joint_positions, xlim_val, ylim_val, zlim_val)
% joint_config = homeConfiguration(robot);
% for i = 1:numel(joint_positions)
%     joint_config(i).JointPosition = joint_positions(i);
% end
% 
% figure;
% show(robot, joint_config, Visuals=mesh_flag);
% xlim(xlim_val);
% ylim(ylim_val);
% zlim(zlim_val);
% 
% hold on;
% view(90, 0);
% % Add text labels for each frame
% frames = robot.Bodies;
% for i = 1:length(frames)
%     % Get the transform of the current frame
%     tform = getTransform(robot, joint_config, frames{i}.Name);
%     % Get the position of the frame
%     pos = tform2trvec(tform);
%     % Display the name of the frame at its position
%     text(pos(1), pos(2), pos(3), frames{i}.Name, 'FontSize', 8, 'Color', 'r', 'Interpreter', 'none');
% end
% 
% hold off;

% end






























