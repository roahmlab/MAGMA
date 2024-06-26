% Manually compute the initial and final configuration of digit waving.

%%
clear all;
clc;
close all;

%% Parameters for plotting
xlim_val = [-1, 1];
ylim_val = [-1, 1];
zlim_val = [-0.5, inf];

%% Show default pose

% Load the URDF file
urdfFile = '../../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf';
robot = importrobot(urdfFile);

meshes_on = 0;

if meshes_on 
    mesh_flag = 'on';
else
    mesh_flag = 'off';
end

%% Joint configurations
joint_standing = [0.10; 0; 0; 0; -0.20; 0; -0.30; 0; 0; 0; 0; -0.20; 0; -0.10; 0.080; 0.020; -0.10; -0.10; 0; 0; 0; 0]; 


config_standing = homeConfiguration(robot);
for i = 1:numel(joint_standing)
    config_standing(i).JointPosition = joint_standing(i);
end

for ii = 1: numel(joint_standing)
    fprintf("%d : %s \n", ii, config_standing(ii).JointName)
end

%% frames to change
% frames = ['left_shoulder_pitch', 'left_shoulder_roll', 'left_shoulder_yaw', 'left_elbow'];
% frame_idx = [9, 8, 10, 11];

%%
joint_values_ini = [0.10, 0, 0, 0, -0.20, 0, -0.30, 0, 0, 0, 0, -0.20, 0, -0.10, 0.080, 0.020, -0.10, -0.10, 0, 0, 0, 0,];



joint_values_end = [0, -0.20, 0.80, -0.40, 1.1, 0.30, -0.40, 0, 0, 0, 0, 0, 0, -0.60, -0.40, 1, 0, 0, -0.30, 3.14100, 0, -0.70,];



% joint_step_ini = joint_standing;
% joint_wave_ini(8) = -pi/2;
% joint_wave_ini(10) = pi/2;
% joint_wave_ini(7)

% joint_wave_fin = joint_wave_ini;
% joint_wave_fin(11) = pi/2;

%%
plot_config(robot, mesh_flag, joint_values_ini, xlim_val, ylim_val, zlim_val);
plot_config(robot, mesh_flag, joint_values_end, xlim_val, ylim_val, zlim_val);

%%
joint_values_ini.'
joint_values_end.'
%%  helper functions
function plot_config(robot, mesh_flag, joint_positions, xlim_val, ylim_val, zlim_val)
joint_config = homeConfiguration(robot);
for i = 1:numel(joint_positions)
    joint_config(i).JointPosition = joint_positions(i);
end

figure;
show(robot, joint_config, Visuals=mesh_flag);
xlim(xlim_val);
ylim(ylim_val);
zlim(zlim_val);

hold on;
view(90, 0);
% Add text labels for each frame
frames = robot.Bodies;
for i = 1:length(frames)
    % Get the transform of the current frame
    tform = getTransform(robot, joint_config, frames{i}.Name);
    % Get the position of the frame
    pos = tform2trvec(tform);
    % Display the name of the frame at its position
    text(pos(1), pos(2), pos(3), frames{i}.Name, 'FontSize', 8, 'Color', 'r', 'Interpreter', 'none');
end

hold off;

end






























