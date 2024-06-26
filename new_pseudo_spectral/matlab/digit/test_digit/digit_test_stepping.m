% Manually compute the initial and final configuration of digit waving.

%%
clear all;
clc;
close all;

%% Parameters for plotting
xlim_val = [-1, 1];
ylim_val = [-1, 1];
zlim_val = [-0.5, inf];
N = 22;
%% Show default pose

% Load the URDF file
% urdfFile = '../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf';

urdfFile = '../../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-v2.urdf';



robot = importrobot(urdfFile);

meshes_on = 0;

if meshes_on 
    mesh_flag = 'on';
else
    mesh_flag = 'off';
end

%% Joint configurations

config_standing = homeConfiguration(robot);

for ii = 1: N
    fprintf("%d : %s \n", ii, config_standing(ii).JointName)
end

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


%%
config_standing = homeConfiguration(robot);
for ii = 1: N
    fprintf("%d : %s : %f \n", ii, config_standing(ii).JointName, joint_values_ini(ii))
end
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






























