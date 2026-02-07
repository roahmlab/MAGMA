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

obstacles = [-0.18, -0.2, 0.0, 0.17].';

multi_plot_config(robot, mesh_flag, joint_values_ini, xlim_val, ylim_val, zlim_val, obstacles, false);

multi_plot_config(robot, mesh_flag, joint_values_end, xlim_val, ylim_val, zlim_val, obstacles, false);


% plot_config(robot, mesh_flag, joint_values_ini, xlim_val, ylim_val, zlim_val, obstacles, false);
% plot_config(robot, mesh_flag, joint_values_end, xlim_val, ylim_val, zlim_val, obstacles, false);

%%
joint_values_ini.'
joint_values_end.'































