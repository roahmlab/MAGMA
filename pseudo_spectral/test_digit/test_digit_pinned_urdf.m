
%% Show default pose
% Load the URDF file
% urdfFile = '../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned.urdf';
urdfFile = '../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-fixed-meshes.urdf';
robot = importrobot(urdfFile);

meshes_on = 1;

if meshes_on 
    mesh_flag = 'on';
else
    mesh_flag = 'off';
end

% figure;
% show(robot,Visuals=mesh_flag)

%% Digit Standing
%standing config
jointPositions = [0.10; 0; 0; 0; -0.20; 0; -0.30; 0; 0; 0; 0; -0.20; 0; -0.10; 0.080; 0.020; -0.10; -0.10; 0; 0; 0; 0]; 

% Apply the joint positions to the robot configuration
config_stretched = homeConfiguration(robot);

for i = 1:numel(jointPositions)
    config_stretched(i).JointPosition = jointPositions(i);
end

% Visualization with meshes
figure;
show(robot, config_stretched, 'Visuals', mesh_flag);
title('Digit Standing');

%% Digit Stretching
% Set a given pose for the robot (example: joint positions)
% % Adjust the joint positions according to your specific robot
% %stretched config
% jointPositions = [0; -0.20; 0.80; -0.40; 1.1; 0.30; -0.40; 0; 0; 0; 0; 0; 0; -0.60; -0.40; 1; 0; 0; -0.30; 3.14100; 0; -0.70];
% 
% % Apply the joint positions to the robot configuration
% config_stretched = homeConfiguration(robot);
% 
% for i = 1:numel(jointPositions)
%     config_stretched(i).JointPosition = jointPositions(i);
% end
% 
% % Visualization with meshes
% figure;
% show(robot, config_stretched, 'Visuals', mesh_flag);
% title('Digit Stretching');