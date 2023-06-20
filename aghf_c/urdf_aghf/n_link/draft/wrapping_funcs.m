close all; clc; clear;

%% forward kinematics
FP_BASE = "/home/cesarramos/repos/AGHF";
urdf_fp = FP_BASE + "/aghf_c/urdf_aghf/urdf/dpend_v6.urdf"; 

%%
robot = importrobot(urdf_filename, 'DataFormat', 'column');
joint_angles = [0.0, 0.0];
% robot.JointPosition = joint_angles;

% config = [pi/2; 0.0];
% config = [-pi/2; 0];
config = sym('q', [2, 1], 'real');
ee_pos = getTransform(robot, config, 'lower_link', 'base_link');
ee_pos = ee_pos(1:3, 4);

%% forward kinematics symbolically
% robot = importrobot(urdf_filename, 'DataFormat', 'column');
model = create_model_from_urdf(urdf_fp);
q = sym('q', [2, 1], 'real');

% q = [0.0; 0.0];
% q = [pi/2; 0.0];
% q = [-pi/2; 0];

% spatialForwardKinematics(model, q, 3, 0, [eye(3), [0.2500;0;0]; 0 0 0 1])n
[R, p, dR, dp, ddR, ddp] = spatialForwardKinematics(model, q, 2, 0);
p
% spatialForwardKinematics(robot, q, jointInd, frameInd, endX, baseX, compactForm, spatialForm)

%% function wrapping
% Define the original lambda function with multiple outputs
originalLambda = @(x) [x.^2, x+1];

% Define the modifier functions
modifier1 = @(output) output + 1;
modifier2 = @(output) output - 1;

% Call the modifyOutput function to create a new lambda function
modifiers = {modifier1, modifier2};
modifiedLambda = modifyOutput(originalLambda, modifiers);

% Test the modified lambda function
result = modifiedLambda(2);  % Calls the originalLambda(2) and modifies each output

% disp(result[1]);  % Output of the first modified output: 5
% disp(result{2});  % Output of the second modified output: 1

originalLambda(2)
modifiedLambda(2)

function outputLambda = modifyOutput(inputLambda, modifiers)
    outputLambda = @(x) cell2mat(cellfun(@(output, modifier) modifier(output), ...
        num2cell(inputLambda(x)), modifiers, 'UniformOutput', false));
end











% 
% f_h = @(x, y) func_swap(x, y);
% 
% % [r1, r2] = f_h(1, 2);
% 
% function new_lambda = wrapper(f_h)
%     new_lambda = @(x, y) f_h(x, y)
% end
% 
% function [a, b] = func_swap(x, y)
%     a = y;
%     b = x;
% end
% 
% function outputLambda = modifyOutput(inputLambda, modifiers)
%     outputLambda = @(x) cellfun(...
%         @(output, modifier) modifier(output),...
%         num2cell(inputLambda(x)), ...
%         modifiers, ...
%         'UniformOutput',...
%         false);
% end
