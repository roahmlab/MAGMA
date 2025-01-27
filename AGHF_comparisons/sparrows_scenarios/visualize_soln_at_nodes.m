%%
clear all;
clc;
close all;

%% paths

addpath(genpath("../../ps_aghf/matlab/gen_ic_obs_free"));
addpath(genpath("../../ps_aghf/matlab/video_creation"))
addpath(genpath("../../AGHF_pinnochio"));

%%
fp_urdf = "../urdfs/kinova-gen3/kinova.urdf";
fp_mat = "../../ps_aghf/test_scripts/kinova/temp_storage/kinova_test_sparrows.mat";

model = create_model_from_urdf(fp_urdf);

data = load(fp_mat);

q_traj = data.q_traj;
q_nodes = data.Xi_aghh_soln(:, 1:7);

q_matrix = get_fk_matrix( q_traj', model );
fk_nodes = get_fk_matrix(q_nodes, model);

% fp_scenario  = data.fp_scene;
dir_name = '.';
i_env = 4;
fp_scenario = sprintf('%s/scene_%03d.csv', dir_name, i_env);  % Zero-pad i_env to 3 digits

% import robot for visualization
robot = importrobot(fp_urdf);
robot.DataFormat = 'col';
%% load sparrows scenario

[q_start, q_goal, obstacle_centers, obstacle_dims, n_obs] = load_scenario_csv(fp_scenario);

% REmove to have only one obstacle
% obstacle_centers = obstacle_centers(1, :);
% obstacle_dims = obstacle_dims(1, :);
% n_obs = 1;


obstacles = [obstacle_centers, obstacle_dims];
ii = 4;
viz_scenario_setup(robot, obstacles, q_nodes(ii, :).', q_nodes(ii+1, :).');
%%

% Define the box
boxCenter = [0.3, 0.0, 0.22];
boxDimensions = [0.2, 0.2, 0.2];

% Define the point
point = [0, 0, 0.15643];

% Compute the distance
[distance, is_inside] = distancePointToBox(point, boxCenter, boxDimensions);
% disp(['Distance from point to box: ', num2str(distance)]);
disp(['Point1: Distance = ', num2str(distance), ', Inside = ', num2str(is_inside)]);

%%

function [distance, isInside] = distancePointToBox(point, boxCenter, boxDimensions)
    % Extract min and max bounds of the box
    min_bound = boxCenter - boxDimensions / 2;
    max_bound = boxCenter + boxDimensions / 2;

    % Check if the point is inside the box
    isInside = all(point >= min_bound & point <= max_bound);

    % Clamp the point to the box boundaries
    clamped_point = max(min_bound, min(max_bound, point));

    % Compute the Euclidean distance
    distance = norm(point - clamped_point);
end