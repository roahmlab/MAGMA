clear; clc;
% close all;

%% Imports
addpath(genpath('../../AGHF_pinnochio/'))
addpath(genpath('../../ps_aghf/matlab/Waiter_experiments/waiter_utils'))
addpath(genpath('../../ps_aghf/matlab/new_cheb_utils'))
addpath(genpath("../../ps_aghf/matlab/gen_ic_obs_free"));
addpath(genpath("../../ps_aghf/video_creation"));
addpath(genpath("../../AGHF_pinnochio"));

%% Define Robot and visualization colors

%colors for visualizing initial and final position
color_ini = [0, 0.5, 0.5];
color_end = [1, 0.84, 0];

% Path to Kinova Gen3 URDF file
fp_urdf = "../urdfs/kinova-gen3/kinova.urdf";

% Create the robot model from URDF
model = create_model_from_urdf(fp_urdf);

% import robot for visualization
robot = importrobot(fp_urdf);
robot.DataFormat = 'col';

%% Define the directory and load in the scene from a csv
dir_name = '.';


for i_env = 3:14
    scene_name = sprintf('%s/scene_%03d.csv', dir_name, i_env);  % Zero-pad i_env to 3 digits
    [q_start, q_goal, obstacle_centers, obstacle_dims, n_obs] = load_scenario_csv(scene_name);
    
    obstacles = [obstacle_centers, obstacle_dims];
    viz_scenario_setup(robot, obstacles, q_start.', q_goal.')
end

%% Visualize harder kitchen scenarios

% Single arm Kitchen
scene_name = sprintf('%s/extras/kitchen_1arm.csv', dir_name);  % Zero-pad i_env to 3 digits
[q_start, q_goal, obstacle_centers, obstacle_dims, n_obs] = load_scenario_csv(scene_name);
    
obstacles = [obstacle_centers, obstacle_dims];
viz_scenario_setup(robot, obstacles, q_start.', q_goal.')

%%
robot2_urdf = sprintf('%s/extras/kinova_two_arm_branched_closer.urdf', dir_name);
robot2 = importrobot(robot2_urdf);
robot2.DataFormat = 'col';

% Dual arm Kitchen
scene_name = sprintf('%s/extras/kitchen_2arm.csv', dir_name);  % Zero-pad i_env to 3 digits
[q_start, q_goal, obstacle_centers, obstacle_dims, n_obs] = load_scenario_csv(scene_name);
    
obstacles = [obstacle_centers - [0, 1, 0], obstacle_dims];
viz_scenario_setup(robot2, obstacles, q_start.', q_goal.')


% (Optional) Display the extracted data
% disp('qstart:');
% disp(qstart);
% disp('qgoal:');
% disp(qgoal);
% disp('Obstacle Centers:');
% disp(obstacle_centers);
% disp(['Number of Obstacles: ', num2str(n_obs)]);
