% Load in the sparrow scenes and generate sphere oever-approximations for
% each obstacle

%%
clear all;
clc;
close all;

%% paths

addpath(genpath("../../ps_aghf/matlab/gen_ic_obs_free"));
addpath(genpath("../../ps_aghf/matlab/video_creation"))
addpath(genpath("../../AGHF_pinnochio"));

%%  load scenario
dir_name = '.';
i_env = 4;
fp_scenario = sprintf('%s/scene_%03d.csv', dir_name, i_env);  % Zero-pad i_env to 3 digits

[q_start, q_goal, obstacle_centers, obstacle_dims, n_obs] = load_scenario_csv(fp_scenario);


%% sphere scenarios
% (n_obstacles, 4)

% obtain the radius over approximations
joint_sphere_radius_max = 0.05;
sphere_radius = sqrt( sum( ( obstacle_dims ./ 2 ).^2 , 2) ) + joint_sphere_radius_max ;
obs_mat = [obstacle_centers, sphere_radius].';

%%

save("sph_approx_sc_4.mat", "obs_mat");