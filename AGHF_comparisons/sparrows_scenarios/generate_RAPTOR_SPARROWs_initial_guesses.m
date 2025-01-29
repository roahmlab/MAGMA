clear; clc;
% close all;

%% Imports
addpath(genpath('../../AGHF_pinnochio/'))
addpath(genpath('../../ps_aghf/matlab/Waiter_experiments/waiter_utils'))
addpath(genpath('../../ps_aghf/matlab/new_cheb_utils'))
addpath(genpath("../../ps_aghf/matlab/gen_ic_obs_free"));
addpath(genpath("../../ps_aghf/video_creation"));
addpath(genpath("../../AGHF_pinnochio"));

%%

baseDir = pwd;
targetDir = fullfile(baseDir, '../RSS_PHLAME2_scenarios/RAPTOR_sparrows_obs_init_guess/');
%% Define the Bezier Polynomial Fit details
degree = 7;
plot_on = 0;
t_total = 2;
num_pts = 201;
t = linspace(0,t_total,num_pts);

% init_cons = 1 if you want to constrain the initial position, init_cons = 2 if you
% want to constrain the initial position and velocity, init_cons = 0 if no constraints
% same setup for fin_cons
init_cons = 2;
fin_cons = 2;

% system dimension
N = 7;

% Set qd,qdd, and u to zeros just as dummy variables
qd = zeros(N, length(t));
qdd = zeros(N, length(t));
u = zeros(N, length(t));

% no plotting fitted polynomials
super_plot_on = 0;

%% Define the directory and load in the scene from a csv
dir_name = '.';



for i_env = 1:14
    scene_name = sprintf('%s/scene_%03d.csv', dir_name, i_env);  % Zero-pad i_env to 3 digits
    
    % Use fileparts to separate the path, name, and extension
    [~, name, ext] = fileparts(scene_name);

    [q_start, q_goal, obstacle_centers, obstacle_dims, n_obs] = load_scenario_csv(scene_name);
    
    q_start_end = [q_start; q_goal];

    % Define the grid for the original matrix
    [x_original, y_original] = meshgrid(1:size(q_start_end,2), 1:size(q_start_end,1));
    
    % Define the grid for the new finer matrix
    [x_finer, y_finer] = meshgrid(1:size(q_start_end,2), linspace(1, size(q_start_end,1), num_pts));
    
    q_traj = interp2(x_original, y_original, q_start_end, x_finer, y_finer, 'linear');
    
    q = q_traj.';
    [coeffs, q_fitted_arr, qd_fitted_arr, qdd_fitted_arr,u_fitted_arr full_coeffs] = fit_and_plot_bezier_traj(t,q,qd,qdd,u,t,degree,init_cons, fin_cons, super_plot_on);
    
    output_file = fullfile(targetDir, strcat('RAPTOR_obs_guess_',name, '.txt'));
    writematrix(coeffs.q, output_file, 'Delimiter', ',');

end
