
addpath(genpath('../../ps_aghf/matlab/Waiter_experiments/waiter_utils'))
%%
baseDir = pwd;
sourceDir = fullfile(baseDir, 'pendulum_from_aghf_soln/');
sourceDir2 = fullfile(baseDir, 'kinova_constrained_no_obs_xmax/');
sourceDir3 = fullfile(baseDir, 'bimanual_and_trimanual_kinova/');
targetDir = fullfile(baseDir, 'RAPTOR_swingups_init_guess/');

mat_files = dir(fullfile(sourceDir, '*.mat'));

%% Fit Bezier curve to initial trajectory and get coefficients for RAPTOR
degree = 7;
plot_on = 0;
t_total = 2;
t_finer = linspace(0,t_total,100);

% init_cons = 1 if you want to constrain the initial position, init_cons = 2 if you
% want to constrain the initial position and velocity, init_cons = 0 if no constraints
% same setup for fin_cons
init_cons = 2;
fin_cons = 2;

% N = 1:5;

% for i = 1:length(N)
for i = 1:length(mat_files)
    
    % system_dim = i;
    % matfile_name = strcat('scenario_pendulum_swingup_n_links=',num2str(system_dim));
    
    matfile_name = mat_files(i).name;
    matfile = fullfile(sourceDir,matfile_name);

    data = load(matfile);
    coeffs = zeros((degree+1-init_cons-fin_cons)*size(data.q_traj,2),1);

    q = data.q_traj.';
    t = linspace(0,t_total,length(data.q_traj));

    % Set qd,qdd, and u to zeros just as dummy variables
    qd = zeros(size(q,1), length(t));
    qdd = zeros(size(q,1), length(t));
    u = zeros(size(q,1), length(t));
    
    % no plotting fitted polynomials
    super_plot_on = 0;
        
    [coeffs, q_fitted_arr, qd_fitted_arr, qdd_fitted_arr,u_fitted_arr full_coeffs] = fit_and_plot_bezier_traj(t,q,qd,qdd,u,t_finer,degree,init_cons, fin_cons, super_plot_on);
    
    output_file = fullfile(targetDir, strcat(matfile_name, '.txt'));
    writematrix(coeffs.q, output_file, 'Delimiter', ',');
end

%% Kinova Swingups

% Regular Kinova Scenario 1
matfile_name = 'kinova_no_obs_scene_1.mat';
matfile = fullfile(sourceDir2, matfile_name);
data = load(matfile);
coeffs = zeros((degree+1-init_cons-fin_cons)*size(data.q_traj,2),1);

q = data.q_traj.';
t = linspace(0,t_total,length(data.q_traj));

% Set qd,qdd, and u to zeros just as dummy variables
qd = zeros(size(q,1), length(t));
qdd = zeros(size(q,1), length(t));
u = zeros(size(q,1), length(t));

% no plotting fitted polynomials
super_plot_on = 0;
    
[coeffs, q_fitted_arr, qd_fitted_arr, qdd_fitted_arr,u_fitted_arr full_coeffs] = fit_and_plot_bezier_traj(t,q,qd,qdd,u,t_finer,degree,init_cons, fin_cons, super_plot_on);

output_file = fullfile(targetDir, strcat(matfile_name, '.txt'));
writematrix(coeffs.q, output_file, 'Delimiter', ',');


%% Bimanual and Trimanual Kinova

mat_files = dir(fullfile(sourceDir3, '*.mat'));

for i = 1:length(mat_files)
    
    % system_dim = i;
    % matfile_name = strcat('scenario_pendulum_swingup_n_links=',num2str(system_dim));
    
    matfile_name = mat_files(i).name;
    matfile = fullfile(sourceDir3,matfile_name);

    data = load(matfile);
    coeffs = zeros((degree+1-init_cons-fin_cons)*size(data.q_traj,2),1);

    q = data.q_traj.';
    t = linspace(0,t_total,length(data.q_traj));

    % Set qd,qdd, and u to zeros just as dummy variables
    qd = zeros(size(q,1), length(t));
    qdd = zeros(size(q,1), length(t));
    u = zeros(size(q,1), length(t));
    
    % no plotting fitted polynomials
    super_plot_on = 0;
        
    [coeffs, q_fitted_arr, qd_fitted_arr, qdd_fitted_arr,u_fitted_arr full_coeffs] = fit_and_plot_bezier_traj(t,q,qd,qdd,u,t_finer,degree,init_cons, fin_cons, super_plot_on);
    
    output_file = fullfile(targetDir, strcat(matfile_name, '.txt'));
    writematrix(coeffs.q, output_file, 'Delimiter', ',');
end