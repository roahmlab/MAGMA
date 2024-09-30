% load a python pickle and extract the solution from the aghf% Plots the initial trajectory and the final trajectory.

%%
clear all;
clc;
close all;

%% Paths
addpath('../../../AGHF_comparisons/urdfs/');
addpath(genpath('../../../AGHF_pinnochio/'))
addpath(genpath('../gen_ic_obs_free/'))
addpath("plotting/")


fp_data = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/digit_single_step_tune_smax_20/name=grid-search-digit-tune-p=5-s_max=20-k=50000000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=22-t_solve=7.786191940307617-fn_urdf=digit-v3-modified-pinned.urdf-scenario_idx=None_trajectories.mat";

data = load(fp_data);
q_traj_fin = data.q_traj_fin; % should be [n_times, NB]
q_traj_ini = data.q_traj_ini;

fp_urdf = data.fp_urdf;

[n_times, NB] = size(q_traj_fin);

% load model
% model = create_model_from_urdf(fp_urdf);
robot = importrobot( fp_urdf );

%% create containers
% [end_fk_sto] = get_fk_matrix(q_traj_fin, model);

config_standing = homeConfiguration(robot);
N = size( config_standing, 2 );
frame_names = cell(1, N);

for ii = 1: N
    frame_names{ii} = config_standing(ii).JointName;
end

end_fk_sto = get_fk_matrix_with_joint_names( q_traj_fin, robot, frame_names);
ini_fk_sto = get_fk_matrix_with_joint_names( q_traj_ini, robot, frame_names) ;
%%

xlim_val = [-1, 1];
ylim_val = [-1, 1];
zlim_val = [-0.5, inf];
mesh_flag = 'off';
obstacles = zeros(4, 1);
obstacles(1:3, 1) = [-0.18; -0.2; 0];
obstacles(4, 1) = 0.1;
[new_pos_fk, obs_diff, obs_dist, obs_check] = get_new_fk(obstacles, ini_fk_sto, 1);
sum(obs_check, "all")


%%
% time_idx = 1;
figure_width = 500;
figure_height = 500;
% plot_config(robot, mesh_flag, q_traj_fin(time_idx, :), xlim_val, ylim_val, zlim_val, obstacles);
multi_plot_config(robot, mesh_flag, q_traj_fin(6, :), xlim_val, ylim_val, zlim_val, obstacles, false, figure_width, ...
        figure_height, true)

multi_plot_config(robot, mesh_flag, q_traj_fin(1, :), xlim_val, ylim_val, zlim_val, obstacles, false, figure_width, ...
        figure_height, true)

%%
% plot_scenario_and_obstacles(end_fk_sto, [], "a", false)

[new_pos_fk, obs_diff, obs_dist, obs_check] = get_new_fk(obstacles, ini_fk_sto, 1);
sum(obs_check, "all")














