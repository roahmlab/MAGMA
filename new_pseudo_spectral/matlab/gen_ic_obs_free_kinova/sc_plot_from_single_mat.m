% Plots the initial trajectory and the final trajectory.

%%
clear all;
clc;
close all;

%% Paths
addpath('../../../AGHF_comparisons/urdfs/');
addpath(genpath('../../../AGHF_pinnochio/'))

%%
% fp_data = "/home/cesarramos/repos/AGHF/AGHF_comparisons/Crocoddyl/test_scripts/temp_storage/data_croco_spheres.mat";
fp_data = "/home/cesarramos/repos/AGHF/AGHF_comparisons/Crocoddyl/storage/kinova_constrained_obstacles_from_scenarios/kinova_constrained_id=1-sc_idx=15-k_cont=0.1-weight_x=0.0001-weight_u=0.01-weight_xf=1.0-w_obs=0.1-w_obs_fin=0.1alpha_log-=0.01-dt=0.01-robot_name=kinova_gen3data_m.mat";



data = load(fp_data);
q_traj_fin = data.q_traj_fwd.';
fp_urdf = data.fp_urdf;

obs_mat_values = data.obs_mat; % transpose required
[n_times, NB] = size(q_traj_fin);

% load model
model = create_model_from_urdf(fp_urdf);

% create containers
[end_fk_sto] = get_fk_matrix(q_traj_fin, model);

plot_aghf_solution(end_fk_sto, obs_mat_values);
[new_pos_fk_f, ~, ~, obs_check] = get_new_fk(obs_mat_values, end_fk_sto, 1);
sum(obs_check, "all")