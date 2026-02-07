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
fp_data = "/home/cesarramos/repos/AGHF/AGHF_comparisons/aligator/test_scripts/temp_storage/data_aligator_test.mat";



data = load(fp_data);
q_traj_fin = data.q_traj_fwd; % should be [n_times, NB]

fp_urdf = data.fp_urdf;

obs_mat_values = data.obs_mat; % transpose required
[n_times, NB] = size(q_traj_fin);

% load model
model = create_model_from_urdf(fp_urdf);

% create containers
[end_fk_sto] = get_fk_matrix(q_traj_fin, model);

%%
% plot_aghf_solution(end_fk_sto, obs_mat_values);
[new_pos_fk_f, ~, ~, obs_check] = get_new_fk(obs_mat_values, end_fk_sto, 1);
sum(obs_check, "all")

%%
figure();
for ii = 1 : 7
    subplot(7, 1, ii);
    plot(q_traj_fin(:, ii))
end