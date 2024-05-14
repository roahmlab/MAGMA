% Plots the initial trajectory and the final trajectory.
% The final trajectory was obtained using the AGHF.

%%
clear all;
clc;
close all;

FOLDER_DATA = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/aug_kinova_constrained_worlds_gs";
FN_DATA = "name=grid-search-kinova-single-world-p=10-s_max=1-k=10000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=7-t_solve=3.1543731689453125-fn_urdf=kinova.urdf-c_cons=50-k_cons=10000.0.mat";
FP_DATA = fullfile(FOLDER_DATA, FN_DATA);

% load data
data = load(FP_DATA);
q_traj_ini = data.q_traj_ini;
q_traj_fin = data.q_traj_fin;
fp_urdf = data.fp_urdf;
obs_mat_values = data.obs_mat;
[n_times, NB] = size(q_traj_ini);

% load model
model = create_model_from_urdf(fp_urdf);

% create containers
[ini_fk_sto] = get_fk_matrix(q_traj_ini, model);
[end_fk_sto] = get_fk_matrix(q_traj_fin, model);

idx_time = 5;
plot_two_configs(squeeze( ini_fk_sto(idx_time, :, :) ), squeeze( end_fk_sto(idx_time, :, :) ), obs_mat_values );


