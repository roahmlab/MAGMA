% Plots the initial trajectory and the final trajectory.
% The final trajectory was obtained using the AGHF.

%%
clear all;
clc;
close all;

%% Paths
addpath('../../../AGHF_comparisons/urdfs/');
addpath(genpath('../../../AGHF_pinnochio/'))

%%

FOLDER_DATA = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/aug_kinova_constrained_worlds_gs";
% FOLDER_DATA = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/aug_kinova_constrained_worlds_gs_test";
% FOLDER_DATA = "../../psaghf/storage/kinova_obstacle_avoidance_tests";
% FN_DATA = "name=grid-search-kinova-single-world-p=10-s_max=10-k=10000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=7-t_solve=12.196849822998047-fn_urdf=kinova.urdf-c_cons=50-k_cons=10000.0.mat";
% FP_DATA = fullfile(FOLDER_DATA, FN_DATA);

fns_data = dir(FOLDER_DATA + "/*.mat");



for ii = 1 : length(fns_data)
    fn = fns_data(ii).name;
    fprintf("data: %s\n", fn);

    FP_DATA = fullfile(FOLDER_DATA, fn);
    % load data
    data = load(FP_DATA);
    q_traj_ini = data.q_traj_ini;
    q_traj_fin = data.q_traj_fin;
    % q_traj_ini(1, :).'
    fp_urdf = data.fp_urdf;
    obs_mat_values = data.obs_mat.'; % transpose required
    [n_times, NB] = size(q_traj_ini);
    
    % load model
    model = create_model_from_urdf(fp_urdf);
    
    % create containers
    [ini_fk_sto] = get_fk_matrix(q_traj_ini, model);
    [end_fk_sto] = get_fk_matrix(q_traj_fin, model);
    
    plot_aghf_solution(ini_fk_sto, obs_mat_values);
    plot_aghf_solution(end_fk_sto, obs_mat_values);
    [new_pos_fk_f_initraj, ~, ~, obs_check_initraj] = get_new_fk(obs_mat_values, ini_fk_sto, 1);
    [new_pos_fk_f, ~, ~, obs_check] = get_new_fk(obs_mat_values, end_fk_sto, 1);
    sum(obs_check, "all")
end

%% Let us see if my IK code can generate a collision free solution for that obstacle


% idx_time = 5;
% plot_two_configs(squeeze( ini_fk_sto(idx_time, :, :) ), squeeze( end_fk_sto(idx_time, :, :) ), obs_mat_values );
% for idx_time = 1 : n_times    
%     plot_two_configs(squeeze( ini_fk_sto(idx_time, :, :) ), squeeze( end_fk_sto(idx_time, :, :) ), obs_mat_values );
% end

% figure 5
% data: name=grid-search-kinova-single-world-p=10-s_max=10-k=10000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=7-t_solve=8.207752227783203-fn_urdf=kinova.urdf-c_cons=50-k_cons=10000.0.mat



