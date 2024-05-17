% In this script we generate a scenario such that we place an obstacle in a
% position in 3D space that is IN COLLISION with a solution trajectory of
% the AGHF implementation without barrier function for obstacles BUT it is
% not in collision with the initial trajectory. The goal is to have a
% sanity check test scenario to make sure that the obstacles are working
% for the kinova arm.
% This is a "manual script", running won't necessarily produce the desired
% result.
%%
clear all;
clc;
close all;

%%

% load matfile for an arbitrary solution -> q_traj_ini, q_traj_fin, fp_urdf
FOLDER_DATA ="/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/aug_kinova_constrained_worlds_gs/";
fn_pickle = "name=grid-search-kinova-single-world-p=11-s_max=100-k=100000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=7-t_solve=1.595944881439209-fn_urdf=kinova.urdf-c_cons=50-k_cons=100000.0-scenario_idx=22.mat";

fp_data = fullfile(FOLDER_DATA, fn_pickle);
data = load(fp_data);
q_traj_ini = data.q_traj_ini;
q_traj_fin = data.q_traj_fin;
fp_urdf = data.fp_urdf;

% load model
model = create_model_from_urdf(fp_urdf);
NB = model.NB;

% create containers
[ini_fk_sto] = get_fk_matrix(q_traj_ini, model);
[end_fk_sto] = get_fk_matrix(q_traj_fin, model);

%% Determine the obstacles

% try putting an obstacle at one of the joints of the end trajectory
% check if that obstacle is in collision q_traj_ini
% idem( the idem I did by modifying my code...)

pos_obs_1 = reshape( end_fk_sto(4, 3, :), [3, 1]);
radius_obs_1 = 0.05;
obs_mat_values = [pos_obs_1; radius_obs_1];

% make sure that the initial trajectory is not in collision
[~, ~, ~, obs_check_ini] = get_new_fk(obs_mat_values, ini_fk_sto, 1);
sum(obs_check_ini, "all") % should be 0

% make sure that the final trajectory IS IN COLLISION
[~, ~, ~, obs_check_fin] = get_new_fk(obs_mat_values, end_fk_sto, 1);
sum(obs_check_fin, "all") % should be > 0

%% create scenario 102 that uses the same BC and the obstacle we found.
q_traj = q_traj_ini;
qd_start = zeros(NB, 1);
qd_end = zeros(NB, 1);

SCENARIO_IDX = 102;
FOLDER_SCENARIOS = "../../../AGHF_comparisons/kinova_saved_random_worlds";
fp_scenario = fullfile(FOLDER_SCENARIOS, "scenario_" + num2str(SCENARIO_IDX) + ".mat");

save(fp_scenario, "obs_mat_values", "q_traj", "qd_start", "qd_end");
























































