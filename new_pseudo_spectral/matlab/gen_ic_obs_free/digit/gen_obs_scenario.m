% Plots the initial trajectory and the final trajectory.

%%
clear all;
clc;
close all;

%% Paths
addpath('../../../AGHF_comparisons/urdfs/');
addpath(genpath('../../../AGHF_pinnochio/'))

fp_data = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/storage/digit_single_step_tune_smax_20/name=grid-search-digit-tune-p=5-s_max=20-k=50000000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=22-t_solve=7.786191940307617-fn_urdf=digit-v3-modified-pinned.urdf-scenario_idx=None_trajectories.mat";

data = load(fp_data);
q_traj_fin = data.q_traj_fin; % should be [n_times, NB]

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

%%

plot_scenario_and_obstacles(end_fk_sto, [], "a", false)