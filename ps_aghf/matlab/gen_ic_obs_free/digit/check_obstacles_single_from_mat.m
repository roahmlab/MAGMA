clear all;
clc;
close all;


%%
fp_urdf = '../../../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-v2.urdf';
robot = importrobot(fp_urdf);

config_standing = homeConfiguration(robot);
N = size( config_standing, 2 );

frame_names = cell(1, N);

for ii = 1: N
    frame_names{ii} = config_standing(ii).JointName;
end


%%
fp_mat = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/test_scripts/digit/temp_storage/single_step_obstacle_manual_tune.mat";

fwd_data = load(fp_mat);

q_traj_fin = fwd_data.q_traj_fwd.';
obs_mat_values = fwd_data.obstacles.';

%%
% end_fk_sto = get_fk_matrix(q_traj_fin, model);
[end_fk_sto] = get_fk_matrix_with_joint_names( q_traj_fin, robot, frame_names);

[~, ~, ~, obs_check] = get_new_fk(obs_mat_values, end_fk_sto, 1);
n_collisions = sum(obs_check, "all");
n_collisions
obs_check = ( n_collisions == 0 );