% load aghf solution
% count collisions

%%
clear all;
clc;
close all;

%% paths

addpath(genpath("gen_ic_obs_free"));
addpath(genpath("video_creation"))
addpath(genpath("../../AGHF_pinnochio"));

%%
fp_urdf = "../../AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf";
fp_mat = "../tests/multi_obs_kinova_ini_k_10000_cons_100.mat";

model = create_model_from_urdf(fp_urdf);

data = load(fp_mat);

obstacles = data.obs_mat_values;
[~, n_obstacles] = size(obstacles);
q_traj = data.q_traj;


q_matrix = get_fk_matrix( q_traj', model );

n_collisions = 0;
for ii = 1 : n_obstacles
    obs_center = obstacles(1:3,  ii).';
    obs_radius = obstacles( 4, ii ).';
    obs_center = reshape(obs_center, [1, 1, 3]);
    diff = q_matrix - obs_center;
    l2_norm = vecnorm( diff, 2, 3 );
    is_collision = double( any( l2_norm(:) < obs_radius ) );
    if is_collision
        ii

    end
    n_collisions = n_collisions + is_collision;
    
end

% obs_center = obstacles(1:3,  3).'
% obs_radius = obstacles( 4, 3 ).'
% obs_center = reshape(obs_center, [1, 1, 3]);
% diff = q_matrix(1, 3, :) - obs_center
% l2_norm = vecnorm( diff, 2, 3 )
% is_collision = double( any( l2_norm(:) < obs_radius ) )



fp_video = "multi_obs_kinova_ini_k_10000_cons_100.avi";
t_total = 2.0;
width_video = 300;
height_video = 300;
make_video_kinova(fp_mat, fp_urdf, fp_video, t_total, width_video, height_video)








