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
fp_mat = "../test_scripts/kinova/temp_storage/kinova_test_sparrows.mat";

model = create_model_from_urdf(fp_urdf);

data = load(fp_mat);

q_traj = data.q_traj;
q_nodes = data.Xi_aghh_soln(:, 1:7);

q_matrix = get_fk_matrix( q_traj', model );
fk_nodes = get_fk_matrix(q_nodes, model);

fp_video = "kinova_sparrows.avi";
t_total = 2.0;
width_video = 300;
height_video = 300;
% make_video_kinova(fp_mat, fp_urdf, fp_video, t_total, width_video, height_video)