% load aghf solution
% count collisions

%%
clear all;
clc;
close all;

%% paths

addpath(genpath("gen_ic_obs_free"));
addpath(genpath("../../AGHF_pinnochio"));

%%
fp_urdf = "../../AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf";
fp_mat = "../test_scripts/kinova/temp_storage/kinova_test_hard.mat";

model = create_model_from_urdf(fp_urdf);

n_collisions = count_collisions(model, fp_mat);