% generate video for kinova for a hard scenario

%%
clear all;
clc;
close all;

%% paths

addpath(genpath("../video_creation/"));
addpath(genpath("../gen_ic_obs_free/"));
addpath(genpath("../../../AGHF_pinnochio"));


fp_mat = "/home/cesarramos/repos/AGHF/ps_aghf/test_scripts/kinova/temp_storage/kinova_test_hard.mat";
fp_urdf = "/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf";
t_total = 2.0;
width_video = 300;
height_video = 300;
fp_video = "test.avi";

make_video_kinova(fp_mat, fp_urdf, fp_video, t_total, width_video, height_video)