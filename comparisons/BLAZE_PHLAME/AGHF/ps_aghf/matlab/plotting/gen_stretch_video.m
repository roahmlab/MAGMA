clear all;
clc;
close all;

addpath(genpath('../gen_ic_obs_free/'))

fp_mat_digit = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/test_scripts/digit/temp_storage/digit_stretch.mat";

sc_digit = {[-1.3, 1.3], [-1, 1.1], [-0.3, 2.4]};

width_video = 2000;
height_video = 2000;
t_total = 2.0;
solver_method = "aghf";

fp_video = fullfile( "final_storage_w_alpha/", solver_method + "_" + "digit_stretch");

fp_urdf = "/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-fixed-meshes.urdf";
show_floor = true;
x_lim = sc_digit{1};
y_lim = sc_digit{2};
z_lim = sc_digit{3};
az_el = [135, 8];
make_video_website(fp_urdf, fp_mat_digit, fp_video, solver_method, show_floor, width_video, height_video, t_total, x_lim, y_lim, z_lim, az_el);