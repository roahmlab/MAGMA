% Make videos for the website
%%
close all; clear all; clc;

%%
addpath(genpath("../plotting/"))
addpath(genpath("../../plotting/"))
addpath(genpath('../../../../AGHF_pinnochio/'))
addpath(genpath('../../gen_ic_obs_free/'))

fp_data_kino = "data_paper_figures/run_name-p=8-s_max=0.01-k=1000000000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=7-t_solve=0.154-fn_urdf=kinova.urdf-c_cons=1.0-k_cons=1000000000.0-scenario_name=test_easy_1.-k_p=10.0-k_v=10.0.mat";
fp_kino = "../../../../AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf";
fp_scenario_kino = "../../../../AGHF_comparisons/kinova_hard_obstacles/test_easy_1.mat";

axis_values_kino = [-0.9 0.9 -0.8 0.6 -0.15 inf];
add_floor_kino = false;
n_samples_kino = 6;
view_point = [115, 57];
% fp_img_kino = "data_paper_figures/paper_kinova_obstacles.pdf";
colors_kino = [
0.25, 0.88, 0.82, 1.0;
0.85, 0.65, 0.13, 1.0;
0.1137, 0.6902, 0.1961, 0.2;
    ];

width_video = 500;
height_video = 500;
t_total = 2.0;

view_data = {};
view_data(1).az = 98.0152;
view_data(1).el = 50;
view_data(1).cam_angle = 3.19;
view_data(1).fp_video = "test1.avi";

view_data(2).az = 140.49;
view_data(2).el = 58;
view_data(2).cam_angle = 3.19;
view_data(2).fp_video = "test2.avi";

view_data(3).az = 180;
view_data(3).el = 45.2;
view_data(3).cam_angle = 3.19;
view_data(3).fp_video = "test3.avi";

view_data(4).az = -112.9661;
view_data(4).el = 46.6333;
view_data(4).cam_angle = 3.19;
view_data(4).fp_video = "test4.avi";

view_data(5).az = -5.4747;
view_data(5).el = 50.6111;
view_data(5).cam_angle = 3.19;
view_data(5).fp_video = "test5.avi";


data_scenario = load(fp_scenario_kino);
q_sc = data_scenario.q_traj;
q0_sc = q_sc(1, :).';
qf_sc = q_sc(end, :).';



%%
make_video_mul_views(fp_kino, fp_data_kino, add_floor_kino, width_video,...
    height_video, t_total, axis_values_kino, view_data, colors_kino, q0_sc,...
    qf_sc)