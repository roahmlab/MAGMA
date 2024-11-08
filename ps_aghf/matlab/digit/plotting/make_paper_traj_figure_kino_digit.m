% In this script we generate figures for a digit trajectory and a kinova 
% trajectory. In both we show the initial, final pose and intermediate
% poses.

close all; clear all; clc;

%%
addpath("../plotting/")
addpath(genpath('../../../../AGHF_pinnochio/'))
addpath(genpath('../../gen_ic_obs_free/'))

%% common

figure_offset = 0.0;
screen_position = [ 20.7292, 0, 12.0104, 12.0104];


%% Kinova

fp_kino = "../../../../AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf";

% test_easy_scenario_3
fp_data_kino = "data_paper_figures/run_name-p=8-s_max=0.1-k=1000000000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=7-t_solve=0.325-fn_urdf=kinova.urdf-c_cons=1.0-k_cons=1000000000.0-scenario_name=test_easy_3.-k_p=10.0-k_v=10.0.mat";
fp_scenario_kino = fp_data_kino;

% test_easy_scenario_9
% fp_data_kino = "data_paper_figures/run_name-p=8-s_max=0.1-k=1000000000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=7-t_solve=0.232-fn_urdf=kinova.urdf-c_cons=1.0-k_cons=1000000000.0-scenario_name=test_easy_9.-k_p=10.0-k_v=10.0.mat";
% fp_scenario_kino = fp_data_kino;

% original scenario 
% fp_data_kino = "data_paper_figures/run_name-p=8-s_max=0.01-k=1000000000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=7-t_solve=0.154-fn_urdf=kinova.urdf-c_cons=1.0-k_cons=1000000000.0-scenario_name=test_easy_1.-k_p=10.0-k_v=10.0.mat";
% fp_scenario_kino = "../../../../AGHF_comparisons/kinova_hard_obstacles/test_easy_1.mat";

axis_values_kino = [-0.9 0.9 -0.8 0.8 -0.15 inf];
add_floor_kino = false;
n_samples_kino = 6;
% view_point = [115, 57];
view_point = [-7.8234, 49.4227];
camera_angle = 4.3749;
fp_img_kino = "data_paper_figures/paper_kinova_obstacles_sce3.pdf";
colors_kino = [
0.25, 0.88, 0.82, 1.0;
0.85, 0.65, 0.13, 1.0;
0.1137, 0.6902, 0.1961, 0.2;
    ];

gen_img_exposure(fp_data_kino, fp_kino, fp_scenario_kino, colors_kino, ...
    axis_values_kino, add_floor_kino, n_samples_kino, screen_position, ...
    view_point, fp_img_kino, figure_offset, camera_angle);


%% Digit
fp_data_digit = "data_paper_figures/run_name-p=6-s_max=1.0-k=10000000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=22-t_solve=1.877-fn_urdf=digit-v3-modified-pinned-fixed-meshes.urdf-scenario_name=scenario_stretch.-k_p=100.0-k_v=100.0.mat";
fp_digit = "../../../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-fixed-meshes.urdf";
fp_scenario_digit = "../../../../AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios/scenario_stretch.mat";
axis_values_digit = [-1.3 0.9 -0.8 0.6 -0.15 inf];
add_floor_digit = true;
n_samples_digit = 6;
view_point = [147, 28];
colors_digit = [
0.25, 0.88, 0.82, 0.5;
0.85, 0.65, 0.13, 1.0;
0.1137, 0.6902, 0.1961, 0.2;
    ];
fp_img_digit = "data_paper_figures/paper_digit_stretch.pdf";
gen_img_exposure(fp_data_digit, fp_digit, fp_scenario_digit, ...
    colors_digit, axis_values_digit, add_floor_digit, n_samples_digit, ...
    screen_position, view_point, fp_img_digit, figure_offset);

%% Helper
function gen_img_exposure(fp_data, fp_urdf, fp_scenario, colors, ...
    axis_values, add_floor, n_samples, screen_position, view_point, ...
    fp_img, figure_offset, camera_angle)

if nargin < 12
    camera_angle = 0;
end

data = load(fp_data);
robot = importrobot(fp_urdf, 'DataFormat', 'col');

q_traj_fin = data.q_traj_fwd.';

if isfield(data, "obs_mat")
    obstacles = data.obs_mat.';
else
    obstacles = [];
end


data_scenario = load(fp_scenario);

if isfield(data_scenario, 'q_traj')
    q_sc = data_scenario.q_traj;
elseif isfield(data_scenario, 'q_traj_fwd')
    q_sc = data_scenario.q_traj_fwd.';
end

q0_sc = q_sc(1, :);
qf_sc = q_sc(end, :);

% Sample poses
num_rows = size(q_traj_fin, 1);
% Generate n_samples equidistant indices including the first and last row
indices = round(linspace(1, num_rows, n_samples));
% Sample the rows from q_traj_fin
q_traj_sampled = q_traj_fin(indices, :);


generate_iso_view_stages_ini_end_color(robot, colors, ...
    q_traj_sampled, obstacles.', figure_offset, view_point, ...
    axis_values, q0_sc, qf_sc, add_floor, screen_position, fp_img, camera_angle);

end