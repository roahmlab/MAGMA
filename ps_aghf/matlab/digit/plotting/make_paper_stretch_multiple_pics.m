% Generate M differents figures correspond to the pose of digit 
% along the stretch trajectory.

close all; clear all; clc;

%%
addpath("../plotting/")
addpath(genpath('../../../../AGHF_pinnochio/'))
addpath(genpath('../../gen_ic_obs_free/'))

%%
fp_data_digit = "data_paper_figures/run_name-p=6-s_max=1.0-k=10000000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=22-t_solve=1.877-fn_urdf=digit-v3-modified-pinned-fixed-meshes.urdf-scenario_name=scenario_stretch.-k_p=100.0-k_v=100.0.mat";
fp_digit = "../../../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-fixed-meshes.urdf";
fp_scenario_digit = "../../../../AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios/scenario_stretch.mat";
axis_values_digit = [-1.3 0.9 -0.8 0.6 -0.15 inf];
screen_position = [ 20.7292, 0, 12.0104, 12.0104];
add_floor_digit = true;
n_samples_digit = 4;
view_point = [147, 28];
colors_digit = [
0.25, 0.88, 0.82, 0.2;
0.85, 0.65, 0.13, 0.2;
0.1137, 0.6902, 0.1961, 1.0;
    ];

lam_fp_img = @(ii) "digit_stretch/stretch_still_image_" + num2str(ii) ...
    + ".pdf";

cam_angle = 8.2114;

gem_mul_images(fp_data_digit, fp_digit, fp_scenario_digit, colors_digit, ...
    axis_values_digit, add_floor_digit, n_samples_digit, screen_position, ...
    view_point, lam_fp_img, cam_angle);

%% Helper

function gem_mul_images(fp_data, fp_urdf, fp_scenario, colors, ...
    axis_values, add_floor, n_samples, screen_position, view_position, ...
    lam_fp_img, cam_angle)

    data = load(fp_data);
    robot = importrobot(fp_urdf, 'DataFormat', 'col');
    
    q_traj_fin = data.q_traj_fwd.';
    
    if isfield(data, "obs_mat")
        obstacles = data.obs_mat.';
    else
        obstacles = [];
    end
    
    
    data_scenario = load(fp_scenario);
    q_sc = data_scenario.q_traj;
    q0_sc = q_sc(1, :);
    qf_sc = q_sc(end, :);
    
    % Sample poses
    num_rows = size(q_traj_fin, 1);
    % Generate n_samples equidistant indices including the first and last row
    indices = round(linspace(1, num_rows, n_samples));
    % Sample the rows from q_traj_fin
    q_traj_sampled = q_traj_fin(indices, :);

    for ii = 1 : length(indices)
        q_pose = q_traj_sampled(ii, :).';
        fp_img = lam_fp_img(ii);
        generate_single_view_ini_end_color(robot, colors, q_pose, ...
            obstacles, view_position, cam_angle, axis_values, q0_sc, qf_sc, ...
            add_floor, screen_position, fp_img);
    end


end