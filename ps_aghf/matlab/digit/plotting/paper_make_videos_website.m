% Make videos for the website
%%
close all; clear all; clc;

%%
addpath(genpath("../plotting/"))
addpath(genpath("../../plotting/"))
addpath(genpath('../../../../AGHF_pinnochio/'))
addpath(genpath('../../gen_ic_obs_free/'))
addpath(genpath('../../gen_ic_obs_free/'))

% Specify the directories in a cell array
% directories = {"../../../../ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_1_n_repeat=0/",
%                "../../../../ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_2_n_repeat=0/",
%                "../../../../ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_3_n_repeat=0/",
%                "../../../../ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_4_n_repeat=0/", 
%                "../../../../ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_5_n_repeat=0/",
%                "../../../../ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_6_n_repeat=0/",
%                "../../../../ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_7_n_repeat=0/",
%                "../../../../ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_8_n_repeat=0/", 
%                "../../../../ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_9_n_repeat=0/",
%                "../../../../ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_10_n_repeat=0/",
%                "../../../../ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_no_obstacles_scenario_=scenario_12_no_obs_n_repeat=0/",
%                "../../../../ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_no_obstacles_scenario_=scenario_22_no_obs_n_repeat=0/"
%                }; 

directories = {"../../../../ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_3_n_repeat=0/",
               "../../../../ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_9_n_repeat=0/",
               }; 

% Define the base name that all target files start with
filename_start = 'run_name';

% Loop through each directory in the cell array
for i = 1:numel(directories)
    tic

    fp_base_path_kino = directories{i};  % Get the current directory path

    % Search for a file that starts with filename_start and ends with .mat
    file_info = dir(fullfile(fp_base_path_kino, [filename_start, '*.mat'])); 

    if isempty(file_info)
        fprintf('No file found in %s starting with %s\n', fp_base_path_kino, filename_start);
        continue; % Skip to the next directory if no file is found
    end

    % Extract the full path of the found file (assuming one file per directory)
    fp_data_kino = fullfile(fp_base_path_kino, file_info(1).name);
    % fp_scenario_kino = "../../../../AGHF_comparisons/kinova_hard_obstacles/test_easy_1.mat";

    % fp_base_path_kino = "../../../../ps_aghf/timing_scripts/storage_single_param/paper_seq_digit_single_param_no_obstacles_scenario_=scenario_stretch_n_repeat=0/";
    % fp_data_kino = strcat(fp_base_path_kino,"run_name-p=8-s_max=0.01-k=1000000000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=7-t_solve=0.154-fn_urdf=kinova.urdf-c_cons=1.0-k_cons=1000000000.0-scenario_name=test_easy_1.-k_p=10.0-k_v=10.0.mat");
    % fp_scenario_kino = "../../../../AGHF_comparisons/kinova_hard_obstacles/test_easy_1.mat";

    % fp_base_path_kino = "../../../../ps_aghf/timing_scripts/storage_single_param/paper_seq_kinova_single_param_WITH_obstacles_scenario_=test_easy_2_n_repeat=0/";
    % fp_data_kino = strcat(fp_base_path_kino,"run_name-p=8-s_max=0.1-k=1000000000.0-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=7-t_solve=0.25-fn_urdf=kinova.urdf-c_cons=1.0-k_cons=1000000000.0-scenario_name=test_easy_1.mat");
    % % fp_scenario_kino = "../../../../AGHF_comparisons/kinova_hard_obstacles/test_easy_1.mat";


    fp_kino = "../../../../AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf";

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

    width_video = 2000;
    height_video = 2000;
    t_total = 2.0;

    % Extract robot name from 'fn_urdf=<robot_name>.urdf'
    robot_name = regexp(fp_data_kino, 'fn_urdf=([^.]+)\.urdf', 'tokens', 'once');
    if isempty(robot_name)
        robot_name = {'unknown_robot'}; % Fallback in case of no match
    end

    % Extract scenario name from 'scenario_name=<scenario_name>.'
    scenario_name = regexp(fp_data_kino, 'scenario_name=([^.]+)\.', 'tokens', 'once');
    if isempty(scenario_name)
        scenario_name = {'unknown_scenario'}; % Fallback in case of no match
    end

    % Combine robot name and scenario name into a new string
    video_base_name = strcat('website_videos/',robot_name{1}, '_', scenario_name{1});


    view_data = {};
    view_data(1).az = 98.0152;
    view_data(1).el = 50;
    view_data(1).cam_angle = 3.19;
    view_data(1).fp_video = strcat(video_base_name, "_1.avi");

    view_data(2).az = 140.49;
    view_data(2).el = 58;
    view_data(2).cam_angle = 3.19;
    view_data(2).fp_video = strcat(video_base_name, "_2.avi");

    view_data(3).az = 180;
    view_data(3).el = 45.2;
    view_data(3).cam_angle = 3.19;
    view_data(3).fp_video = strcat(video_base_name, "_3.avi");

    view_data(4).az = -112.9661;
    view_data(4).el = 46.6333;
    view_data(4).cam_angle = 3.19;
    view_data(4).fp_video = strcat(video_base_name, "_4.avi");

    view_data(5).az = -5.4747;
    view_data(5).el = 50.6111;
    view_data(5).cam_angle = 3.19;
    view_data(5).fp_video = strcat(video_base_name, "_5.avi");


    data_scenario = load(fp_data_kino);
    q_sc = data_scenario.q_traj_fwd;
    q0_sc = q_sc(:, 1);
    qf_sc = q_sc(:, end);

    %%
    make_video_mul_views(fp_kino, fp_data_kino, add_floor_kino, width_video,...
        height_video, t_total, axis_values_kino, view_data, colors_kino, q0_sc,...
        qf_sc)

    toc

end