clear all;
clc;
close all;

addpath(genpath('../gen_ic_obs_free/'))

% scenarios
% digit_all
% kinova: 65, 48, 22, 12

%% files
fp_aghf = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/timing_scripts/storage_aghf";
fp_croco = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/timing_scripts/storage_croco";
fp_alig = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/timing_scripts/storage_alig";


aghf_folders = [
    % "paper_seq_N=22_scenario_n=scenario_2_n_repeat=0",
    % "paper_seq_N=22_scenario_n=scenario_4_n_repeat=0",
    % "paper_seq_N=22_scenario_n=scenario_6_n_repeat=0",
    % "paper_seq_N=22_scenario_n=scenario_8_n_repeat=0",
    % "paper_seq_N=22_scenario_n=scenario_step_n_repeat=0",
    % "paper_seq_N=7_scenario_n=scenario_12_no_obs_n_repeat=0",
    % "paper_seq_N=7_scenario_n=scenario_12_n_repeat=0",
    % "paper_seq_N=7_scenario_n=scenario_22_no_obs_n_repeat=0",
    "paper_seq_N=7_scenario_n=scenario_22_n_repeat=0",
    % "paper_seq_N=7_scenario_n=scenario_48_no_obs_n_repeat=0",
    % "paper_seq_N=7_scenario_n=scenario_48_n_repeat=0",
    % "paper_seq_N=7_scenario_n=scenario_65_no_obs_n_repeat=0",
    % "paper_seq_N=7_scenario_n=scenario_65_n_repeat=0",
];

croco_folders = [
    % "paper_croco_seq_N=22_scenario_n=scenario_2_n_repeat=0",
    % "paper_croco_seq_N=22_scenario_n=scenario_step_n_repeat=0",
    % "paper_croco_seq_N=7_scenario_n=scenario_12_no_obs_n_repeat=0",
    % "paper_croco_seq_N=7_scenario_n=scenario_12_n_repeat=0",
    % "paper_croco_seq_N=7_scenario_n=scenario_22_no_obs_n_repeat=0",
    "paper_croco_seq_N=7_scenario_n=scenario_22_n_repeat=0",
    % "paper_croco_seq_N=7_scenario_n=scenario_48_no_obs_n_repeat=0",
    % "paper_croco_seq_N=7_scenario_n=scenario_48_n_repeat=0",
    % "paper_croco_seq_N=7_scenario_n=scenario_65_no_obs_n_repeat=0",
    % "paper_croco_seq_N=7_scenario_n=scenario_65_n_repeat=0",
];

alig_folders = [
    % "paper_aligator_seq_N=7_scenario_n=scenario_12_n_repeat=0",
    "paper_aligator_seq_N=7_scenario_n=scenario_22_n_repeat=0",
    % "paper_aligator_seq_N=7_scenario_n=scenario_65_n_repeat=0",
];

fp_kinova = "/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/kinova-gen3/kinova.urdf";
fp_digit = "/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-fixed-meshes.urdf";



%% Find the correct dimensions for the video


% scenario 12
sc_12 = {[-0.5, 1], [-0.8, 0.8], [0, 1.2]};
sc_22 = {[-0.5, 1], [-0.8, 0.8], [0, 1.4]};
sc_48 = {[-0.8, 1], [-0.8, 0.8], [0, 1.4]};
sc_65 = {[-0.8, 1], [-0.8, 0.8], [-0.1, 1.4]};

% sc_digit = {[-0.7, 0.8], [-0.7, 0.8], [-0.1, 1.8]};
sc_digit = {[-1, 1.1], [-1, 1.1], [-0.3, 2.4]};
kino_sc_to_limits = containers.Map({12, 22, 48, 65}, {sc_12, sc_22, sc_48, sc_65});

az_el_kino = [135, 22];
az_el_digit = [135, 8];

% fp_mat = get_fp_mat(fp_alig, alig_folders(1));
% data = load(fp_mat);
% robot = importrobot(fp_kinova, "DataFormat", "col");
% q_robot = data.q_traj_fwd(:, 1);
% if isfield(data, "obs_mat")
%     obstacles = data.obs_mat;
% elseif isfield(data, "obstacles")
%     obstacles = data.obstacles;
% else
%     obstacles = [];
% end
% show_floor = true;
% create_figure = true;
% width_video = 1000;
% height_video = 1000;
% axis_mode = "on";
% x_lim = sc_12{1};
% y_lim = sc_22{2};
% z_lim = sc_65{3};
% 
% az_el = az_el_kino;
% % az_el = [22, 135];
% 
% close all;
% show_scene(robot, data.q_traj_fwd(:, 1), obstacles, show_floor, create_figure, ...
%     width_video, height_video, axis_mode, x_lim, y_lim, z_lim, az_el);
% show_scene(robot, data.q_traj_fwd(:, 50), obstacles, show_floor, create_figure, ...
%     width_video, height_video, axis_mode, x_lim, y_lim, z_lim, az_el);
% show_scene(robot, data.q_traj_fwd(:, 150), obstacles, show_floor, create_figure, ...
%     width_video, height_video, axis_mode, x_lim, y_lim, z_lim, az_el);
% show_scene(robot, data.q_traj_fwd(:, end), obstacles, show_floor, create_figure, ...
%     width_video, height_video, axis_mode, x_lim, y_lim, z_lim, az_el);

%%
% fp_mat = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/timing_scripts/storage_aghf/paper_seq_N=7_scenario_n=scenario_65_n_repeat=1/run_name-p=9-s_max=0.0001-k=1000000-abs_tol=0.0001-rel_tol=0.0001-method_name=cvode-N=7-t_solve=0.136-fn_urdf=kinova.urdf-c_cons=50.0-k_cons=10000000000.0-scenario_name=scenario_65.-k_p=10.0-k_v=10.0.mat";
% % fp_video = pwd + "/test.avi";
% fp_video = "test.avi";
% 
% solver_method = "aghf";
% 
% show_floor = false;
% width_video = 2000;
% height_video = 2000;
% t_total = 2.0;
% x_lim = [-0.6, 0.8];
% y_lim = [-0.6, 0.6];
% z_lim = [0, 1.2];
% % data = load(fp_mat);
% make_video(fp_kinova, fp_mat, fp_video, solver_method, show_floor, width_video, height_video, t_total, x_lim, y_lim, z_lim, az_el);

%% Generate all videos
width_video = 2000;
height_video =2000;
t_total = 2.0;
process_list_of_folders(fp_aghf, aghf_folders, fp_kinova, az_el_kino, ...
    fp_digit, az_el_digit, kino_sc_to_limits, sc_digit, "aghf", width_video, ...
    height_video, t_total);

%%
process_list_of_folders(fp_croco, croco_folders, fp_kinova, az_el_kino, ...
    fp_digit, az_el_digit, kino_sc_to_limits, sc_digit, "croco", width_video, ...
    height_video, t_total);

process_list_of_folders(fp_alig, alig_folders, fp_kinova, az_el_kino, ...
    fp_digit, az_el_digit, kino_sc_to_limits, sc_digit, "alig", width_video, ...
    height_video, t_total)

%% helper functions

function process_list_of_folders(fp_folder, list_folders, fp_kinova, az_el_kino, ...
    fp_digit, az_el_digit, kino_sc_to_limits, sc_digit, solver_method, ...
    width_video, height_video, t_total)


    for ii = 1 : length(list_folders)
        curr_folder = list_folders(ii);

        [fn_mat, fp_mat ]= get_fn_fp_mat(fp_folder, curr_folder);
        N = get_N_from_string(fn_mat);
        scenario_value = get_scenario_value_from_string(curr_folder);
    
        if N == 7
            fp_urdf = fp_kinova;
            show_floor = false;
            az_el = az_el_kino;
            [x_lim, y_lim, z_lim ]= extract_lim_from_cell(kino_sc_to_limits(scenario_value));        
        elseif N == 22
            fp_urdf = fp_digit;
            show_floor = true;
            az_el = az_el_digit;
            [x_lim, y_lim, z_lim ]= extract_lim_from_cell(sc_digit);
        end
        
        fp_video = fullfile( "final_storage_w_alpha/", solver_method + "_" + curr_folder);
        make_video_website(fp_urdf, fp_mat, fp_video, solver_method, show_floor, width_video, height_video, t_total, x_lim, y_lim, z_lim, az_el);
    end

end

function [fn_mat, fp_mat ] = get_fn_fp_mat(fp_data, folder)

    fp_folder = fullfile(fp_data, folder);
    files = dir(fp_folder);
    
    fn_mat = "nan";
    for jj = 1 : length(files)

        fn = files(jj).name;
        if contains(fn, "k_p")
            fn_mat = fn;
        end
    end

    fp_mat = fullfile(fp_folder, fn_mat);
        
end

function N = get_N_from_string(input_string)
    N = regexp(input_string, 'N=(\d+)', 'tokens');
    if isempty(N)
        if contains(input_string, "digit_pinned")
            N = 22;
        else 
            N = 7;
        end
    else
    
        % Convert the result from cell to a numeric value
        N = str2double(N{1}{1});
    end
end

function scenario_value = get_scenario_value_from_string(input_string)
    % Extract the scenario number
    scenario_value = regexp(input_string, 'scenario_n=scenario_(\d+)', 'tokens');
    if isempty(scenario_value)
        scenario_value = "step";
    else
    % Convert the result from cell to a numeric value
        scenario_value = str2double(scenario_value{1}{1});
    end
end

function [x_lim, y_lim, z_lim ]= extract_lim_from_cell(cell_array)
    x_lim = cell_array{1};
    y_lim = cell_array{2};
    z_lim = cell_array{3};
end