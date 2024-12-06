%%
clear all;
clc;
close all;

%% paths
addpath("../plotting/")
addpath(genpath('../../../../AGHF_pinnochio/'))
addpath(genpath('../../gen_ic_obs_free/'))

%% files
fp_urdf = '../../../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-fixed-meshes.urdf';
% fp_fwd_mat = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/test_scripts/digit/temp_storage/digit_single_step_tall.mat";
fp_fwd_mat = "../../../../ps_aghf/test_scripts/digit/temp_storage/digit_step_stair_1.mat";

%% Parameters
create_pdf = false;
t_total = 2.0;

%% Load the robot and trajectory

robot = importrobot(fp_urdf, "DataFormat", "col");
data_fwd = load(fp_fwd_mat);
q_traj = data_fwd.q_traj_fwd;
% q_traj = q_traj(:, 1 : 150);

%% Define the obstacle
pose_box = eye(4, 4);
pose_box(1:3, 4) = [0.05; -0.24; 0.12];
stair = collisionBox(0.3, 0.2, 0.2);
stair.Pose = pose_box;

% Define the floor vertices
x_floor = [-1, 0.75, 0.75, -1];
y_floor = [-0.5, -0.5, 0.5, 0.5];
z_floor = [0, 0, 0, 0];

%% Create pdf image of the step in the beginning and in the end

if create_pdf
    % Set up the figure for high-resolution plotting
    fig = figure('Position', [0, 0, 2000, 2000], 'Visible', 'off'); % Set figure size to 4000 pixels
    ax = show(robot, q_traj(:, 1), "Visuals", "on", "Frames", "off");
    hold on;
    grid off;
    axis off;
    
    % Show the obstacle
    show(stair);
    
    % Add the gray floor
    fill3(x_floor, y_floor, z_floor, [0.8 0.8 0.8]);
    
    % Set the axis limits
    ax.XLim = [-0.7, 0.6];
    ax.YLim = [-0.5, 0.5];
    ax.ZLim = [0, 1.7];
    
    figure_plot = gcf;
    screenposition = [ 20.7292, 0, 19.2708, 12.0104];
    image_name = "step_stair_ini.pdf"; 
    no_background = false;
    exportgraphics(gcf, "step_stair_ini.png", "Resolution", 500, 'ContentType', 'Image');
end

%% Make video
sc_digit = {[-1.3, 1.3], [-1, 1.1], [-0.3, 2.4]};
show_floor = true;
x_lim = sc_digit{1};
y_lim = sc_digit{2};
z_lim = sc_digit{3};

az_el = [135, 8];
width_video = 2000;
height_video = 2000;
solver_method = "aghf";
visual_obstacle = stair;

fp_video = fullfile( "data_paper_figures/", solver_method + "_" + "digit_stretch");

make_video_website(fp_urdf, fp_fwd_mat, fp_video, solver_method, show_floor, ...
    width_video, height_video, t_total, x_lim, y_lim, z_lim, az_el, visual_obstacle);















