close all; clear; clc;

%% paths
addpath("../plotting/")
addpath(genpath('../../../../AGHF_pinnochio/'))
addpath(genpath('../../gen_ic_obs_free/'))

%% folders and files
folder_pre_scenarios = "../../../../AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios";
fp_urdf = '../../../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-fixed-meshes.urdf';
% fp_scenario = fullfile(folder_pre_scenarios, "scenario_1.mat");
fp_scenario = fullfile(folder_pre_scenarios, "digit_single_step_tall");

%% load robot and get frame names
robot = importrobot(fp_urdf);
robot.DataFormat = 'col'; % this will break the FK  code
model = create_model_from_urdf(fp_urdf);

%% get joint configurations
% fp_fwd_mat = "../../../psaghf/test_scripts/digit/temp_storage/single_step_obstacle_manual_tune.mat";
fp_fwd_mat = fp_scenario;
data_fwd = load(fp_fwd_mat);
q_traj_fin = data_fwd.q_traj_fwd.';
obstacles = data_fwd.obstacles.';

start = q_traj_fin(1,:);
goal = q_traj_fin(end,:);

final_traj_colors = [0.5725, 0.9686, 0.4863;
                    0.3529, 0.8980, 0.3255;
                    0.1137, 0.6902, 0.1961;
                    0.1098, 0.4667, 0.0353];

init_traj_colors = [0.1882, 0.8510, 1.0000;
          0.1176, 0.5569, 0.8510;
          0.3333, 0.4667, 0.9961;
          0.4118, 0.1882, 1.0000];

number_of_instances = 4;

% this is the initial trajectory
% q = linspace(0, 1, number_of_instances);
% q = start .* (1 - q)' + goal .* q';

instances_step_size = floor(length(q_traj_fin)/(number_of_instances-1));
instances = 1:instances_step_size:(length(q_traj_fin));
% Check if the final element is included
if instances(end) ~= length(q_traj_fin)
    instances = [instances, length(q_traj_fin)];
end

%manually change 3rd instance
% instances(3) = 105;
q_final_traj = q_traj_fin(instances,:);

%% manually create illustrative initial curve

q_init_traj = q_traj_fin(instances,:);
q_init_traj(2,7) = 0.9;
q_init_traj(3,7) = -1.4;
q_init_traj(2,14) = 0.6;
q_init_traj(3,14) = 1.2;
q_init_traj(3,12) = 0.3;

% q_init_traj = q_traj_fin(instances,:);
% q_init_traj(2,7) = -0.1;
% q_init_traj(3,7) = -0.6;
% q_init_traj(2,14) = 0.6;
% q_init_traj(3,14) = 1.2;
% q_init_traj(3,12) = 0.3;
% this is the collision-free trajectory by armour
% load('kinova_result_armour.mat');

%% Plot front view
view = "front";
figure;
subplot(1,2,1)
figure_offset = -0.03;
generate_iso_view_stages(robot, init_traj_colors, q_init_traj, ...
    number_of_instances, obstacles, figure_offset, view)
subplot(1,2,2)
% nexttile
figure_offset = 0.03;
generate_iso_view_stages(robot, final_traj_colors, q_final_traj, ...
    number_of_instances, obstacles, figure_offset, view)

figure_plot = gcf;
fig_name = 'AGHF_digit_highstep_front';
screenposition = [ 20.7292, 0, 19.2708, 12.0104];

% export_aghf_figure(figure_plot, screenposition, fig_name)

%% Plot isometric view
view = "iso";
figure;
subplot(1,2,1)
figure_offset = -0.03;
generate_iso_view_stages(robot, init_traj_colors, q_init_traj, number_of_instances, obstacles, figure_offset)
subplot(1,2,2)
% nexttile
figure_offset = 0.03;
generate_iso_view_stages(robot, final_traj_colors, q_final_traj, number_of_instances, obstacles, figure_offset)

figure_plot = gcf;
fig_name = 'AGHF_digit_highstep_iso';
screenposition = [ 20.7292, 0, 19.2708, 12.0104];

% export_aghf_figure(figure_plot, screenposition, fig_name)


%% generate and plot the aghf curves
number_of_curves = 5;
manual = 1; %flag to decide whether to autogenerate the curve or manually generate it
generateAGHFCurves(init_traj_colors(3,:), final_traj_colors(3,:), number_of_curves, manual)

aghf_line_plot = gcf;
line_fig_name = 'AGHF_line_deformation';
screenposition = [ 20.7292, 0, 12.0104, 12.0104];

export_aghf_figure(aghf_line_plot, screenposition, line_fig_name);

%% run this command to export to file
% exportgraphics(gcf,'summary-1.pdf','Resolution',1200);
% print(figure_plot, 'test5.png', '-dpng', '-r1000');
% exportgraphics(figure_plot,'Digit_front_fig.pdf','ContentType','image') % use print command and export a vector pdf document as the output

%% helper functions
function h = draw_sphere(center, radius, sphere_alpha) 
    theta = linspace(0, 2*pi, 100);
    phi = linspace(0, pi, 50);
    [theta, phi] = meshgrid(theta, phi);
    x = center(1) + radius * sin(phi) .* cos(theta);
    y = center(2) + radius * sin(phi) .* sin(theta);
    z = center(3) + radius * cos(phi);
    h = surf(x, y, z, 'EdgeColor', 'none', 'FaceColor', [1, 0, 0], 'FaceAlpha', sphere_alpha, 'EdgeAlpha', 0.01);
end