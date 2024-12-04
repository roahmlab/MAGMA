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

% Define Box obstacles
pose_box = eye(4, 4);
pose_box(1:3, 4) = [-0.13; -0.24; 0.12];
obstacles = collisionBox(0.1, 0.2, 0.15);
obstacles.Pose = pose_box;
% obstacles = data_fwd.obstacles.';

start = q_traj_fin(1,:);
goal = q_traj_fin(end,:);

final_traj_color = [0.1137, 0.6902, 0.1961];

init_traj_color = [0.3333, 0.4667, 0.9961];

initial_traj_instance_no = 4;
final_traj_instance_no = 20;

ini_instances_step_size = floor(length(q_traj_fin)/(initial_traj_instance_no-1));
ini_instances = 1:ini_instances_step_size:(length(q_traj_fin));

fin_instances_step_size = floor(length(q_traj_fin)/(final_traj_instance_no-1));
fin_instances = 1:fin_instances_step_size:(length(q_traj_fin));

% Check if the final element of the initial trajectory is included
if ini_instances(end) ~= length(q_traj_fin)
    ini_instances = [ini_instances, length(q_traj_fin)];
end

% Check if the final element of the final trajectory is included
if fin_instances(end) ~= length(q_traj_fin)
    fin_instances = [fin_instances, length(q_traj_fin)];
end


%% manually create illustrative initial curve

q_init_traj = q_traj_fin(ini_instances,:);
q_init_traj(2,7) = 0.9;
q_init_traj(3,7) = -1.4;
q_init_traj(2,14) = 0.6;
q_init_traj(3,14) = 1.2;
q_init_traj(3,12) = 0.3;

%% create final curve by sampling trajectory

q_fin_traj = q_traj_fin(fin_instances,:);

%% Plot initial trajectory bodies
view = "iso";
figure_batch_name = "Initial_traj_images_t";
screenposition = [ 20.7292, 0, 19.2708, 12.0104];
% screenposition = [20.7292, 0, 4, 2.4930];
figure;
figure_offset = -0.03;
generate_multi_image_traj(figure_batch_name, robot, init_traj_color, q_init_traj, final_traj_instance_no, obstacles, figure_offset, view, screenposition)


%% Plot final trajectory bodies
view = "iso";
figure_batch_name = "Final_traj_images";
screenposition = [ 20.7292, 0, 19.2708, 12.0104];
figure;
figure_offset = -0.03;
snapshot_no = 9;
generate_multi_image_traj(figure_batch_name, robot, final_traj_color, q_fin_traj, snapshot_no, obstacles, figure_offset, view, screenposition)



%% generate and plot the aghf curves all in one figure
number_of_curves = 5;
manual = 1; %flag to decide whether to autogenerate the curve or manually generate it
generateAGHFCurves(init_traj_color, final_traj_color, number_of_curves, manual)

aghf_line_plot = gcf;
line_fig_name = 'AGHF_line_deformation_final';
screenposition = [ 20.7292, 0, 12.0104, 12.0104];

export_aghf_figure(aghf_line_plot, screenposition, line_fig_name);

%% generate and plot aghf curves in separate figures
number_of_curves = 5;
manual = 1; %flag to decide whether to autogenerate the curve or manually generate it
screenposition = [ 20.7292, 0, 12.0104, 12.0104];
figure_batch_name = 'AGHF_line_deformation_final';
generateSeparateAGHFCurves(figure_batch_name, init_traj_color, final_traj_color, number_of_curves, manual, screenposition);

%% generate separate control extraction figures
screenposition = [ 20.7292, 0, 12.0104, 12.0104];
figure_batch_name = 'Control_extraction_u';
generateSeparateControlExtractionCurves(figure_batch_name, data_fwd.U_sol, screenposition)


%% generate single control extraction figure
screenposition = [ 20.7292, 0, 12.0104, 12.0104];
figure_batch_name = 'Control_extraction_u_single';
plot_idxes = [8:11,13,14,20:22];
generateControlExtractionCurves(figure_batch_name, data_fwd.U_sol, screenposition, plot_idxes)

%% generate digit leg RNEA figure

screenposition = [ 20.7292, 0, 19.2708, 12.0104];
generate_digit_RNEA_leg_figure(robot, q_traj_fin(1,:)', screenposition)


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

