close all; clear; clc;

%% paths
addpath("../plotting/")
addpath(genpath('../../../../AGHF_pinnochio/'))
addpath(genpath('../../gen_ic_obs_free/'))

%% folders and files
folder_pre_scenarios = "./RSS_kinova_looptoloop_traj_data";
% fp_urdf = '../../../../AGHF_comparisons/urdfs/digit/digit-v3-modified-pinned-fixed-meshes.urdf';
fp_urdf = '../../../../ps_aghf/urdfs/kinova_waiter/Kinova_Grasp_w_Tray_Gripper.urdf';
fp_scenario = fullfile(folder_pre_scenarios, "RAPT_AGHF_Waiter_28.mat");
phase1_end_mat = fullfile(folder_pre_scenarios, "phase1_end_traj_handtuned.mat");

%% load robot and get frame names
robot = importrobot(fp_urdf);
robot.DataFormat = 'col'; % this will break the FK  code
model = create_model_from_urdf(fp_urdf);

%% get joint configurations
% fp_fwd_mat = "../../../psaghf/test_scripts/digit/temp_storage/single_step_obstacle_manual_tune.mat";
fp_fwd_mat = fp_scenario;
data_fwd = load(fp_fwd_mat);
phase1_end_data = load(phase1_end_mat);
q_traj_fin = data_fwd.q_fitted_arr.';
q_traj_ini = data_fwd.q_kinematic_init.';
q_traj_phase1_end = phase1_end_data.q_traj_phase1_end;
idxes_to_take = [1,4:19,23];
q_traj_phase1_end = q_traj_phase1_end(idxes_to_take,:);

%aligning initial position on base joint
q_traj_ini(:,1) = q_traj_ini(:,1) - 0.8;

% % Define Box obstacles
% pose_box = eye(4, 4);
% pose_box(1:3, 4) = [-0.13; -0.24; 0.12];
% obstacles = collisionBox(0.1, 0.2, 0.15);
% obstacles.Pose = pose_box;
% % obstacles = data_fwd.obstacles.';

% other color options:
% phase1_init_color = [0.8941, 0.3882, 0.1098]; %dark orange
% phase2_init_color = [0.8627, 0.7843, 0];
% phase2_init_color = [0.8471, 0.6588, 0.0078]; %dark yellow

obstacles = [0.2, -0.15, 0.8, 0.15];

start = q_traj_fin(1,:);
goal = q_traj_fin(end,:);

phase1_init_color = [0.7412, 0.2471, 0];
phase2_init_color = [0.7892, 0.7020, 0.0196];
phase2_fin_color = [0.1255, 0.8000, 0.0039]; % green

colors = [phase1_init_color; phase2_init_color; phase2_fin_color];

initial_traj_instance_no = 10;
final_traj_instance_no = 10;
phase1_end_instance_no = 10;

ini_instances_step_size = floor(length(q_traj_ini)/(initial_traj_instance_no-1));
ini_instances = 1:ini_instances_step_size:(length(q_traj_ini));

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

%% Temporary code for visualization

% q_traj_phase1_end = q_traj_ini(ini_instances,:);
phase1_end_instance_step_size = floor(length(q_traj_phase1_end)/(phase1_end_instance_no-1));
phase1_end_instances = 1:phase1_end_instance_step_size:(length(q_traj_phase1_end));

%% Visualize Phase1 end trajectory
% figure;
% for i = 1:length(phase1_end_instances)
%     idx = phase1_end_instances(i);
%     show(robot, q_traj_phase1_end(idx,:).', "Visuals", "on", "Frames", "off")
%     hold on
% end
% draw_sphere(obstacles(1, 1:3), obstacles(1, 4));

%% Visualize Phase1 intial trajectory
% figure;
% for i = 1:length(fin_instances)
%     idx = fin_instances(i);
%     show(robot, q_traj_ini(idx,:).', "Visuals", "on", "Frames", "off")
%     hold on
% end
% draw_sphere(obstacles(1, 1:3), obstacles(1, 4));
%% Setup trajectories for visualization and setup axis info etc

q_init_traj = q_traj_ini(ini_instances,:);
q_fin_traj = q_traj_fin(fin_instances,:);
q_traj_phase1_end;

axis_info = [-0.7 0.7 -0.7 0.7 0 inf];


%% Plot initial trajectory bodies
view = "iso_kinova_loop";
figure_batch_name = "RSS_loop_initial_traj_images";
screenposition = [27.7500, 11.8438, 17.8854, 9.4792];
% screenposition = [20.7292, 0, 4, 2.4930];
figure('Position', [0, 0, screenposition(3), screenposition(4)], 'Visible', 'off');
figure_offset = -0.03;
ground_type = 'kinova_looptoloop';
generate_multi_image_traj(figure_batch_name, robot, [], q_init_traj, initial_traj_instance_no, obstacles.', figure_offset, view, screenposition, axis_info, ground_type)
% generate_multi_image_traj(figure_batch_name, robot, init_traj_color, q_init_traj, final_traj_instance_no, obstacles, figure_offset, view, screenposition)

%% Plot phase1 end trajectory bodies
% view = "iso";
close all;
figure_batch_name = "RSS_loop_phase1_end_traj_images";
screenposition = [27.7500, 11.8438, 17.8854, 9.4792];
figure('Position', [0, 0, screenposition(3), screenposition(4)], 'Visible', 'off');
figure_offset = -0.03;
generate_multi_image_traj(figure_batch_name, robot, [], q_traj_phase1_end, phase1_end_instance_no, obstacles.', figure_offset, view, screenposition, axis_info, ground_type)

%% Plot final trajectory bodies
% view = "iso";
close all;
figure_batch_name = "RSS_loop_final_traj_images";
screenposition = [27.7500, 11.8438, 17.8854, 9.4792];
figure('Position', [0, 0, screenposition(3), screenposition(4)], 'Visible', 'off');
figure_offset = -0.03;
generate_multi_image_traj(figure_batch_name, robot, [], q_fin_traj, final_traj_instance_no, obstacles.', figure_offset, view, screenposition, axis_info, ground_type)
% generate_multi_image_traj(figure_batch_name, robot, final_traj_color, q_fin_traj, snapshot_no, obstacles, figure_offset, view, screenposition)


%% generate and plot aghf curves in separate figures
number_of_curves = 5;
mode = 'RSS_BLAZE'; %flag to decide which kinds of curve to generate. Set to auto to automatically generate some
% screenposition = [ 20.7292, 0, 12.0104, 12.0104];
screenposition = [30.4271 14.2188 12.0104 5.5729];
figure_batch_name = 'RSS_BLAZE_line_deformation1';
generateSeparateAGHFCurves(figure_batch_name, colors, number_of_curves, mode, screenposition);

%% run this command to export to file
% exportgraphics(gcf,'summary-1.pdf','Resolution',1200);
% print(figure_plot, 'test5.png', '-dpng', '-r1000');
% exportgraphics(figure_plot,'Digit_front_fig.pdf','ContentType','image') % use print command and export a vector pdf document as the output

