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
% fp_fwd_mat = "../../../psaghf/test_scripts/digit/temp_storage/digit_single_step_tall.mat";
fp_fwd_mat = "../../../../AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios/scenario_step.mat";

%% Load environment and robot

% Load the robot and trajectory
robot = importrobot(fp_urdf, "DataFormat", "col");
data_fwd = load(fp_fwd_mat);
q_traj = data_fwd.q_traj.';
q_traj = q_traj(:, 1 : 150);

% Define the obstacle
pose_box = eye(4, 4);
pose_box(1:3, 4) = [-0.13; -0.24; 0.12];
obstacle = collisionBox(0.1, 0.2, 0.15);
obstacle.Pose = pose_box;

% define radius for spherical over-approximation of the obstacle
obs_radius = obstacle.X + 0.02;

% initialize the aghf constraint constants
c = 100;
kcons = 1E6;

% Define the dotted lines for the constraint plot
xmax_line = [0.8, 0.8;
             -10, 4000];
cons_line = [0, 3;
             0, 0];

% Define the floor vertices
x_floor = [-1, 0.75, 0.75, -1];
y_floor = [-0.5, -0.5, 0.5, 0.5];
z_floor = [0, 0, 0, 0];

t_total = 1.5;

% Set up the video writer with AVI format
video_filename = 'AGHF_contraint_penalty_digit.avi';
v = VideoWriter(video_filename, 'Uncompressed AVI');
frame_rate = size(q_traj, 2) / t_total;
v.FrameRate = frame_rate;
open(v);


% Set up the figure for high-resolution plotting
figure('Position', [0, 0, 2000, 2000], 'Visible', 'on'); % Set figure size to 4000 pixels
t = linspace(0, t_total, size(q_traj,2));

g=[];
aghf_cons=[];

for i = 1:size(q_traj, 2)
    fprintf("ii: %d \n", i);
    
    subplot(2, 2, [1 3])
    % Show the robot at the current time step
    ax = show(robot, q_traj(:, i), "Visuals", "on", "Frames", "off");

    % compute forward kinematics to the foot
    foot_pos = getTransform(robot,q_traj(:, i),'right_toe_roll','left_toe_roll');

    hold on;
    grid off;
    axis off;

    % Show the obstacle
    show(obstacle);

    % Add the gray floor
    fill3(x_floor, y_floor, z_floor, [0.7255 0.7059 0.6706], 'FaceAlpha', 0.5);

    % Set the axis limits
    ax.XLim = [-0.7, 0.6];
    ax.YLim = [-0.5, 0.5];
    ax.ZLim = [0, 1.7];

    % Adjust axes properties for better visual quality
    set(gca, 'LooseInset', max(get(gca,'TightInset'), 0.02)); % Minimize white space
    set(gcf, 'Color', 'white'); % Set background to white for a cleaner look
    % 
    % Clear the figure for the next frame
    hold off;

    % setup the constraint penalty plotting
    g = [g; -(norm(foot_pos(1:3, 4) - obstacle.Pose(1:3, 4)) - obs_radius)];
    S = 0.5 + 0.5*tanh(c*g(end));
    aghf_cons = [aghf_cons; kcons .* (g(end).^2) .* S];

    subplot(2, 2, 2)
    plot(cons_line(1,:), cons_line(2,:), 'k--', 'LineWidth', 2);
    hold on
    plot(t(1:i), -g(1:i), 'b', 'LineWidth', 2);  % Plot incrementally
    legend('$g(x) = 0$', '$g(x)$','Interpreter','latex')
    axis([0 t_total -0.1 0.25]);  % Set axis limits
    xlabel('$t (s)$', 'Interpreter','latex')
    ylabel('$g(x)$', 'Interpreter','latex')
    grid on;
    drawnow;  % Update the figure

    subplot(2, 2, 4)
    plot(t(1:i), aghf_cons(1:i), 'g', 'LineWidth', 2);  % Plot incrementally
    axis([0 t_total 0 4000]);  % Set axis limits
    xlabel('$t (s)$', 'Interpreter','latex')
    ylabel('AGHF Penalty')
    grid on;
    drawnow;  % Update the figure

    % Capture the frame at high resolution
    frame = getframe(gcf);
    % frame = imresize(frame.cdata, [2000 2000]); % Resize the frame to 4000x4000
    writeVideo(v, frame);

end

% Close the video writer
close(v);






































