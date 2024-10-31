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
fp_fwd_mat = "../../../../AGHF_comparisons/digit_saved_pre_scenarios_and_scenarios/digit_single_step_tall.mat";

%% Specify Step Type

step_type = 'stair';
% step_type = 'step_over';

%% Load environment and robot
% Load the robot and trajectory
robot = importrobot(fp_urdf, "DataFormat", "col");

% Loop through the bodies and extract the joint names and positions, ignoring fixed joints
joint_names = {};
for i = 1:robot.NumBodies
    joint = robot.Bodies{i}.Joint;  % Access the joint of each body
    if ~strcmp(joint.Type, 'fixed')  % Check if the joint is not fixed
        % Remove underscores and capitalize each word in the joint name

        name_without_underscore = strrep(joint.Name, '_', ' ');  % Replace underscores with spaces
        name_capitalized = cellfun(@(x) [upper(x(1)), lower(x(2:end))], strsplit(name_without_underscore), 'UniformOutput', false);  % Capitalize each word
        formatted_name = strjoin(name_capitalized, ' ');  % Join the words back together
        joint_names{end+1,1} = formatted_name;  % Add the joint name
    end
end

data_fwd = load(fp_fwd_mat);
q_traj = data_fwd.q_traj_fwd;
qd_traj = data_fwd.solution_y(23:end,:);
u_traj = data_fwd.U_actual.';

if isequal(step_type, 'stair')
    q_traj = q_traj(:, 1 : 150);
    qd_traj = qd_traj(:, 1 : 150);
    u_traj = u_traj(:, 1 : 150);

    % stair obstacle
    pose_box = eye(4, 4);
    pose_box(1:3, 4) = [0.05; -0.24; 0.12];
    obstacle = collisionBox(0.3, 0.2, 0.2);
    obstacle.Pose = pose_box;
else
    % Step over obstacle
    pose_box = eye(4, 4);
    pose_box(1:3, 4) = [-0.13; -0.24; 0.12];
    obstacle = collisionBox(0.1, 0.2, 0.15);
    obstacle.Pose = pose_box;
end

% Define the floor vertices
x_floor = [-1, 0.75, 0.75, -1];
y_floor = [-0.5, -0.5, 0.5, 0.5];
z_floor = [0, 0, 0, 0];

% t_total = 2.0;
t_total = 6.0;

% Set up the video writer with AVI format
video_filename = 'AGHF_digit_torques_stair_6s.avi';
v = VideoWriter(video_filename, 'Uncompressed AVI');
frame_rate = size(q_traj, 2) / t_total;
v.FrameRate = frame_rate;
open(v);


% Set up the figure for high-resolution plotting
figure('Position', [0, 0, 2000, 2000], 'Visible', 'on'); % Set figure size to 4000 pixels
% [2614 -1439 1850 961]
t = linspace(0, t_total, size(q_traj,2));

% Create an index list for subplots, skipping the middle two columns
skip_indices = [3, 4, 9, 10, 15, 16, 21, 22, 27, 28, 33, 34];  % Middle columns

% Indices for the first 2 columns and last 2 columns (ignoring middle columns)
subplot_indices = [1:6:31, 2:6:27, 5:6:30, 6:6:36];  % Combine first two and last two columns
subplot_indices(22) = 36; % do this to get nice plot symmetry

for i = 1:size(q_traj, 2)
    fprintf("ii: %d \n", i);
    
    for jj = 1:size(q_traj, 1)
        subplot(6, 6, subplot_indices(jj))  % Use the adjusted index list
        plot(qd_traj(jj,1:i), u_traj(jj,1:i), 'b', 'LineWidth', 0.5);  % Plot incrementally
        hold on
        plot(qd_traj(jj,i), u_traj(jj,i), 'b-o', 'LineWidth', 2);  % Plot incrementally
        hold off
        title(joint_names{jj,1})
        xname = strcat('${\dot{q}}_{', num2str(jj),'}$');
        yname = strcat('$u_{', num2str(jj),'}$');

        % Adaptively set axis limits back to original
        qd_spread = max(qd_traj(jj,:)) - min(qd_traj(jj,:));
        u_spread = max(u_traj(jj,:)) - min(u_traj(jj,:));

        % if spread is too small plot with reasonably scaled axis [-0.1
        % 0.1]
        if qd_spread < 1e-1
            qd_spread = 2;
        end

        if u_spread < 1e-1
            u_spread = 2;
        end

        xlim([min(qd_traj(jj,:)) - 0.05*qd_spread, max(qd_traj(jj,:)) + 0.05*qd_spread]);
        ylim([min(u_traj(jj,:)) - 0.05*u_spread max(u_traj(jj,:)) + 0.05*u_spread]);

        % Set default axis limits
        % axis([-1 1 -270 270])

        xlabel(xname, 'Interpreter','latex')
        ylabel(yname, 'Interpreter','latex')
        grid on;
        drawnow;  % Update the figure
    end

    subplot(6, 6, skip_indices)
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

    % Set the view and zoom of the Digit plot
    % view([52.76, 19.39])
    % ax.CameraViewAngle = 6.4836;
    % ax.CameraPosition = [8.7101, -6.8588, 4.7055];
    % ax.CameraTarget = [-0.1594, -0.1164, 0.7845];

    view([66.28, 8])
    ax.CameraViewAngle = 4.7289;
    ax.CameraPosition = [10.7084   -4.4817    2.6649];
    ax.CameraTarget = [-0.0986   -0.0804    0.8379];

    % Adjust axes properties for better visual quality
    set(gca, 'LooseInset', max(get(gca,'TightInset'), 0.02)); % Minimize white space
    set(gcf, 'Color', 'white'); % Set background to white for a cleaner look
    % 
    % Clear the figure for the next frame
    hold off;
    
     % Delete the corner axes added by the robotics toolbox
    deleteFcnHandle = get(ax, 'DeleteFcn');
    if ~isempty(deleteFcnHandle)
        feval(deleteFcnHandle, ax);
    end

    % 
    % Capture the frame at high resolution
    frame = getframe(gcf);
    % frame = imresize(frame.cdata, [2000 2000]); % Resize the frame to 4000x4000
    writeVideo(v, frame);

end

% Close the video writer
close(v);






































