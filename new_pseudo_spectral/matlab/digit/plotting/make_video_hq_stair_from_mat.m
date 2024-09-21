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
fp_fwd_mat = "/home/cesarramos/repos/AGHF/new_pseudo_spectral/psaghf/test_scripts/digit/temp_storage/digit_step_stair_1.mat";

%% load stuff
% robot = importrobot(fp_urdf, "DataFormat", "col");
% data_fwd = load(fp_fwd_mat);
% q_traj = data_fwd.q_traj_fwd;
% q_traj = q_traj(:, 1:150);
% % obstacles = data_fwd.obstacles;
% 
% pose_box = eye(4, 4);
% pose_box(1:3, 4) = [0.05; -0.24; 0.12];
% stair = collisionBox(0.3, 0.2, 0.2);
% stair.Pose = pose_box;
% 
% 
% ax = show(robot, q_traj(:, end), "Visuals", "on", "Frames", "off");
% hold on;
% grid off;
% axis off;
% show(stair);
% 
% % Define the floor vertices
% x_floor = [-1, 0.75, 0.75, -1];
% y_floor = [-0.5, -0.5, 0.5, 0.5];
% z_floor = [0, 0, 0, 0];
% % 
% % % Add the gray floor
% fill3(x_floor, y_floor, z_floor, [0.8 0.8 0.8], 'FaceAlpha', 0.5);
% 
% 
% ax.XLim = [-0.7, 0.4];
% ax.YLim = [-0.5, 0.5];
% ax.ZLim = [0, 1.6];

%%

% Load the robot and trajectory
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

% Adjust axes properties for better visual quality
% set(gca, 'LooseInset', max(get(gca,'TightInset'), 0.02)); % Minimize white space
% set(gcf, 'Color', 'white'); % Set background to white for a cleaner look

% saveas(gcf, 'step_stair_ini.pdf')
% exportgraphics(gcf, "step_stair_end.pdf", "Resolution", 200, 'ContentType', 'vector');
% set(gcf, 'PaperPositionMode', 'auto');
% print(gcfsdfasdf, 'step_stair_end.pdf', '-dpdf', '-fillpag)


% saveas(gcf, 'step_stair_end.svg','svg')

figure_plot = gcf;
screenposition = [ 20.7292, 0, 19.2708, 12.0104];
image_name = "step_stair_ini.pdf"; 
no_background = false;
exportgraphics(gcf, "step_stair_ini.png", "Resolution", 500, 'ContentType', 'Image');

% export_aghf_figure(figure_plot, screenposition, image_name, no_background)


% set(figure_plot,'Units','inches'); 
% figure_plot.Color = [1,1,1];
% % screenposition = get(figure_plot,'Position'); %Measure the size of your figure in inches
% 
% % Set the PaperPositionMode to 'auto' to use the figure size for printing
% figure_plot.PaperPositionMode = 'auto';
% 
% % Adjust the PaperSize to match the figure size
% figure_plot.PaperSize = [figure_plot.Position(3) figure_plot.Position(4)] / figure_plot.ScreenPixelsPerInch;
% 
% set(figure_plot,...
%     'Position',screenposition,...
%     'PaperSize',screenposition(3:4)); %configure the print paper size to fit the figure size
% sppi = get(groot,"ScreenPixelsPerInch");
% 
% 
% print('step_stair_end.pdf', '-dpdf', '-r300', '-fillpage');
% 
% 
% % Clear the figure for the next frame
% hold off;


%% Make video

% Set up the figure for high-resolution plotting
figure('Position', [0, 0, 2000, 2000], 'Visible', 'off'); % Set figure size to 4000 pixels

% Set up the video writer with AVI format
video_filename = 'robot_over_step.avi';
v = VideoWriter(video_filename, 'Uncompressed AVI');
% v.FrameRate = 30; % Set frame rate (adjust as needed)
open(v);



for i = 1:size(q_traj, 2)
    fprintf("ii: %d \n", i);
    % Show the robot at the current time step
    ax = show(robot, q_traj(:, i), "Visuals", "on", "Frames", "off");
    hold on;
    grid off;
    axis off;

    % Show the obstacle
    show(stair);

    % Add the gray floor
    fill3(x_floor, y_floor, z_floor, [0.8 0.8 0.8], 'FaceAlpha', 0.5);

    % Set the axis limits
    ax.XLim = [-0.7, 0.6];
    ax.YLim = [-0.5, 0.5];
    ax.ZLim = [0, 1.7];

    % Adjust axes properties for better visual quality
    set(gca, 'LooseInset', max(get(gca,'TightInset'), 0.02)); % Minimize white space
    set(gcf, 'Color', 'white'); % Set background to white for a cleaner look

    % Capture the frame at high resolution
    frame = getframe(gcf);
    frame = imresize(frame.cdata, [2000 2000]); % Resize the frame to 4000x4000

    writeVideo(v, frame);

    % Clear the figure for the next frame
    hold off;
end

% Close the video writer
close(v);



%% helper functions
function export_aghf_figure(figure_plot, screenposition, image_name, no_background)

    if nargin < 4
        no_background = 0;
    end
    
    if no_background
        set(figure_plot, 'Color', 'none');  % Set figure background color to none
    
        axes = findall(figure_plot, 'type', 'axes');  % Find all axes in the figure
        
        % Loop through all axes and set their background color to 'none'
        for i = 1:length(axes)
            set(axes(i), 'Color', 'none');
        end
    end
    
    set(figure_plot,'Units','inches'); 
    figure_plot.Color = [1,1,1];
    % screenposition = get(figure_plot,'Position'); %Measure the size of your figure in inches
    
    % Set the PaperPositionMode to 'auto' to use the figure size for printing
    figure_plot.PaperPositionMode = 'auto';
    
    % Adjust the PaperSize to match the figure size
    figure_plot.PaperSize = [figure_plot.Position(3) figure_plot.Position(4)] / figure_plot.ScreenPixelsPerInch;
    
    set(figure_plot,...
        'Position',screenposition,...
        'PaperSize',screenposition(3:4)); %configure the print paper size to fit the figure size
    sppi = get(groot,"ScreenPixelsPerInch");
    
    % %shift axes of the figure on the right so exported figure PDF looks better
    % ax = gca;
    % ax.Position(1) = ax.Position(1)-0.1;
    
    % run this command to export to file
    % frame = getframe(figure_plot);
    % imwrite(frame.cdata, image_name)
    
    print(image_name,'-dpdf','-r300')
    
    % if no_background
    %     print(image_name,'-dpng','-r300')
    %     % Export the figure as a PNG with a transparent background
    %     % exportgraphics(gcf, 'my_figure.png', 'BackgroundColor', 'none');
    % else
    %     print(image_name,'-djpeg','-r300')
    % end


end


































