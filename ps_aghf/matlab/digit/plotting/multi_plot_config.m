% similar to plot_config only that we plot isometric, top view, side view
% 1, side view 2

function multi_plot_config(robot, mesh_flag, joint_positions, xlim_val, ylim_val, zlim_val, obstacles, add_labels, figure_width, ...
    figure_height, show_figure)

if nargin < 8
    add_labels = true;
end

if nargin < 9
    figure_width = 1000;
end

if nargin < 10
    figure_height = 1000;
end

if nargin < 11
    show_figure = true;
end


% update joint configurations
joint_config = homeConfiguration(robot);
for i = 1:numel(joint_positions)
    joint_config(i).JointPosition = joint_positions(i);
end

if show_figure
    fig = figure('Visible', 'on', 'Position', [100, 100, figure_width, figure_height]);    
else
    fig = figure('Visible', 'off', 'Position', [100, 100, figure_width, figure_height]);    
end

% Views for the subplots
views = {
    [3], 'Isometric View';
    [2], 'Top View';
    [-1 0 0], 'Side View 1';
    [0 -1 0], 'Side View 2';
};

% Plot in each subplot
for k = 1:4
    subplot(2, 2, k); % Position k in the 2x2 grid
    hold on;

    if nargin > 6
        % Plot obstacles
        for ii = 1:size(obstacles, 2)
            draw_sphere(obstacles(1:3, ii).', obstacles(4, ii));
        end    
    end

    axis equal;
    view(views{k, 1});
    title(views{k, 2});
    show(robot, joint_config, Visuals=mesh_flag);

    xlim(xlim_val);
    ylim(ylim_val);
    zlim(zlim_val);
    grid on;

    if add_labels
        frames = robot.Bodies;
        for i = 1:length(frames)
            % Get the transform of the current frame
            tform = getTransform(robot, joint_config, frames{i}.Name);
            % Get the position of the frame
            pos = tform2trvec(tform);
            % Display the name of the frame at its position
            text(pos(1), pos(2), pos(3), frames{i}.Name, 'FontSize', 8, 'Color', 'r', 'Interpreter', 'none');
        end
    end
    
    hold off;    

end

set(fig, 'Position', [100, 100, 500, 500]);

end


























