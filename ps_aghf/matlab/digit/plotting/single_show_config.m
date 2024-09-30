function single_show_config(robot, joint_positions, xlim_val, ylim_val, zlim_val, obstacles, figure_width, ...
    figure_height, show_figure, view_val, title_str)

% expects robot in 'col' position

if nargin < 7
    figure_width = 1000;
end

if nargin < 8
    figure_height = 1000;
end

if nargin < 9
    show_figure = true;
end

if nargin < 10
    view_val = 3;
end

if nargin < 11
    title_str = '';
end


if show_figure
    fig = figure('Visible', 'on', 'Position', [100, 100, figure_width, figure_height]);    
else
    fig = figure('Visible', 'off', 'Position', [100, 100, figure_width, figure_height]);    
end

% black background
% set(fig, 'Color', 'k');


% fig = figure('Visible', 'on', 'Position', [100, 100, figure_width, figure_height]);   

% Views for the subplots
% views = {
%     [3], 'Isometric View';
%     [2], 'Top View';
%     [-1 0 0], 'Side View 1';
%     [0 -1 0], 'Side View 2';
% };

% h = show(robot, joint_positions);

if nargin > 6

    h = show(robot, joint_positions, 'Frames', 'on');
    % h = show(robot, joint_positions, 'Frames', 'off');
    
    hold on;
    % Plot obstacles
    for ii = 1:size(obstacles, 2)
        draw_sphere(obstacles(1:3, ii).', obstacles(4, ii));
    end

    % add floor
    % fill3([-1e3, 1e3, 1e3, -1e3], [-1e3, -1e3, 1e3, 1e3], [0, 0, 0, 0], [0.5, 0.5, 0.5]); % Gray color for the plane


    axis equal;
    view(view_val);
    title(title_str);
    

    xlim(xlim_val);
    ylim(ylim_val);
    zlim(zlim_val);
    % grid off;
    % axis off;
    
    % set(gca, 'Visible', 'off');
    

end



end



































