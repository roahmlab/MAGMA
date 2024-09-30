function multi_show_config(robot, joint_positions, xlim_val, ylim_val, zlim_val, obstacles, figure_width, ...
    figure_height, show_figure)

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


if show_figure
    fig = figure('Visible', 'on', 'Position', [100, 100, figure_width, figure_height]);    
else
    fig = figure('Visible', 'off', 'Position', [100, 100, figure_width, figure_height]);    
end

% fig = figure('Visible', 'on', 'Position', [100, 100, figure_width, figure_height]);   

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
    % hold on;
    h = show(robot, joint_positions);
    % delete(h.Children(1:80));
    % 
    if nargin > 6
        % Plot obstacles
        for ii = 1:size(obstacles, 2)
            draw_sphere(obstacles(1:3, ii).', obstacles(4, ii));
        end    
    end

    axis equal;
    view(views{k, 1});
    title(views{k, 2});
    

    xlim(xlim_val);
    ylim(ylim_val);
    zlim(zlim_val);
    % show(robot, joint_positions);


    % show(robot, joint_positions);
    % grid on;
    % 
    % hold off;    

end


end



































