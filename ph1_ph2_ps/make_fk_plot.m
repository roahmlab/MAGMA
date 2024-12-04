function make_fk_plot(fk_traj, obstacles, title_str)
    % This function plots in R^2 the trajectory of a line define by fk_traj
    % and the obstacles defined by `obstacles`.
    % Args:
    % fk_traj: (2, n_times): each row corresponds to a position in time, the first row is initial time
    % obstacles: (n_obstacles, 4): each row corresponds to an obstacle, the first 3 entries are the (x, y, z) position and the last the obstacle radius which is a circunference
    
    % Create a new figure
    figure;
    hold on;

    % Plot the trajectory
    plot(fk_traj(1, :), fk_traj(2, :), 'b.', 'LineWidth', 2);

    % Plot obstacles
    for i = 1:size(obstacles, 1)
        x = obstacles(i, 1);
        y = obstacles(i, 2);
        r = obstacles(i, 4);
        
        % Create a circle for each obstacle
        th = 0:pi/50:2*pi;
        xunit = r * cos(th) + x;
        yunit = r * sin(th) + y;
        plot(xunit, yunit, 'r-');
    end

    % Set axis labels
    xlabel('X');
    ylabel('Y');

    % Set title
    title(title_str);

    % Add legend
    legend('Trajectory', 'Obstacles');

    % Set aspect ratio to equal for proper circle representation
    axis equal;

    % Turn off hold
    hold off;
end