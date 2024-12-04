function generate_iso_view_stages(robot, colors, q, number_of_instances, ...
    obstacles, figure_offset, view_point, axis_values, qf_sc)
    
    % initial_pose_color = colors(1,:);
    % initial_pose_alpha = 0.8;
    % 
    % goal_pose_color = colors(end,:);
    % goal_pose_alpha = 0.8;
    % 
    % intermediate_pose_alpha = 0.5;
    % obstacle_sphere_alpha = 0.5;

    if nargin < 7
        view_point = "iso";
    end

    initial_pose_color = colors(3,:);
    initial_pose_alpha = 0.1;
    
    goal_pose_color = colors(3,:);
    goal_pose_alpha = 0.8;

    intermediate_pose_alpha = [0.3,0.4];
    obstacle_sphere_alpha = 0.5;

    h = show(robot, q(1, :)', 'Frames', 'off');
    % change the first configuration to green
    for i = 1:length(h.Children)
        try
            h.Children(i).FaceColor = initial_pose_color;
            h.Children(i).FaceAlpha = initial_pose_alpha;
        catch
            here = 1;
        end
    end
    
    hold on;
    
    h = show(robot, q(end, :)', 'Frames', 'off');
    % change the final configuration to purple
    for i = 1:length(h.Children)
        try
            if norm(h.Children(i).FaceColor - initial_pose_color) > 0
                h.Children(i).FaceColor = goal_pose_color;
                h.Children(i).FaceAlpha = goal_pose_alpha;
            end
        catch
            here = 1;
        end
    end
    
    check_array = round(linspace(1, size(q,1), number_of_instances + 2));
    check_array = check_array(2:end-1);
    
    for ii = check_array
        h = show(robot, q(ii, :)', 'Frames', 'off');
        % change the intermediate configuration's alpha
        for i = 1:length(h.Children)
            try
                if norm(h.Children(i).FaceColor - initial_pose_color) > 0 && ...
                   norm(h.Children(i).FaceColor - goal_pose_color) > 0
                    h.Children(i).FaceColor = colors(3,:);
                    h.Children(i).FaceAlpha = intermediate_pose_alpha(ii - 1);
                    % h.Children(i).FaceColor = colors(ii,:);
                    % h.Children(i).FaceAlpha = intermediate_pose_alpha;
                end
            catch
                here = 1;
            end
        end
    end
    
    axis(axis_values);

    % Plot obstacles
    for ii = 1:size(obstacles, 2)
        draw_sphere(obstacles(1:3, ii).', obstacles(4, ii));
    end

    % Create a patch object to act as the bottom ground plane
    hold on;
    ax = gca;
    x_lims = xlim(ax);
    y_lims = ylim(ax);
    z_lims = zlim(ax);

    % patch([x_lims(1) x_lims(2) x_lims(2) x_lims(1)], ...
    %   [y_lims(1)-0.6 y_lims(1)-0.6 y_lims(2) y_lims(2)], ...
    %   [z_lims(1) z_lims(1) z_lims(1) z_lims(1)], [0.7255 0.7059 0.6706], ...
    %   'FaceAlpha', 0.8);

    % %isometric view
    % view([46.91, 27.75])
    % ax.CameraViewAngle = 7.2023;

    
    if strcmp(view_point, "iso")
        % isometric view
        % view([176.91, 10.75])
        view([133.87, 23.15])
        ax.CameraViewAngle = 7.2023;
    elseif strcmp(view_point, "side")
        % side view
        view([-183.27, 3.27])
        ax.CameraViewAngle = 7.2023;
    elseif strcmp(view_point, "front")
        % front view
        view([89.29, 14.36])
        ax.CameraViewAngle = 5.8537;
    end

    set(ax, 'Color', [1, 1, 1]); % RGB triplet for light gray
    
    % shift axis position
    ax.Position(1) = ax.Position(1) + figure_offset;
    grid off;
    axis off;

    % Change the axis text color to white
    ax.XColor = [1, 1, 1]; 
    ax.YColor = [1, 1, 1];
    ax.ZColor = [1, 1, 1];
    
    % Change the axis labels color to white
    ax.XLabel.Color = [1, 1, 1]; 
    ax.YLabel.Color = [1, 1, 1];
    ax.ZLabel.Color = [1, 1, 1];

    % add padding to the figure
    % ax.Units = 'normalized';
    % ax.OuterPosition = [0.05, 0.05, 0.9, 0.9]; % Adjust these values to add padding

    % Delete the corner axes added by the robotics toolbox
    % deleteFcnHandle = get(h, 'DeleteFcn');
    % if ~isempty(deleteFcnHandle)
    %     feval(deleteFcnHandle, h);
    % end

end