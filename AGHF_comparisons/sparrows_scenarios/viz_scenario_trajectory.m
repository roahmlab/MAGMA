function viz_scenario_trajectory(robot, obstacles, q_start, q_goal, color_ini, color_end, q_traj, t_total, q_fitted_arr,fp_urdf,t_total,fp_video)
    
    q_start = q_traj(1,:).';
    q_goal = q_traj(end,:).';

    if nargin < 6
        %colors for visualizing initial and final position
        color_ini = [0, 0.5, 0.5];
        color_end = [1, 0.84, 0];
    elseif nargin < 5
        color_end = [1, 0.84, 0];
    end

    alpha = 0.5;
    alpha_box = 0.3;
    % visualize initial position
    figure;
    ini_handle = show(robot, q_start, "Visuals", "on", "Frames", "off");
    for i = 1:length(ini_handle.Children)
        try
            ini_handle.Children(i).FaceColor = color_ini;
            ini_handle.Children(i).FaceAlpha = alpha;
        catch
            here = 1;
        end
    end 

    hold on;

    % visualize final position
    end_handle = show(robot, q_goal, "Visuals", "on", "Frames", "off");
    for i = 1:length(end_handle.Children)
        try
            if norm( end_handle.Children(i).FaceColor - color_ini ) > 0
                end_handle.Children(i).FaceColor = color_end;
                end_handle.Children(i).FaceAlpha = alpha_ini_end;
            end
        catch
            here = 1;
        end
    end     
    hold on;
        

    % visualize obstacles
    if size(obstacles,2) == 4
        % Assume spherical obstacles    
        for i = 1:size(obstacles, 1)
            draw_sphere(obstacles(i, 1:3), obstacles(i, 4));
        end
    elseif size(obstacles,2) == 6
        
        for i = 1:size(obstacles, 1)
            % Create collisionBox object with size
            box = collisionBox(abs(obstacles(i, 4)),abs(obstacles(i, 5)),abs(obstacles(i, 6)));
            
            % Define the 3D pose of the box
            pose_box = eye(4, 4);
            pose_box(1:3, 4) = obstacles(i, 1:3);
            box.Pose = pose_box;
            
            % visualize box
            box = show(box);
            % test = show(box, 'FaceColor', 'red', 'EdgeColor', 'k', 'FaceAlpha', 0.3);
            hold on;
        end

        for i = 1:length(box.Children)
            try
                if norm( box.Children(i).FaceColor - color_ini ) > 0 && norm( box.Children(i).FaceColor - color_end ) > 0
                    box.Children(i).FaceColor = [1, 0, 0];
                    box.Children(i).FaceAlpha = alpha;
                end
            catch
                here = 1;
            end
        end 

    else
        error('Obstacle shape invalid, should either have 4 colums for spheres or 6 columns for cuboids')
    end

end