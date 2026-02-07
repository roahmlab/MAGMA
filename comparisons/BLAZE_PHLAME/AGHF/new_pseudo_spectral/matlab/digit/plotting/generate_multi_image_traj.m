function generate_multi_image_traj(figure_batch_name, robot, color, q, snapshot_no, obstacles, figure_offset, view_point, screenposition, axis_info, ground_type)

    %% inputs
    % traj_name -- name to use to create the folder to store all the images
    % of that trajectory
    % robot -- The robot you want to generate these for
    % color -- color
    % number_of_instances -- number of snapshots of the trajectory
    % 


    %% outputs
    % saves a series of images to a folder called traj_name
    %
    % initial_pose_color = colors(1,:);
    % initial_pose_alpha = 0.8;
    % 
    % goal_pose_color = colors(end,:);
    % goal_pose_alpha = 0.8;
    % 
    % intermediate_pose_alpha = 0.5;
    % obstacle_sphere_alpha = 0.5;

    %% Start generating images

    % check to see if traj_name folder exists and create it if it doesn't
    if ~exist(figure_batch_name, 'dir')
        mkdir(figure_batch_name);  % Create the folder if it doesn't exist
        disp(['Folder "', figure_batch_name, '" created.']);
    end
    cd(figure_batch_name)
    if nargin < 11
        ground_type = 'digit_step';
        axis_info = [-0.9 1.1 -1.3 0.6 0 inf];
    elseif nargin < 10
        ground_type = 'digit_step';
        axis_info = [-0.9 1.1 -1.3 0.6 0 inf];
    elseif nargin < 8
        ground_type = 'digit_step';
        view_point = "iso";
        axis_info = [-0.9 1.1 -1.3 0.6 0 inf];
    end

    

    % alpha value for the poses
    pose_alpha = 1;

    intermediate_pose_alpha = [0.3,0.4];
    obstacle_sphere_alpha = 0.5;

    %% Do interpolation if number of snapshots requested is higher than the number of entries in the trajectory

    if snapshot_no > size(q,1)
        x = linspace(0,1,size(q,1));
        xq = linspace(0,1,snapshot_no);

        % Define the grid for the original matrix
        [x_original, y_original] = meshgrid(1:size(q,2), 1:size(q,1));
        
        % Define the grid for the new finer matrix
        [x_finer, y_finer] = meshgrid(1:size(q,2), linspace(1, size(q,1), snapshot_no));
        
        % Perform 2D interpolation
        q_old = q;
        q = interp2(x_original, y_original, q, x_finer, y_finer, 'linear');
    end



    %% Loop through trajectories and generate images one by one
    % figure('Position', [0, 0, screenposition(3), screenposition(4)], 'Visible', 'off');
    % v = VideoWriter('./', 'Motion JPEG AVI');

    for jj = 1:size(q,1)
        h = show(robot, q(jj, :)', 'Frames', 'off');
        hold on;
        if ~isempty(color)
            % change the each configuration to color
            for i = 1:length(h.Children)
                try
                    h.Children(i).FaceColor = color;
                    h.Children(i).FaceAlpha = pose_alpha;
                catch
                    here = 1;
                end
            end
        end
        
        axis(axis_info);

        % Plot obstacles
        % If its a box show the box else plots the spheres
        if isa(obstacles, 'collisionBox')
            % Show the obstacle
            show(obstacles);
        else
            if strcmp(view_point, "iso_kinova_loop") && isempty(color)
                for ii = 1:size(obstacles, 2)
                    draw_sphere(obstacles(1:3, ii).', obstacles(4, ii), 0.8);
                end
            else
                for ii = 1:size(obstacles, 2)
                    draw_sphere(obstacles(1:3, ii).', obstacles(4, ii));
                end
            end

        end
    
        % Create a patch object to act as the bottom ground plane
        ax = gca;
        x_lims = xlim(ax); y_lims = ylim(ax); z_lims = zlim(ax);

        if strcmp(ground_type,'digit_step')
            patch([x_lims(1) x_lims(2) x_lims(2) x_lims(1)], ...
              [y_lims(1)-0.6 y_lims(1)-0.6 y_lims(2) y_lims(2)], ...
              [z_lims(1) z_lims(1) z_lims(1) z_lims(1)], [0.7255 0.7059 0.6706], 'FaceAlpha', 0.8);
        elseif strcmp(ground_type,'kinova_looptoloop')
            patch([x_lims(1) x_lims(2) x_lims(2) x_lims(1)], ...
              [y_lims(1) y_lims(1) y_lims(2) y_lims(2)], ...
              [z_lims(1) z_lims(1) z_lims(1) z_lims(1)], [0.4824, 0.5922, 0.7059], 'FaceAlpha', 0.9);
        end

        hold off

        % set the viewpoint 
        if strcmp(view_point, "iso")
            % isometric view
            view([133.87, 23.15])
            ax.CameraViewAngle = 7.8023;
        elseif strcmp(view_point, "iso_kinova_loop")
            % isometric view
            view([46, 25])
            ax.CameraViewAngle = 7.2141;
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
        
        %shift axis position
        % ax.Position(1) = ax.Position(1) + figure_offset;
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
    
        % Delete the corner axes added by the robotics toolbox
        deleteFcnHandle = get(h, 'DeleteFcn');
        if ~isempty(deleteFcnHandle)
            feval(deleteFcnHandle, h);
        end


        % export figure
        fprintf('Exporting Frame %d',jj)
        figure_plot = gcf;
        image_name = strcat(figure_batch_name, '_q(', num2str(jj),')');
        no_background = 1; % set the figure to have no background
        export_aghf_figure(figure_plot, screenposition, image_name, no_background)

    end

    cd ..
   
end