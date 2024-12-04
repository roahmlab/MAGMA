% Similar to make_video but we generate a video for each specified view.
% The view in this context comprises [az, el], camera.ViewAngle

function make_video_mul_views(fp_urdf, fp_mat, show_floor, width_video,... 
    height_video, t_total, axis_values, view_data, colors, q0_sc,...
    qf_sc)

    % view_data is a cell array, each cell contains a struct array containing
    %  az, el, cam_angle, fp_video
    % colors: a row corresponds to [r, g, b, alpha]
    %   color(1, :) corresponds to initial pose
    %   color(2, :) corresponds to final pose
    %   color(3, :) corresponds to intermediate pose

    robot = importrobot(fp_urdf, "DataFormat", "col");

    n_views = length(view_data);

    % Extract colors
    ini_color = colors(1, 1 : 3);
    ini_alpha = colors(1, 4);

    end_color = colors(2, 1 : 3);
    end_alpha = colors(2, 4);

    int_color = colors(3, 1 : 3);
    int_alpha = colors(3, 4);

    data = load(fp_mat);
    if isfield(data, 'q_traj_fwd')
        q_traj = data.q_traj_fwd;
    elseif isfield(data, 'q_traj_fin')
        q_traj = data.q_traj_fin.';
    else
        warning("data field does not exist")
    end

    % get frame rate
    frame_rate = size(q_traj, 2) / t_total;

    % Extract obstacles data
    if isfield(data, "obs_mat")
        obstacles = data.obs_mat;
    elseif isfield(data, "obstacles")
        obstacles = data.obstacles;
    else
        obstacles = [];
    end

    if isnan(obstacles)
        obstacles = [];
    end

    figure('Position', [0, 0, width_video, height_video], 'Visible', 'off');
    % figure('Position', [0, 0, width_video, height_video], 'Visible', 'on');

    % v_writers = cell(n_views, 1);
    for jj = 2 : n_views
        fprintf("jj: %d \n", jj)
        v = VideoWriter(view_data(jj).fp_video, 'Uncompressed AVI');
        v.FrameRate = frame_rate;
        open(v);

        % setup the axis
        axis(axis_values);


        n_pts = size(q_traj, 2);
        for ii = 1 : n_pts
            fprintf("ii: %d \n", ii)

            % Show the initial configuration
            h = show(robot, q0_sc, 'Frames', 'off');
            for i = 1:length(h.Children)
                try
                    h.Children(i).FaceColor = ini_color;
                    h.Children(i).FaceAlpha = ini_alpha;
                catch
                    here = 1;
                end
            end

            hold on;

            % Show the final configuration
            h = show(robot, qf_sc, 'Frames', 'off');
            for i = 1:length(h.Children)
                try
                    if norm(h.Children(i).FaceColor - ini_color) > 0
                        h.Children(i).FaceColor = end_color;
                        h.Children(i).FaceAlpha = end_alpha;
                    end
                catch
                    here = 1;
                end
            end


            % we ignore the initial pose as not to mess up the colors
            h = show(robot, q_traj(:, ii), 'Frames', 'off');
            for i = 1:length(h.Children)
                try
                    if norm(h.Children(i).FaceColor - ini_color) > 0 && ...
                            norm(h.Children(i).FaceColor - end_color) > 0
                        h.Children(i).FaceColor = int_color;
                        h.Children(i).FaceAlpha = int_alpha;
                    end
                catch
                    here = 1;
                end
            end

            % Add the obstacles
            if ~isempty(obstacles)
                for i = 1:size(obstacles, 2)
                    draw_sphere(obstacles(1:3, i).', obstacles(4, i));
                end
            end

            % Add the floor
            ax = gca;
            if show_floor
                patch([x_lims(1) x_lims(2) x_lims(2) x_lims(1)], ...
                [y_lims(1)-0.6 y_lims(1)-0.6 y_lims(2) y_lims(2)], ...
                [z_lims(1) z_lims(1) z_lims(1) z_lims(1)], ...
                [0.7255 0.7059 0.6706], ...
                'FaceAlpha', 0.8);
            end

            % Misc. cleanup before storing frame
            set(gcf, 'Color', [1, 1, 1]);
            grid off;
            axis off;
            box off;

            deleteFcnHandle = get(h, 'DeleteFcn');
            if ~isempty(deleteFcnHandle)
                feval(deleteFcnHandle, h);
            end
            
            % view(view_point);
            % ax.CameraViewAngle = blah;

            % capture frame for each view
            view_val = view_data(jj);
            az = view_val.az;
            el = view_val.el;
            cam_angle = view_val.cam_angle;
            ax = gca;
            view(az, el);
            ax.CameraViewAngle = cam_angle;
            frame = getframe(gcf);
            % frame = imresize(frame.cdata, [width_video, height_video]); % Resize the frame
            writeVideo(v, frame);
                
            hold off; % not sure about this

        end

        close(v);
    end

end