addpath(genpath('../../gen_ic_obs_free/'))

function make_video(fp_urdf, fp_mat, fp_video, solver_method, show_floor, width_video, height_video, t_total, x_lim, y_lim, z_lim)
    robot = importrobot(fp_urdf, "DataFormat", "col");
    x_floor = [-1, 0.75, 0.75, -1];
    y_floor = [-0.5, -0.5, 0.5, 0.5];
    z_floor = [0, 0, 0, 0];
    
    if solver_method == "aghf"
        data = load(fp_mat);
        q_traj = data.q_traj_fwd;
        if isfield(data, "obs_mat")
            obstacles = data.obs_mat;
        else
            obstacles = [];
        end
    end

    % [n_obstacles, ~] = size(obstacles);

    figure('Position', [0, 0, width_vide, height_video], 'Visible', 'off');
    v = VideoWriter(fp_video, 'Motion JPEG AVI');

    frame_rate = size(q_traj, 2) / t_total;
    v.FrameRate = frame_rate;
    open(v);

    for ii = 1 : size(q_traj, 2)
        ax = show(robot, q_traj(:, ii), "Visuals", "on", "Frames", "off");
        hold on;
        grid off;
        axis off;
        
        if show_floor
            fill3(x_floor, y_floor, z_floor, [0.8 0.8 0.8], 'FaceAlpha', 0.5);
        end

        if obstacles
            [n_obstacles, ~] = size(obstacles);
            for jj = 1 : n_obstacles
                center_obs = obstacles(ii, 1 : 3);
                r_obs = obstacles(ii, 4);
                draw_sphere(center_obs, r_obs); 
            end
        end

        % Set the axis limits
        ax.XLim = x_lim;
        ax.YLim = y_lim;
        ax.ZLim = z_lim;

        % Adjust axes properties for better visual quality
        set(gca, 'LooseInset', max(get(gca,'TightInset'), 0.02)); % Minimize white space
        set(gcf, 'Color', 'white'); % Set background to white for a cleaner look

        % Capture the frame at high resolution
        frame = getframe(gcf);
        frame = imresize(frame.cdata, [width_video, height_video]); % Resize the frame

        hold off;

    end

    close(v);
end
