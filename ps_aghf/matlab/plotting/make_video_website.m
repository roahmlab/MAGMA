% 
function make_video_website(fp_urdf, fp_mat, fp_video, solver_method, show_floor,...
    width_video, height_video, t_total, x_lim, y_lim, z_lim, az_el, visual_obstacle)

    if nargin < 13
        visual_obstacle = [];
    end


    robot = importrobot(fp_urdf, "DataFormat", "col");
    robot_ini = importrobot(fp_urdf, "DataFormat", "col");
    robot_end = importrobot(fp_urdf, "DataFormat", "col");
    alpha_ini_end = 0.2;
    
    color_ini = [0, 0.5, 0.5];
    color_end = [1, 0.84, 0];

    data = load(fp_mat);
    q_traj = data.q_traj_fwd;

    if ~isempty(visual_obstacle)
        obstacles = visual_obstacle;
    elseif isfield(data, "obs_mat")
        obstacles = data.obs_mat;
    elseif isfield(data, "obstacles")
        obstacles = data.obstacles;
    else
        obstacles = [];
    end
    
    % if it's not a collision box make sure obstacles aren't nan
    if ~isa(obstacles, 'collisionBox')
        if isnan(obstacles)
            obstacles = [];
        end
    end
    % [n_obstacles, ~] = size(obstacles);


    figure('Position', [0, 0, width_video, height_video], 'Visible', 'off');
    v = VideoWriter(fp_video, 'Motion JPEG AVI');

    frame_rate = size(q_traj, 2) / t_total;
    v.FrameRate = frame_rate;
    open(v);

    q_initial = q_traj(:, 1);
    q_final = q_traj(:, end);


    for ii = 1 : size(q_traj, 2)
        fprintf("ii: %d \n", ii);


        % show the initial pose
        ini_handle = show(robot_ini, q_initial, "Visuals", "on", "Frames", "off");
        

        for i = 1:length(ini_handle.Children)
            try
                ini_handle.Children(i).FaceColor = color_ini;
                ini_handle.Children(i).FaceAlpha = alpha_ini_end;
            catch
                here = 1;
            end
        end        
        hold on;

        % show the final pose
        end_handle = show(robot_end, q_final, "Visuals", "on", "Frames", "off");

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

        show_scene(robot, q_traj(:, ii), obstacles, show_floor, false, width_video, height_video, "off", x_lim, y_lim, z_lim, az_el);

         
        % change_color(rob_ini, [0, 0.5, 0.5])
        % change_color(rob_end, [1, 0.84, 0])        


        %  the color of the initial and final pose
        % change_color(rob_ini, [0, 0.5, 0.5])
        % change_color(rob_end, [1, 0.84, 0])


        % Adjust axes properties for better visual quality
        set(gca, 'LooseInset', max(get(gca,'TightInset'), 0.02)); % Minimize white space
        set(gcf, 'Color', 'white'); % Set background to white for a cleaner look

        % Capture the frame at high resolution
        frame = getframe(gcf);
        frame = imresize(frame.cdata, [width_video, height_video]); % Resize the frame
        writeVideo(v, frame);

        hold off;

    end

    close(v);
end

