% % hard coded for kinova
% function make_video_kinova(fp_mat, fp_urdf, fp_video, t_total, width_video, height_video)
% % Adapted from make_video_hq_stair_from_mat
% 
% data = load(fp_mat);
% obstacles = data.obstacles;
% q_traj = data.q_traj_fwd;
% model = create_model_from_urdf(fp_urdf);
% robot = importrobot(fp_urdf);
% 
% collision_spheres = cell(1, n_obstacles);
% for ii = 1 : n_obstacles
%     obs_center = obstacles(ii,  1 : 3).';
%     obs_radius = obstacles( ii, 4 ).';
%     obs_pose = eye(4);
%     obs_pose(1 : 3, 4) = obs_center;
%     collision_spheres{1, ii} = collisionSphere(obs_radius);
%     collision_spheres{1, ii}.Pose = obs_pose;
% end
% 
% figure('Position', [0, 0, width_video, height_video], 'Visible', 'off'); % Set figure size to 4000 pixels
% v = VideoWriter(fp_video, 'Motion JPEG AVI');
% 
% frame_rate = size(q_traj, 2) / t_total;
% v.FrameRate = frame_rate; % Set frame rate (adjust as needed)
% open(v);
% 
% for i = 1:size(q_traj, 2)
%     fprintf("ii: %d \n", i);
%     % Show the robot at the current time step
%     ax = show(robot, q_traj(:, i), "Visuals", "on", "Frames", "off");
%     hold on;
%     grid off;
%     axis off;
% 
%     for ii = 1 : n_obstacles
%         show(collision_spheres{1, ii})
%     end
% 
%     ax.XLim = [-1, 1];
%     ax.YLim = [-1, 1];
%     ax.ZLim = [-1, 1];
% 
%     set(gca, 'LooseInset', max(get(gca,'TightInset'), 0.02)); % Minimize white space
%     set(gcf, 'Color', 'white'); % Set background to white for a cleaner look
% 
%     % Capture the frame at high resolution
%     frame = getframe(gcf);
%     frame = imresize(frame.cdata, [width_video, height_video]); % Resize the frame    
% 
%     writeVideo(v, frame);
% 
%     % Clear the figure for the next frame
%     hold off;
% end
% 
% close(v);
% 
% end

function make_video_kinova(fp_mat, fp_urdf, fp_video, t_total, width_video, height_video)
    % Load data
    data = load(fp_mat);
    obstacles = data.obstacles;
    q_traj = data.q_traj_fwd;
    model = create_model_from_urdf(fp_urdf);
    robot = importrobot(fp_urdf, "DataFormat", "col");
    
    % Create collision spheres for obstacles
    n_obstacles = size(obstacles, 1);
    collision_spheres = cell(1, n_obstacles);
    for ii = 1 : n_obstacles
        obs_center = obstacles(ii,  1 : 3).';
        obs_radius = obstacles(ii, 4).';
        obs_pose = eye(4);
        obs_pose(1 : 3, 4) = obs_center;
        collision_spheres{ii} = collisionSphere(obs_radius);
        collision_spheres{ii}.Pose = obs_pose;
    end

    % Initialize figure and video writer
    figure('Position', [0, 0, width_video, height_video], 'Visible', 'off');
    v = VideoWriter(fp_video, 'Motion JPEG AVI');
    frame_rate = size(q_traj, 2) / t_total;
    v.FrameRate = frame_rate;
    open(v);
    
    % Render obstacles only once
    ax = axes;
    for ii = 1 : n_obstacles
        show(collision_spheres{ii}, 'Parent', ax);
        hold on;
    end
    
    grid off;
    axis off;
    ax.XLim = [-1.5, 1.5];
    ax.YLim = [-1.5, 1.5];
    ax.ZLim = [-1.5, 1.5];
    set(gca, 'LooseInset', max(get(gca, 'TightInset'), 0.02));
    set(gcf, 'Color', 'white');
    
    
    % Main loop to update only the robot
    for i = 1:size(q_traj, 2)
        fprintf("ii: %d \n", i);
        
       % Delete the previous robot visualization
        % if exist('robot_show', 'var')
        %     delete(robot_show);
        % end

        % Show the robot at the current configuration
        robot_show = show(robot, q_traj(:, i), 'Visuals', 'off', 'Frames', 'on', 'Parent', ax);

        % Capture the frame at high resolution
        frame = getframe(gcf);
        frame = imresize(frame.cdata, [width_video, height_video]);
        writeVideo(v, frame);
    end

    close(v);
end
