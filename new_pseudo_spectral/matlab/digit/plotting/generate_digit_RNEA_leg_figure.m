function generate_digit_RNEA_leg_figure(robot, q, screenposition)

    % q = homeConfiguration(robot);
    q(14) = 0.6;
    q(15) = -1.2;
    q(16) = 0.6;
    % figure; show(robot,q)

    figure_batch_name = 'Digit_RNEA_sidefig';
    % check to see if traj_name folder exists and create it if it doesn't
    if ~exist(figure_batch_name, 'dir')
        mkdir(figure_batch_name);  % Create the folder if it doesn't exist
        disp(['Folder "', figure_batch_name, '" created.']);
    end
    cd(figure_batch_name)

    % define bodies to visualize
    bodies_to_vis = {'right_hip_yaw', 'right_hip_pitch', 'right_knee', 'right_shin', 'right_tarsus', 'right_toe_pitch', 'right_toe_roll'};
    
    % loop through the bodies and turn off meshes for everything other than
    % the bodies in bodies_to_vis
    for i = 1:robot.NumBodies
        if ~contains(bodies_to_vis, robot.BodyNames{1,i})
            % robot.Bodies{1, i}.Visuals = [];
            clearVisual(robot.Bodies{1, i});
        end
    end

    clearVisual(robot.Base);

    figure; 
    h = show(robot,q,'Frames','off');
    view([-174.8, -4.49])
    ax = gca;
    ax.CameraViewAngle = 1.336237493775313;
    ax.CameraPosition = [-3.23, 34.4, -1.19];
    ax.CameraTarget = [-0.025, -0.002,0.809];
    
    figure_plot = gcf;
    image_name = 'Digit_leg_solid';
    no_background = 1; % set the figure to have no background
    export_aghf_figure(figure_plot, screenposition, image_name, no_background)
    
    % export a more transparent version of the figure
    pose_alpha = 0.3;
    transparent_image_name = 'Digit_leg_transparent';
     % change the transparency of the configs
    for i = 1:length(h.Children)
        try
            h.Children(i).FaceAlpha = pose_alpha;
        catch
            here = 1;
        end
    end

    export_aghf_figure(figure_plot, screenposition, transparent_image_name, no_background)
    
    cd ..
end