function generateSeparateAGHFCurves(figure_batch_name, color1, color2, number_of_curves, manual, screenposition)
    % Generate a collection of spline curves with color transition
    % Inputs:
    %   color1 - RGB vector for the topmost curve [r, g, b]
    %   color2 - RGB vector for the bottommost curve [r, g, b]
    %   number_of_curves - Number of curves to generate

    if nargin < 5
        manual = 0;
    end

    %% If figure_batch_name folder doesn't exist create it

    % check to see if traj_name folder exists and create it if it doesn't
    if ~exist(figure_batch_name, 'dir')
        mkdir(figure_batch_name);  % Create the folder if it doesn't exist
        disp(['Folder "', figure_batch_name, '" created.']);
    end
    cd(figure_batch_name)

    % Define start and end points
    startPoint = [0, 0];
    endPoint = [5, 0];

    % Generate X control points for the top and bottom curves
    controlPointsX = [0, 1, 2, 3, 4, 5];     
        
    % Define the number of control points
    num_points = length(controlPointsX);

    %define linewidth
    linewidth = 4;


    if manual
        % Generate control points for the top and bottom curves
        % controlPointsTopY = [0,0.18518855010680,0.604628725666580,0.604628725666580, 0.18518855010680 ,0];
        % controlPointsBottomY = [0,-0.225113497441627,-0.681198062985730,0.1,0,0];

        controlPointsBottomY = 1*[0,-0.108518855010680,-0.0804628725666580,-0.1804628725666580, -0.09518855010680 ,0];
        controlPointsTopY = 1*[0,0.625113497441627,0.381198062985730,0.4,0.1,0];
    else
        rng(2)
        
        % Generate control points for the top and bottom curves
        controlPointsX = linspace(startPoint(1), endPoint(1), num_points);
        controlPointsTopY = linspace(startPoint(2), endPoint(2), num_points) + 1.1 * rand(1, num_points);
        controlPointsBottomY = linspace(startPoint(2), endPoint(2), num_points) - 1.1 * rand(1, num_points);
    
        %force the first few y values to be the initial position and the
        %last few to be the final position
        num_const = 1;
        controlPointsTopY(1:num_const) = startPoint(2);
        controlPointsTopY(end-num_const:end) = endPoint(2);
        controlPointsBottomY(1:num_const) = startPoint(2);
        controlPointsBottomY(end-num_const:end) = endPoint(2);

    end

    % Interpolate colors between color1 and color2
    colors = [linspace(color1(1), color2(1), number_of_curves)', ...
              linspace(color1(2), color2(2), number_of_curves)', ...
              linspace(color1(3), color2(3), number_of_curves)'];

    figure; hold on;

    % Plot each spline curve
    for i = 1:number_of_curves
        t = linspace(0, 1, 100);

        t_ref = linspace(0,1,num_points);
        % Interpolate control points for the current curve
        controlPointsY = controlPointsTopY + (i - 1) / (number_of_curves - 1) * (controlPointsBottomY - controlPointsTopY);
        
        % Generate the spline curve
        splineX = spline(t_ref, [startPoint(1) controlPointsX endPoint(1)], t);
        splineY = spline(t_ref, [startPoint(2) controlPointsY endPoint(2)], t);

        % Plot the curve
        plot(splineX, splineY, 'LineWidth', linewidth, 'Color', colors(i, :));
        hold on
        % Plot large black circular markers at the start and end positions
        plot(startPoint(1), startPoint(2), 'ko', 'MarkerSize', 7, 'MarkerFaceColor', 'k');
        plot(endPoint(1), endPoint(2), 'ko', 'MarkerSize', 7, 'MarkerFaceColor', 'k');
        
        % Add LaTeX labels to the start and end points for only the initial
        % curve
        if i == 1
            text(startPoint(1) - 0.4, startPoint(2) - 0.08, '$X_i(0)$', 'FontSize', 25, 'FontWeight', 'bold', 'Color', 'k', 'Interpreter', 'latex');
            text(endPoint(1) - 0.05, endPoint(2) + 0.08, '$X_i(T)$', 'FontSize', 25, 'FontWeight', 'bold', 'Color', 'k', 'Interpreter', 'latex');
            % text(startPoint(1) - 0.4, startPoint(2) - 0.08, '$q_i(0)$', 'FontSize', 25, 'FontWeight', 'bold', 'Color', 'k', 'Interpreter', 'latex');
            % text(endPoint(1) - 0.05, endPoint(2) + 0.08, '$q_i(T)$', 'FontSize', 25, 'FontWeight', 'bold', 'Color', 'k', 'Interpreter', 'latex');
        end

        % Set axis limits and aspect ratio
        axis([-0.5 5.5 -0.5 1.5]);
        axis off
        hold off;

        % export figure
        figure_plot = gcf;
        image_name = strcat(figure_batch_name, '_s(', num2str(i),')');
        no_background = 1; % set the figure to have no background
        export_aghf_figure(figure_plot, screenposition, image_name, no_background)

    end
    
end