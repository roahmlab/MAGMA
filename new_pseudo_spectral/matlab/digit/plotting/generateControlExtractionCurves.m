function generateControlExtractionCurves(figure_batch_name, u_traj, screenposition, plot_idxes)
    % Generate a collection of spline curves with color transition
    % Inputs:
    %   color1 - RGB vector for the topmost curve [r, g, b]
    %   color2 - RGB vector for the bottommost curve [r, g, b]
    %   number_of_curves - Number of curves to generate

    if nargin < 4
        plot_idxes = 1:10;
    end

    %% If figure_batch_name folder doesn't exist create it

    % check to see if traj_name folder exists and create it if it doesn't
    if ~exist(figure_batch_name, 'dir')
        mkdir(figure_batch_name);  % Create the folder if it doesn't exist
        disp(['Folder "', figure_batch_name, '" created.']);
    end
    cd(figure_batch_name)

    %define linewidth
    linewidth = 2.5;

    t = linspace(0, 2, size(u_traj,1));
    
    % choose the subset of the control inputs
    u_traj_chosen = normalize(u_traj(:,plot_idxes));


    % set the color
    color = [0.5940 0.1840 0.5560];

    figure;


    % Plot each spline curve
    for i = 1:length(plot_idxes)

        plot(t,u_traj_chosen(:,i),'LineWidth', linewidth, 'Color', color);
        hold on
    end

    hold off
    % Remove tick labels and markers
    set(gca, 'XTick', [], 'YTick', []);
    set(gca, 'TickLength', [0 0]);
    
    % Keep the axis lines
    box on;

    % Set axis limits back to original
    u_spread = max(u_traj_chosen,[],"all") - min(u_traj_chosen,[],"all");
    xlim([0 2.1]);
    ylim([min(u_traj_chosen,[],"all") - 0.05*u_spread, max(u_traj_chosen,[],"all") + 0.05*u_spread]);
    
    xname = strcat('$t$');
    yname = strcat('$u(t)$');
    xlabel(xname,'Interpreter', 'latex', FontSize=20)
    ylabel(yname,'Interpreter', 'latex', FontSize=20)

    % Add arrows using annotation
    % Normalized figure coordinates (0 to 1)
    % Get the position of the axes in normalized figure coordinates
    ax_pos = get(gca, 'Position'); % [x_left, y_bottom, width, height]
    
    % Use these positions to add arrows
    % Arrow for X-axis (from left to right, at the bottom of the axes)
    annotation('arrow', [ax_pos(1), ax_pos(1) + ax_pos(3)], [ax_pos(2), ax_pos(2)], 'LineWidth', 2);
    
    % Arrow for Y-axis (from bottom to top, at the left of the axes)
    annotation('arrow', [ax_pos(1), ax_pos(1)], [ax_pos(2), ax_pos(2) + ax_pos(4)], 'LineWidth', 2);


    % export figure
    figure_plot = gcf;
    image_name = strcat(figure_batch_name, '_s(', num2str(i),')');
    no_background = 1; % set the figure to have no background
    export_aghf_figure(figure_plot, screenposition, image_name, no_background)

    cd ..
    
end