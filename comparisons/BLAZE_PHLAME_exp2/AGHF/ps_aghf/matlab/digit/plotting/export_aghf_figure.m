function export_aghf_figure(figure_plot, screenposition, image_name, no_background)

    if nargin < 4
        no_background = 0;
    end
    
    if no_background
        set(figure_plot, 'Color', 'none');  % Set figure background color to none
    
        axes = findall(figure_plot, 'type', 'axes');  % Find all axes in the figure
        
        % Loop through all axes and set their background color to 'none'
        for i = 1:length(axes)
            set(axes(i), 'Color', 'none');
        end
    end
    
    set(figure_plot, 'Units', 'inches', 'Position', screenposition);
    figure_plot.Color = [1,1,1];

    % Set consistent PaperSize and PaperPosition
    figure_plot.PaperUnits = 'inches';
    figure_plot.PaperPosition = [0, 0, screenposition(3), screenposition(4)];
    figure_plot.PaperSize = screenposition(3:4);

    % Minimize white space for exportgraphics (if needed, comment if excess cropping occurs)
    % set(gca, 'LooseInset', max(get(gca,'TightInset'), 0.12));

    % Export the figure
    exportgraphics(figure_plot, image_name);
    
    % if no_background
    %     print(image_name,'-dpng','-r300')
    %     % Export the figure as a PNG with a transparent background
    %     % exportgraphics(gcf, 'my_figure.png', 'BackgroundColor', 'none');
    % else
    %     print(image_name,'-djpeg','-r300')
    % end


end


%% %%%%%%%%%%%%%%% OLD FUNCTION
% function export_aghf_figure(figure_plot, screenposition, image_name, no_background)
% 
%     if nargin < 4
%         no_background = 0;
%     end
% 
%     if no_background
%         set(figure_plot, 'Color', 'none');  % Set figure background color to none
% 
%         axes = findall(figure_plot, 'type', 'axes');  % Find all axes in the figure
% 
%         % Loop through all axes and set their background color to 'none'
%         for i = 1:length(axes)
%             set(axes(i), 'Color', 'none');
%         end
%     end
% 
%     set(figure_plot,'Units','inches'); 
%     figure_plot.Color = [1,1,1];
%     % screenposition = get(figure_plot,'Position'); %Measure the size of your figure in inches
% 
%     % Set the PaperPositionMode to 'auto' to use the figure size for printing
%     figure_plot.PaperPositionMode = 'auto';
% 
%     % Adjust the PaperSize to match the figure size
%     figure_plot.PaperSize = [figure_plot.Position(3) figure_plot.Position(4)] / figure_plot.ScreenPixelsPerInch;
% 
%     set(figure_plot,...
%         'Position',screenposition,...
%         'PaperSize',screenposition(3:4)); %configure the print paper size to fit the figure size
%     sppi = get(groot,"ScreenPixelsPerInch");
% 
%     % %shift axes of the figure on the right so exported figure PDF looks better
%     % ax = gca;
%     % ax.Position(1) = ax.Position(1)-0.1;
% 
%     % run this command to export to file
%     % frame = getframe(figure_plot);
%     % imwrite(frame.cdata, image_name)
%     % tic
%     % set(figure_plot, 'Renderer', 'Painters');
%     % print(image_name,'-dpdf','-r500')
%     % toc
%     % print(image_name,'-depsc','-r800')
%     set(gca, 'LooseInset', max(get(gca,'TightInset'), 0.12)); % Minimize white space
%     exportgraphics(figure_plot, image_name);
% 
%     % if no_background
%     %     print(image_name,'-dpng','-r300')
%     %     % Export the figure as a PNG with a transparent background
%     %     % exportgraphics(gcf, 'my_figure.png', 'BackgroundColor', 'none');
%     % else
%     %     print(image_name,'-djpeg','-r300')
%     % end
% 
% 
% end