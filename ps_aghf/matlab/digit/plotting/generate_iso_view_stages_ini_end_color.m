function generate_iso_view_stages_ini_end_color(robot, colors, q, ...
    obstacles, figure_offset, view_point, axis_values, q0_sc, qf_sc, ...
    add_floor, screenposition, fp_img, camera_angle)

if nargin < 13
    camera_angle = 0;
end

% colors: a row corresponds to [r, g, b, alpha]
%   color(1, :) corresponds to initial pose
%   color(2, :) corresponds to final pose
%   color(3, :) corresponds to intermediate pose

% view_point: [Az, El]


ini_color = colors(1, 1 : 3);
ini_alpha = colors(1, 4);

end_color = colors(2, 1 : 3);
end_alpha = colors(2, 4);

int_color = colors(3, 1 : 3);
int_alpha = colors(3, 4);

% Show the initial configuration 
h = show(robot, q0_sc.', 'Frames', 'off');
% change the first configuration's color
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
h = show(robot, qf_sc.', 'Frames', 'off');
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

% Show the intermediate configurations
n_pts = size(q, 1);
for ii = 2 : n_pts
    fprintf("ii: %d \n", ii)
    % we ignore the initial pose as not to mess up the colors
    h = show(robot, q(ii, :)', 'Frames', 'off');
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
end

% setup the axis
axis(axis_values);

% Plot obstacles
if ~isempty(obstacles)
    for ii = 1:size(obstacles, 2)
        draw_sphere(obstacles(1:3, ii).', obstacles(4, ii));
    end
end

hold on;
ax = gca;
x_lims = xlim(ax);
y_lims = ylim(ax);
z_lims = zlim(ax);

if add_floor
    patch([x_lims(1) x_lims(2) x_lims(2) x_lims(1)], ...
      [y_lims(1)-0.6 y_lims(1)-0.6 y_lims(2) y_lims(2)], ...
      [z_lims(1) z_lims(1) z_lims(1) z_lims(1)], ...
      [0.7255 0.7059 0.6706], ...
      'FaceAlpha', 0.8);
end

view(view_point);
if camera_angle > 0
    ax.CameraViewAngle = camera_angle;
end

% ax.CameraViewAngle = cam_angle;
% if strcmp(view_point, "iso")
%     % isometric view
%     % view([176.91, 10.75])
%     view([133.87, 23.15])
%     ax.CameraViewAngle = 7.2023;
% elseif strcmp(view_point, "side")
%     % side view
%     view([-183.27, 3.27])
%     ax.CameraViewAngle = 7.2023;
% elseif strcmp(view_point, "front")
%     % front view
%     view([89.29, 14.36])
%     ax.CameraViewAngle = 5.8537;
% end

% shift axis position
ax.Position(1) = ax.Position(1) + figure_offset;

% Turn off the axis and grid, and ensure the axis box is off


% Set the figure background color to white
set(gcf, 'Color', [1, 1, 1]);

grid off;
axis off;
box off;
% Delete the corner axes added by the robotics toolbox
deleteFcnHandle = get(h, 'DeleteFcn');
if ~isempty(deleteFcnHandle)
    feval(deleteFcnHandle, h);
end

figure_plot = gcf;
export_aghf_figure(figure_plot, screenposition, fp_img, 1);

end