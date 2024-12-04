function generate_single_view_ini_end_color(robot, colors, q_pose, ...
    obstacles, view_point, cam_angle, axis_values, q0_sc, qf_sc, ...
    add_floor, screen_position, fp_img)

% colors: a row corresponds to [r, g, b, alpha]
%   color(1, :) corresponds to initial pose
%   color(2, :) corresponds to final pose
%   color(3, :) corresponds to intermediate pose

% view_point: [Az, El]
% cam_angle: float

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

% Show single intermediate configuration
h = show(robot, q_pose, 'Frames', 'off');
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


% Plot obstacles
if ~isempty(obstacles)
    for ii = 1:size(obstacles, 2)
        draw_sphere(obstacles(1:3, ii).', obstacles(4, ii));
    end
end

% setup the axis
axis(axis_values);

% misc. that makes the plot look good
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

% adjust camera and view
view(view_point);
ax.CameraViewAngle = cam_angle;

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

% get file path to use to create the directory if it doesn't exist
% this line basically extracts everything before the last "/"
% tokens = regexp(fp_img, '^(.*)/[^/]+\.pdf$', 'tokens', 'once');
tokens = regexp(fp_img, '^(.*)/[^/]+\.[a-zA-Z0-9]+$', 'tokens', 'once');

% Check if there is a full path specified (with multiple directories) or if its the file name
if ~isempty(tokens)
    folder_path = tokens{1};
    % check to see if the specified folder exists and create it if it doesn't
    if ~exist(folder_path, 'dir')
        mkdir(folder_path);  % Create the folder if it doesn't exist
        disp(['Folder "', folder_path, '" created.']);
    end
else
    disp('Path not found.');
end

figure_plot = gcf;
export_aghf_figure(figure_plot, screen_position, fp_img, 1);
hold off;


end