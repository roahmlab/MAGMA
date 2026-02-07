function show_scene(robot, q_robot, obstacles, show_floor, create_figure, ...
    width_video, height_video, axis_mode, x_lim, y_lim, z_lim, az_el)

x_floor = [-1, 0.75, 0.75, -1];
y_floor = [-0.5, -0.5, 0.5, 0.5];
z_floor = [0, 0, 0, 0] - 0.03;
if create_figure
    figure('Position', [0, 0, width_video, height_video], 'Visible', 'on');
end

ax = show(robot, q_robot, "Visuals", "on", "Frames", "off");
% show(robot, q_robot, "Visuals", "on", "Frames", "off");

hold on;
grid off;

if axis_mode == "off"
    axis off;
else
    axis on;
end

if show_floor
    fill3(x_floor, y_floor, z_floor, [0.8 0.8 0.8], 'FaceAlpha', 0.5);
end

if ~ isempty(obstacles)
    if isa(obstacles, 'collisionBox')
        % Show the obstacle
        show(obstacles);
    else
        [~, n_obstacles] = size(obstacles);
        for jj = 1 : n_obstacles
            center_obs = obstacles(1 : 3, jj);
            r_obs = obstacles(4, jj);
            draw_sphere(center_obs, r_obs); 
        end
    end
end

% Set the axis limits
ax.XLim = x_lim;
ax.YLim = y_lim;
ax.ZLim = z_lim;

% view(2);
% v = [-5 -2 5];
% [caz,cel] = view(v)

% 29.0
view(az_el);


end