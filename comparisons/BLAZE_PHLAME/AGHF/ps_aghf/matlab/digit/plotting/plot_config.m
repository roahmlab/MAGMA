function plot_config(robot, mesh_flag, joint_positions, xlim_val, ylim_val, zlim_val, obstacles, add_labels, view_value)

if nargin < 8
    add_labels = true;
end

if nargin < 9
    view_value = [3];
end


joint_config = homeConfiguration(robot);
for i = 1:numel(joint_positions)
    joint_config(i).JointPosition = joint_positions(i);
end

figure;
hold on;
if nargin > 6
    % Plot obstacles
    for ii = 1:size(obstacles, 2)
        draw_sphere(obstacles(1:3, ii).', obstacles(4, ii));
    end    
end

% show(robot, joint_config, Visuals=mesh_flag);
show(robot, joint_config);
xlim(xlim_val);
ylim(ylim_val);
zlim(zlim_val);



% view(90, 0);
view(view_value);

grid on;

% Add text labels for each frame

if add_labels
    frames = robot.Bodies;
    for i = 1:length(frames)
        % Get the transform of the current frame
        tform = getTransform(robot, joint_config, frames{i}.Name);
        % Get the position of the frame
        pos = tform2trvec(tform);
        % Display the name of the frame at its position
        text(pos(1), pos(2), pos(3), frames{i}.Name, 'FontSize', 8, 'Color', 'r', 'Interpreter', 'none');
    end
end

hold off;

end