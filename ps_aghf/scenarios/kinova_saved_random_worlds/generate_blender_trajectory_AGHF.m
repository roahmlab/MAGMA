close all; clear; clc;

%% initialization
fp_urdf = "../urdfs/kinova.urdf";
robot = importrobot(fp_urdf);
robot.DataFormat = 'col';
model = create_model_from_urdf(fp_urdf);

traj_type = 1; %1 for initial trajectory, 2 for final trajectory

%%
% idx = 95;
% 
% load(['trail_', num2str(idx), '.mat']);
% load(['world_', num2str(idx), '.mat']);
% 
% obstacles = zeros(length(obstacles_array), 4);
% for i = 1:length(obstacles_array)
%     obstacles(i, 1:3) = obstacles_array{i}(:,1);
%     obstacles(i, 4) = min(diag(obstacles_array{i}(:,2:4))); % choose the smallest generator as the radius
% end

start = [0, 0.5, 0, -0.5, 0, 0, 0];
goal = [0, -0.5, 0, 0.5, 0, 0, 0];
obstacles = [[0, 0, 0.9, 0.05]
             [0, -0.3, 0.9, 0.05]
             [0, -0.6, 0.9, 0.05]
             [0, 0.3, 0.9, 0.05]
             [0, 0.6, 0.9, 0.05]];

initial_pose_color = [0 1 0]; % green
initial_pose_alpha = 0.5;

goal_pose_color = [1 0 1]; % purple
goal_pose_alpha = 0.5;

% intermediate_pose_color = 'flat';
intermediate_pose_alpha = 0.1;

obstacle_sphere_alpha = 0.5;

number_of_instances = 10;
number_of_instances_traj = 1000;

if traj_type == 1
    % this is the initial trajectory
    q = linspace(0, 1, number_of_instances);
    q = start .* (1 - q)' + goal .* q';
    q_temp = linspace(0, 1, number_of_instances_traj+1);
    q_temp = start .* (1 - q_temp)' + goal .* q_temp';
    q_d = diff(q_temp);
else
    % this is the collision-free trajectory by armour
    load('kinova_result_armour.mat');
    q_temp = q;
end

%%
figure; 
h = show(robot, q(1, :)', 'Frames', 'off');
% change the first configuration to green
for i = 1:length(h.Children)
    try
        h.Children(i).FaceColor = initial_pose_color;
        h.Children(i).FaceAlpha = initial_pose_alpha;
    catch
        here = 1;
    end
end

hold on;

h = show(robot, q(end, :)', 'Frames', 'off');
% change the final configuration to purple
for i = 1:length(h.Children)
    try
        if norm(h.Children(i).FaceColor - initial_pose_color) > 0
            h.Children(i).FaceColor = goal_pose_color;
            h.Children(i).FaceAlpha = goal_pose_alpha;
        end
    catch
        here = 1;
    end
end

check_array = round(linspace(1, size(q,1), number_of_instances + 2));
check_array = check_array(2:end-1);

check_array_traj = round(linspace(1, size(q_temp,1)-1, number_of_instances_traj));
blender_q = q_temp(check_array_traj, :);
blender_qd = q_d(check_array_traj, :);

for i = check_array
    h = show(robot, q(i, :)', 'Frames', 'off');
end

% change the intermediate configuration's alpha
for i = 1:length(h.Children)
    try
        if norm(h.Children(i).FaceColor - initial_pose_color) > 0 && ...
           norm(h.Children(i).FaceColor - goal_pose_color) > 0
%             h.Children(i).FaceColor = intermediate_pose_color;
            h.Children(i).FaceAlpha = intermediate_pose_alpha;
        end
    catch
        here = 1;
    end
end

% draw obstacles
for i = 1:size(obstacles, 1)
    draw_sphere(obstacles(i, 1:3), obstacles(i, 4), obstacle_sphere_alpha);
end

axis([-1 1 -1 1 0 2]);
grid off;
axis off;

%% run this command to export to file
% exportgraphics(gcf,'summary-1.pdf','Resolution',1200);


%% Export traj to mat file for blender
q = blender_q;
qd = blender_qd;
obstacle_pos = obstacles(:,1:3);
obstacle_size = repmat(obstacles(:,4),1,3);
if traj_type == 1
    save('blender_initial_trajectory','q','qd','obstacle_pos','obstacle_size')
else
    save('blender_final_trajectory','q','qd','obstacle_pos','obstacle_size')
end


%% helper functions
function h = draw_sphere(center, radius, sphere_alpha) 
    theta = linspace(0, 2*pi, 100);
    phi = linspace(0, pi, 50);
    [theta, phi] = meshgrid(theta, phi);
    x = center(1) + radius * sin(phi) .* cos(theta);
    y = center(2) + radius * sin(phi) .* sin(theta);
    z = center(3) + radius * cos(phi);
    h = surf(x, y, z, 'EdgeColor', 'none', 'FaceColor', [1, 0, 0], 'FaceAlpha', sphere_alpha, 'EdgeAlpha', 0.01);
end