close all; clear; clc;

% close all; 
clear; 
clc;

%% Imports

addpath(genpath('../../AGHF_pinnochio/'))
addpath(genpath('../../ps_aghf/matlab/Waiter_experiments/waiter_utils'))

%% initialization

fp_urdf = "../urdfs/kinova.urdf";
N = 11;
NB = 7;
easy = 0; %flag to select whether to visualize the eay or hard scenarios

robot = importrobot(fp_urdf);
robot.DataFormat = 'col';
model = create_model_from_urdf(fp_urdf);
robot = importrobot(fp_urdf);

color_ini = [0, 0.5, 0.5];
color_end = [1, 0.84, 0];

%%
idx = 1;

if easy == 1
    load(['test_easy_', num2str(idx), '.mat']);
else
    load(['test_hard_', num2str(idx), '.mat']);
end

obstacles = obs_mat_values.';
obstacles = obstacles(1:10,:);

% obstacles = zeros(length(obstacles_array), 4);
% for i = 1:length(obstacles_array)
%     obstacles(i, 1:3) = obstacles_array{i}(:,1);
%     obstacles(i, 4) = min(diag(obstacles_array{i}(:,2:4))); % choose the smallest generator as the radius
% end


%% Visualize initial and final position

start = q_traj(1,:).';
goal = q_traj(end,:).';

start_config = array2ConfigStruct(robot, start.');
goal_config = array2ConfigStruct(robot, goal.');

figure;
ini_handle = show(robot, start_config, "Visuals", "on", "Frames", "off");
for i = 1:length(ini_handle.Children)
    try
        ini_handle.Children(i).FaceColor = color_ini;
    catch
        here = 1;
    end
end     
hold on;
show(robot, goal_config)

% % visualize initial joint trajectories
% positions = cell(1, model.NB);
% for i = 1:model.NB
%     positions{i} = zeros(3, size(q,1));
%     for j = 1:size(q,1)
%         [~, positions{i}(:,j)] = spatialForwardKinematics(model, q(j,:)', i, 0);
%     end
% end



% figure; view(3); axis equal;
hold on;
for i = 1:size(obstacles, 1)
    draw_sphere(obstacles(i, 1:3), obstacles(i, 4));
end


% for i = 1:model.NB
%     plot3(positions{i}(1,:), positions{i}(2,:), positions{i}(3,:), 'b.');
% end

% %% animation
% q = q_ini;
% figure; view(3); axis equal;
% pause;
% for i = 1:10:size(q, 1)
%     clf;
%     show(robot, q(i, :)');
%     hold on;
%     for j = 1:size(obstacles, 1)
%         draw_sphere(obstacles(j, 1:3), obstacles(j, 4));
%     end
% 
%     % view(0, 0);
%     view(0, 45);
%     axis([-1 1 -1 1 0 2]);
% 
%     frame = getframe(gcf); 
%     im = frame2im(frame); 
%     [imind,cm] = rgb2ind(im,256); 
%     if i == 1
%         imwrite(imind,cm,gif_filename,'gif','Loopcount',inf); 
%     else 
%         imwrite(imind,cm,gif_filename,'gif','WriteMode','append','Delaytime',dt); 
%     end 
% end

%% helper functions
function visualize_trajectory(model, q, obstacles)
    positions = cell(1, model.NB);
    for i = 1:model.NB
        positions{i} = zeros(3, size(q,1));
        for j = 1:size(q,1)
            [~, positions{i}(:,j)] = spatialForwardKinematics(model, q(j,:)', i, 0);
        end
    end
    
    figure; view(3); axis equal;
    hold on;
    for i = 1:size(obstacles, 1)
        draw_sphere(obstacles(i, 1:3), obstacles(i, 4));
    end
    for i = 1:model.NB
        plot3(positions{i}(1,:), positions{i}(2,:), positions{i}(3,:), 'b.');
    end

end

function h = draw_sphere(center, radius) 
    theta = linspace(0, 2*pi, 100);
    phi = linspace(0, pi, 50);
    [theta, phi] = meshgrid(theta, phi);
    x = center(1) + radius * sin(phi) .* cos(theta);
    y = center(2) + radius * sin(phi) .* sin(theta);
    z = center(3) + radius * cos(phi);
    h = surf(x, y, z, 'EdgeColor', 'none', 'FaceColor', [1, 0, 0], 'FaceAlpha', 0.3, 'EdgeAlpha', 0.01);
end