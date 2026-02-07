% close all; 
clear; 
clc;

%% initialization

fp_urdf = "../../../AGHF_comparisons/urdfs/kinova.urdf";
N = 11;
NB = 7;

robot = importrobot(fp_urdf);
robot.DataFormat = 'col';
model = create_model_from_urdf(fp_urdf);

ini_res = load("init_kinova_result.mat");
final_res = load('kinova_result.mat');

q_ini = ini_res.q;
qd_ini = ini_res.q_d;
aps_ini = ini_res.aps;
% n_nodes = size(aps_ini, 2) / 2;
% q_vals = aps_ini( 1 : n_nodes);
% q_vals = reshape(q_vals, N, NB);
%%
q_fin = final_res.q;
qd_fin = final_res.q_d;

%%
% load('kinova_result_armour.mat');
% 
obstacles = [[0, 0, 0.9, 0.1]
             [0, -0.3, 0.9, 0.1]
             [0, -0.6, 0.9, 0.1]
             [0, 0.3, 0.9, 0.1]
             [0, 0.6, 0.9, 0.1]];
% obstacles = [0, 0, 0.9, 0.1];
obstacles = [];
% obstacles = [[0.05, -0.07, 0.5]];
gif_filename = 'test.gif';
dt = 1e-2;
%%
visualize_trajectory(model, q_ini, obstacles)
visualize_trajectory(model, q_fin, obstacles)

%% initial spectral
aps_helper_ini = reshape(aps_ini, N-1, NB*2);
visualize_trajectory(model, aps_helper_ini, obstacles)
%% final modified spectral
% aps_helper_mod = aps_helper_ini;
% aps_helper_mod(3, 4) = pi/6;
% visualize_trajectory(model, aps_helper_mod, obstacles)

%%
% visualize_trajectory(model, aps_ini, obstacles)
% aps_helper_ini = reshape(aps_ini, N-1, NB*2);
% aps_helper_ini(2, 4) = pi/2;
% positions = cell(1, model.NB);
% res = [];
% for i = 1:model.NB
%     positions{i} = zeros(3, size(q,1));
%     for j = 1:size(aps_helper_ini,1)
%         [~, fk_value] = spatialForwardKinematics(model, aps_helper_ini(1, :)', i, 0);
%         res = [res, fk_value];
% 
%     end
% end
% 
% figure; view(3); axis equal;
% hold on;
% for i = 1:size(obstacles, 1)
%     draw_sphere(obstacles(i, 1:3), obstacles(i, 4));
% end
% for i = 1:model.NB
%     plot3(positions{i}(1,:), positions{i}(2,:), positions{i}(3,:), 'b.');
% end



%% visualize initial joint trajectories
% positions = cell(1, model.NB);
% for i = 1:model.NB
%     positions{i} = zeros(3, size(q,1));
%     for j = 1:size(q,1)
%         [~, positions{i}(:,j)] = spatialForwardKinematics(model, q(j,:)', i, 0);
%     end
% end
% 
% figure; view(3); axis equal;
% hold on;
% for i = 1:size(obstacles, 1)
%     draw_sphere(obstacles(i, 1:3), obstacles(i, 4));
% end
% for i = 1:model.NB
%     plot3(positions{i}(1,:), positions{i}(2,:), positions{i}(3,:), 'b.');
% end

%% animation
q = q_ini;
figure; view(3); axis equal;
pause;
for i = 1:10:size(q, 1)
    clf;
    show(robot, q(i, :)');
    hold on;
    for j = 1:size(obstacles, 1)
        draw_sphere(obstacles(j, 1:3), obstacles(j, 4));
    end

    % view(0, 0);
    view(0, 45);
    axis([-1 1 -1 1 0 2]);

    frame = getframe(gcf); 
    im = frame2im(frame); 
    [imind,cm] = rgb2ind(im,256); 
    if i == 1
        imwrite(imind,cm,gif_filename,'gif','Loopcount',inf); 
    else 
        imwrite(imind,cm,gif_filename,'gif','WriteMode','append','Delaytime',dt); 
    end 
end

%%
draw_sphere([-0.12986, -0.02849, 0.828], 0.05);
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




















