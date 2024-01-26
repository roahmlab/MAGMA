close all; clear; clc;

%% initialization
robot = importrobot('kinova_without_gripper.urdf');
robot.DataFormat = 'col';

load('kinova_result.mat');

obstacles = [[0, 0, 0.9, 0.1]
             [0, -0.3, 0.9, 0.1]
             [0, -0.6, 0.9, 0.1]
             [0, 0.3, 0.9, 0.1]
             [0, 0.6, 0.9, 0.1]];

gif_filename = 'test.gif';
dt = 1e-2;

%% animation
figure; view(3); axis equal;
for i = 1:size(q, 1)
    clf;
    show(robot, q(i, :)');
    hold on;
    for j = 1:size(obstacles, 1)
        draw_sphere(obstacles(j, 1:3), obstacles(j, 4));
    end
    
    view(45, 45);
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

%% helper functions
function h = draw_sphere(center, radius) 
    theta = linspace(0, 2*pi, 100);
    phi = linspace(0, pi, 50);
    [theta, phi] = meshgrid(theta, phi);
    x = center(1) + radius * sin(phi) .* cos(theta);
    y = center(2) + radius * sin(phi) .* sin(theta);
    z = center(3) + radius * cos(phi);
    h = surf(x, y, z, 'EdgeColor', 'none', 'FaceColor', [1, 0, 0], 'FaceAlpha', 0.3, 'EdgeAlpha', 0.01);
end