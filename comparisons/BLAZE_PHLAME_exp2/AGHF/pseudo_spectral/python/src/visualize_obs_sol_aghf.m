clear all;
% close all;
clc;
%% initialization

fp_urdf = "../../../AGHF_comparisons/urdfs/kinova.urdf";
robot = importrobot(fp_urdf);
robot.DataFormat = 'col';
model = create_model_from_urdf(fp_urdf);

data = load('kino_obs_world_6');
n_obstacles = data.n_obstacles;
NB = data.NB;
obstacles = data.obstacles;
aps_ini = data.aps_ini;
aps_sol = data.aps_sol;
N = data.N;
x0 = data.x0;
xf = data.xf;

aps_helper_ini = reshape( aps_ini, N-1, NB * 2 );
aps_helper_fin = reshape( aps_sol, N-1, NB * 2);
% note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
psv_ini = [ xf'; aps_helper_ini; x0' ];
psv_fin = [ xf'; aps_helper_fin; x0' ];

%% change this to choose initial or final solution

q = psv_fin(:, 1 : NB);
%%
% 
% x_init1 = x0(1,:)' + (xf(1,:)-x0(1,:))'.*linspace(0,1,N);
% x_init2 = x0(2,:)' + (xf(2,:)-x0(2,:))'.*linspace(0,1,N);
% 
% 
% x_init = [x_init1;x_init2];
% 
% q = x_init1';
% 
% obstacles = [0, 0, 0.9, 0.1];

%% visualize joint trajectories
positions = cell(1, model.NB);
% positions{1:end} = zeros(3, size(q,1));

for j = 1:size(q,1)
    positions{j} = zeros(3, model.NB);
    for i = 1:model.NB
        [~, positions{j}(:,i)] = spatialForwardKinematics(model, q(j,:)', i, 0); 
        if positions{j}(:,i)

        end
    end
end


figure; view(3); axis equal;
hold on;
for i = 1:size(obstacles, 1)
    draw_sphere(obstacles(i, 1:3), obstacles(i, 4));
end
for j = 1:size(q,1)
    plot3(positions{j}(1,:), positions{j}(2,:), positions{j}(3,:), '-b');
end

%% 



%%
function h = draw_sphere(center, radius) 
    theta = linspace(0, 2*pi, 100);
    phi = linspace(0, pi, 50);
    [theta, phi] = meshgrid(theta, phi);
    x = center(1) + radius * sin(phi) .* cos(theta);
    y = center(2) + radius * sin(phi) .* sin(theta);
    z = center(3) + radius * cos(phi);
    h = surf(x, y, z, 'EdgeColor', 'none', 'FaceColor', [1, 0, 0], 'FaceAlpha', 0.3, 'EdgeAlpha', 0.01);
end