% Given a robot, joint values(q) at specific time and sphere obstacles,
% determine if the FK of the joint is collision free. If it is not, modify
% the joint values for all time such that the trajectory is collision
% free.
% NOTE: It is assume that the pose at t=t0 and t=tf is collision free as we
% are not allowed to modify the configuration at these times.

%% 
close all;
clear all;
clc;

%% Initialization
fp_urdf = "../../../AGHF_comparisons/urdfs/kinova.urdf";
N = 11; % degree of polynomial
NB = 7; % number of bodies

% load robot
robot = importrobot(fp_urdf);
robot.DataFormat = 'col';
model = create_model_from_urdf(fp_urdf);

% create a straight line initial condition
x0 = [ pi/2 * ones(NB, 1); zeros(NB, 1) ]; % first NB are positions, next NB are speed
xf = zeros(NB * 2, 1);
q0 = x0( 1 : NB );
qf = xf( 1 : NB );

% create chebnodes
chebnodes = (cos( pi * (0:N)/N))'; % time 1 is the first point and time -1 is the last point
n_times = length(chebnodes);

% create straight line between initial condition and final condition
init_q = interp1( [-1, 1], [qf, q0].', chebnodes );

% Obstacles, each column is (x, y, z, R)
obs_mat_values = [-0.0736272, -0.0054;
                  0.0, 0.0; 
                  1.44766, 0.2848; 
                  0.1, 0.1];

n_obstacles = size( obs_mat_values, 2);




%% Do FK for all joints for all time
fk_sto = zeros( n_times, NB, 3);

for ii = 1 : model.NB
    for jj = 1 : n_times
        [~, fk_sto(jj, ii, :)] = spatialForwardKinematics(model, init_q(jj, :), ii, 0);
    end
end

%% Do FK and IK for a single configuration
q_rand = robot.randomConfiguration;
[R_rand, p_rand] = spatialForwardKinematics(model, q_rand, model.NB, 0);

ik_solver = inverseKinematics("RigidBodyTree", robot);

name_body = "shoulder_link";
pose_rand = get_pose_from_R_p(R_rand, p_rand);
weights_ik = ones(6, 1);
guess_ik = q_rand + 0.1;

[config_sol, sol_info] = ik_solver(name_body, pose_rand, weights_ik, guess_ik);
%% Visualize FK
figure;
view(3);
axis equal;
hold on;

% Draw obstacles
for ii = 1 : size(obs_mat_values, 2)
    draw_sphere(obs_mat_values(1 : 3, ii).', obs_mat_values(4, ii));
end

% Plot joint paths at the chebnodes
for ii = 1 : model.NB
    x = fk_sto(:, ii, 1);
    y = fk_sto(:, ii, 2);
    z = fk_sto(:, ii, 3);
    plot3(x, y, z, 'b.');
end

%% Collision checking
obs_diff = zeros(n_times, n_obstacles, NB, 3);
obs_dist = zeros( n_times, n_obstacles, NB );
obs_check = zeros( n_times, n_obstacles, NB );

% This could be improved if I vectorize a bit more( I think the loop over
% n_times could be avoided)
for ii = 1 : n_times
    for jj = 1 : n_obstacles
        obs_center = obs_mat_values(1 : 3, jj).';
        obs_radius = obs_mat_values( 4, jj ).';
        curr_mat = squeeze( fk_sto(1, :, : ) );
        curr_diff = curr_mat - obs_center;
        obs_diff(ii, jj, :, :) = curr_diff;
        obs_dist(ii, jj, :) = vecnorm(curr_diff, 2, 2); % l2 norm 
        obs_check(ii, jj, :) = obs_dist(ii, jj, :) < obs_radius;
    end
end



% [~, p] = spatialForwardKinematics(model, q0.', 1, 0);
% p
% fk_positions = cell(1, model.NB);
% for ii = 1 : model.NB
%     positions{ ii } = zeros(3, )
% end
% 

%% Helper functions
function h = draw_sphere(center, radius) 
    theta = linspace(0, 2*pi, 100);
    phi = linspace(0, pi, 50);
    [theta, phi] = meshgrid(theta, phi);
    x = center(1) + radius * sin(phi) .* cos(theta);
    y = center(2) + radius * sin(phi) .* sin(theta);
    z = center(3) + radius * cos(phi);
    h = surf(x, y, z, 'EdgeColor', 'none', 'FaceColor', [1, 0, 0], 'FaceAlpha', 0.3, 'EdgeAlpha', 0.01);
end

function pose = get_pose_from_R_p(R, p)
pose = zeros(4, 4);
pose(end, end) = 1;
pose(1:3, 1:3) = R;
pose(1:3, 4) = p;

end











































