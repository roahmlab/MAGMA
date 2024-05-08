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
obs_mat_values = [-0.0117, -0.3261;
                  -0.2104, -0.4211; 
                  0.2848, 0.4035; 
                  0.05, 0.05];

n_obstacles = size( obs_mat_values, 2);

%% Do FK for all joints for all time
pos_fk_sto = zeros( n_times, NB, 3);
R_fk_sto = zeros( n_times, NB, 3, 3);

for ii = 1 : model.NB
    for jj = 1 : n_times
        [R_fk_sto(jj, ii, :, :), pos_fk_sto(jj, ii, :)] = spatialForwardKinematics(model, init_q(jj, :), ii, 0);
    end
end

%% Obtaining a position of the joints that does not collide
[new_pos_fk_f, ~, ~, obs_check] = get_new_fk(obs_mat_values, pos_fk_sto, 1.5);
should_move = get_should_move_mat(obs_check);

% Solve IK for all joint 3D position constraints and for a single instant of time
idx_time = 1;
curr_pos_fk = squeeze( new_pos_fk_f(idx_time, :, :) );
vec_should_move = should_move(idx_time, :).';

q_guess = init_q(1, :).';
% create a generalized ik solver
ik_parameters = struct("MaxIterations", 1e6, "EnforceJointLimits", true, "SolutionTolerance", 1e-5, "MaxTime", 5 );


[config_sol, sol_info, after_check, new_pos_fk] =  solve_gik_w_obstacles(curr_pos_fk, vec_should_move, q_guess, robot, ik_parameters, model, obs_mat_values);
after_check
%% Visualize FK
figure;
view(3);
axis equal;
hold on;
grid on;

% Draw obstacles
for ii = 1 : size(obs_mat_values, 2)
    draw_sphere(obs_mat_values(1 : 3, ii).', obs_mat_values(4, ii));
end

% Plot joint paths at the chebnodes
colors = lines(NB); % Generates NB distinguishable colors

for ii = 1 : model.NB
    x = pos_fk_sto(idx_time, ii, 1);
    y = pos_fk_sto(idx_time, ii, 2);
    z = pos_fk_sto(idx_time, ii, 3);    
    % plot3(x, y, z, 'b.');
    plot3(x, y, z, 'o', 'MarkerEdgeColor', colors(ii, :), 'MarkerFaceColor', colors(ii, :)); % Filled circular marker
    text(x, y, z, num2str(ii), 'Color', colors(ii, :), 'FontSize', 12, 'HorizontalAlignment', 'left', 'VerticalAlignment', 'bottom');

    
end

%% visualize fk of the solution
figure;
view(3);
axis equal;
hold on;
grid on;

% Draw obstacles
for ii = 1 : size(obs_mat_values, 2)
    draw_sphere(obs_mat_values(1 : 3, ii).', obs_mat_values(4, ii));
end

% Plot joint paths at the chebnodes
colors = lines(NB); % Generates NB distinguishable colors

for ii = 1 : model.NB
    x = new_pos_fk(ii, 1);
    y = new_pos_fk(ii, 2);
    z = new_pos_fk(ii, 3);    
    % plot3(x, y, z, 'b.');
    plot3(x, y, z, 'o', 'MarkerEdgeColor', colors(ii, :), 'MarkerFaceColor', colors(ii, :)); % Filled circular marker
    text(x, y, z, num2str(ii), 'Color', colors(ii, :), 'FontSize', 12, 'HorizontalAlignment', 'left', 'VerticalAlignment', 'bottom');

    
end














































