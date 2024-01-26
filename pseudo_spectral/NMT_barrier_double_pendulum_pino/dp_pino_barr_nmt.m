clear all;
close all;
clc;

addpath(genpath('/home/cesarramos/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio'));
addpath(genpath('../AGHF_pinnochio'));
addpath("cheb_helper_functions/");
addpath("aghf_fn/");
addpath("extract_controls/");
addpath('/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/');
addpath('../AGHF_comparisons/urdfs/');
addpath('../AGHF_pinnochio/differentiate/pinocchio');

% Parameters
NB = 2;
x0 = [-pi/2; 0.0; 0; 0]; % initial angle and velocity at t = -1
xf = [ pi/2; 0.0; 0; 0];
s_max = 1;
K = 1e6;
N = 11;

% abs_tol = 1e-1;
abs_tol = 1e-12;
rel_tol = 1e-12;

urdf_fn = 'dpend_v6.urdf';
dt = 1e-3;
t = (-1:dt:1)';
output = 1;

% n_obstacles = 1;
% obs_mat_values = [
%    2; 0.5; 0.0; 0.5;
% ];
% obs_mat_values = [
%    1.75; 0.75; 0.0; 0.5;
% ];
% obs_mat_values = [
%    0.0; 0.0; 0.0; 0.5;
% ];

obs_mat_values = [1e5; 0; 0; 0.5];
% obs_mat_values = [0; 0; 0; 0.5];
% obs_mat_values = [
%   0.0 , 1.75, 0.75, 1;
%   0.0, 0.75, 2.0, -0.5;
%   0.0, 0.0, 0.0, 0.0;
%   0.5, 0.5, 0.5, 0.5
% ];
tau = 1e-2;

% Generate the functions related the the barrier
FK_func = @(x) [cos(x(1,:)) + cos(x(1,:)+x(2,:));
        sin(x(1,:)) + sin(x(1,:)+x(2,:)); 
        0 * x(1,:)];

dFK_dx_func = @(x) [- sin(x(2,:) + x(1,:)) - sin(x(1,:)), cos(x(2,:) + x(1,:)) + cos(x(1,:)), 0; 
            -sin(x(2,:) + x(1,:)), cos(x(2,:) + x(1,:)), 0];

dFK_dx_func_reshaped = @(x) [...
    - sin(x(2,:) + x(1,:)) - sin(x(1,:)); ...
    cos(x(2,:) + x(1,:)) + cos(x(1,:)); ...
     0*x(2,:); 
    -sin(x(2,:) + x(1,:));  ...
    cos(x(2,:) + x(1,:)); ...
   0*x(2,:)
    ];

barr_func = generate_multi_obstacle_barr_func(@single_obs_barr_func, obs_mat_values, tau);
dbarr_dx_func = generate_multi_obstacle_dbarr_dx_func(@single_dbarr_dx_func, obs_mat_values, tau, NB);

FK_info.FK = FK_func;
FK_info.dFK_dx = dFK_dx_func;
FK_info.dFK_dx_reshaped = dFK_dx_func_reshaped;

% Generate helper functions(used to get trajectories for any time)
syms r % time
syms c [N, 1] %
% these are all the integrals, note we are including the integration
% constant as well to make the mat function easy to use
q = matlabFunction(chebyshevT([ 0 : N ], r));
q_mat = apply_func_to_vector(q, t);

chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
D = chebdiff(chebnodes,N); %% this is used to compute the first derivative
D2 = D^2; %% use this to compute the second derivative

%% Generate the initial condition

% initial condition a straight line
init_ps = [];
for ii = 1 : NB
    curr_init_x = linspace(xf(ii), x0(ii), numel(chebnodes)).';
    init_ps = [init_ps, curr_init_x];
end

init_dps = D * init_ps; % derivative of the initial condition
init_aps = [ init_ps(2:end-1,:) init_dps(2:end-1,:) ]; 
init_aps = init_aps(:);

%% RAM's initialization
% init_ps(:,1) = linspace(xf(1),x0(1),N+1);
% init_ps(:,2) = linspace(xf(2),x0(2),N+1);
% init_ps(2:end-1,1) = randn(N-1,1);
% init_ps(2:end-1,2) = pi/2; 
% init_dps(:,1) = linspace(xf(3),x0(3),N+1);
% init_dps(:,2) = linspace(xf(4),x0(4),N+1);
% % init_ps = reshape(init_ps_stacked,N+1,NB); % now the initial state for each component is a column vector 
% % init_dps = D * init_ps; %% computing the derivative of the initial condition
% init_aps = [ init_ps(2:end-1,:) init_dps(2:end-1,:) ]; %% now we've arranged it so that init_aps = [ q1 q2 q1_dot q2_dot ] without the initial conditions
% init_aps = init_aps(:);
%----------------------------------------------------

aps_helper_init = reshape( init_aps, N-1, NB * 2 );
% aps_helper = reshape( aps, N-1, NB * 2 );
% note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
% x = [ xf'; aps_helper; x0' ];
x_init = [ xf'; aps_helper_init; x0' ];

title_ini = "initial trajectory with obstacle";
plot_end_effector_traj(x_init, q_mat, obs_mat_values, title_ini)

%% Solve the system
[tau, sol, t_solve] = run_dp_barr_pino(NB, x0, xf, s_max, K, N, abs_tol, rel_tol, urdf_fn, ...
    output, barr_func, dbarr_dx_func, FK_info, init_aps);
fprintf("t solve :%f", t_solve);


%% Form the final coefficients
aps = sol(end,:)';
% aps is a column vector whose elements are q1, q2, q1dot, q2dot
aps_helper = reshape( aps, N-1, NB * 2 );
% note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
x = [ xf'; aps_helper; x0' ];

%% Get xdot for the nodes
chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
D = chebdiff(chebnodes,N); %% this is used to compute the first derivative
% D2 = D^2; %% use this to compute the second derivative
% 
xd = D * x;

temp_x = x.';
temp_xd = xd.';
err_xd_Dx = norm(temp_x(NB + 1 : 2*NB, :) - temp_xd(1 : NB, :));
fprintf("\n err_xd_Dx: %f \n", err_xd_Dx);

%% Plot the solution from aghf
figure; 
hold on;
for ii = 1 : 2 * NB
    subplot(2,NB,ii); 
    plot( t, q_mat * chebinterp(x(:,ii)));
end
hold off;

%% plot the end effector position at end of solution
title_final = "solution end effector trajectory wiht obstacle";
plot_end_effector_traj(x, q_mat, obs_mat_values, title_final)

%% I will move this block elsewhere soon

function plot_end_effector_traj(x, q_mat, obs_mat_values, title_str)

q1 = q_mat * chebinterp(x(:,1));
q2 = q_mat * chebinterp(x(:,2));

figure; 
plot( cos(q1) + cos(q1+q2), sin(q1) + sin(q1+q2))
title(title_str)

hold on;

for i = 1:size(obs_mat_values, 2)
    xc = obs_mat_values(1, i) - obs_mat_values(4, i);
    yc = obs_mat_values(2, i) - obs_mat_values(4, i);
    width = 2 * obs_mat_values(4, i);
    height = 2 * obs_mat_values(4, i);
    rectangle('Position', [xc, yc, width, height], 'Curvature', [1, 1], 'EdgeColor', 'b', 'LineWidth', 2);
    hold on;
end

hold on;
plot( cos(x(:,1)) + cos(x(:,1)+x(:,2)), sin(x(:,1)) + sin(x(:,1)+x(:,2)), 'r*')
axis([-0.5 2.5 -2 2])
end



% Note: the way this is constructed I am calling single_obs_barr_func twice
%   once in inner_multi_obstacle_dbarr_dx_func and again in inner_multi_obstacle_barr_func
function [multi_obstacle_dbarr_dx_func] = generate_multi_obstacle_dbarr_dx_func(single_dbarr_dx_func, obs_mat_values, tau, NB)
    n_obstacles = size(obs_mat_values, 2);

    function dbarr_dx_total = inner_multi_obstacle_dbarr_dx_func(fk_value, dFK_dx)
        dbarr_dx_total = zeros(2*NB, 1);
        for ii = 1 : n_obstacles
            obstacle_position =  obs_mat_values(1 : 3, ii);
            radius = obs_mat_values(4, ii);
            barr_val = single_obs_barr_func(fk_value, radius, tau, obstacle_position);
            dbarr_x = single_dbarr_dx_func(obstacle_position, dFK_dx, tau, fk_value, NB, barr_val);
            dbarr_dx_total = dbarr_dx_total + dbarr_x;
        end
    end
    multi_obstacle_dbarr_dx_func = @inner_multi_obstacle_dbarr_dx_func;
end

function dbarr_dx_val = single_dbarr_dx_func(obstacle_position, dFK_dx, tau, fk_value, NB, barr_value)
    % returns an ( 2*NB, 1) vector
    dif_vec = obstacle_position - fk_value;
    dbarr_dx_val = [ 2 / tau * dFK_dx * dif_vec * (barr_value); zeros(NB, 1)];
end

function [multi_obstacle_barr_func] = generate_multi_obstacle_barr_func(single_obs_barr_func, obs_mat_values, tau)
    % Input:
    % -----
    %   single_obs_barr_func: function : (fk_value, radius) -> barr_value
    %       fk_value: (3, 1)
    %       raidus: (1)

    % Output
    % multi_obstacle_barr_func: function : (x) -> value : maps from state of the system to value of the
    %    multiple obstacle barrier function.

    n_obstacles = size(obs_mat_values, 2);
    function barr_value_total = inner_multi_obstacle_barr_func(fk_value)
        % fk_value: (3, 1) or (2, 1) is the position of the end effector
        barr_value_total = 1;
        for ii = 1 : n_obstacles
            obstacle_position =  obs_mat_values(1 : 3, ii);
            radius = obs_mat_values(4, ii);
            barr_val = single_obs_barr_func(fk_value, radius, tau, obstacle_position);
            barr_value_total = barr_value_total + barr_val;
        end
    end
    multi_obstacle_barr_func = @inner_multi_obstacle_barr_func;

end

function [barr_val] = single_obs_barr_func(fk_value, radius, tau, obstacle_position)
    % Don't call this directly because the barrie value would be missing 
    % a + 1 .!!!
    dist = obstacle_position-fk_value;
    barr_val = exp( ...
                    (radius.^2 - ( dist.' * dist ) ) / tau);
end