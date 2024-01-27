clear all;
close all;
clc;

addpath(genpath('../AGHF_pinnochio'))
addpath("cheb_helper_functions/");
% addpath("double_pendulum_pinocchio/double_pendulum_dynamics/");
addpath("aghf_fn/");
addpath("extract_controls/");
% addpath("sym_dynamics_pendulum/");
addpath('../AGHF_comparisons/urdfs/');
addpath('../AGHF_pinnochio/differentiate/pinocchio')
% Parameters
NB = 2;
x0 = [-pi/2; 0.0; 0; 0]; % initial angle and velocity at t = -1
xf = [ pi/2; 0.0; 0; 0];
obs_vals = [0.75; 0; 0.5; 0 ];
s_max = 100;
K = 1e5;
N = 10;
abs_tol = 1e-10;
rel_tol = 1e-10;
urdf_fn = 'dpend_v6.urdf';
output = 2;
dt = 1e-2;

[tau, sol, t_solve] = run_double_pend_barr_pino(NB, x0, xf, s_max, K, N, ...
    abs_tol, rel_tol, urdf_fn, output,obs_vals);

%%
t = (-1:dt:1)';
syms r % time
syms c [N, 1] %
% these are all the integrals, note we are including the integration
% constant as well to make the mat function easy to use
q = matlabFunction(chebyshevT([ 0 : N ], r));
q_mat = apply_func_to_vector(q, t);


%initial solution
aps_init = sol(1,:)';

%final solution
aps = sol(end,:)';

% aps is a column vector whose elements are q1, q2, q1dot, q2dot
aps_helper_init = reshape( aps_init, N-1, NB * 2 );
aps_helper = reshape( aps, N-1, NB * 2 );
% note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
x = [ xf'; aps_helper; x0' ];
x_init = [ xf'; aps_helper_init; x0' ];

%% Plot initial solution
figure; 
for ii = 1 : 2 * NB
    subplot(2,NB,ii); plot( t, q_mat * chebinterp(x_init(:,ii)));
    hold on;
    if ii<=NB
        state_str = strcat('q',num2str(ii)); 
        xlabel('Time(s)'); ylabel(state_str);
        title(state_str)
    else
        state_str = strcat('qd',num2str(ii-NB)); 
        xlabel('Time(s)'); ylabel(state_str);
        title(state_str)
    end
           
end
hold off;


%% Plot final solution
figure; 
for ii = 1 : 2 * NB
    subplot(2,NB,ii); plot( t, q_mat * chebinterp(x(:,ii)));
    hold on;
    if ii<=NB
        state_str = strcat('q',num2str(ii)); 
        xlabel('Time(s)'); ylabel(state_str);
        title(state_str)
    else
        state_str = strcat('qd',num2str(ii-NB)); 
        xlabel('Time(s)'); ylabel(state_str);
        title(state_str)
    end
           
end
hold off;

%%
% chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
% D = chebdiff(chebnodes,N); %% this is used to compute the first derivative
% D2 = D^2; %% use this to compute the second derivative
% 
% acc = D2 * x;
%% plot the end effector position at initial trajectory
q1 = q_mat * chebinterp(x_init(:,1));
q2 = q_mat * chebinterp(x_init(:,2));
figure; plot( cos(q1) + cos(q1+q2), sin(q1) + sin(q1+q2))
hold on;
rectangle('Position', [obs_vals(1,1)-obs_vals(3,1), obs_vals(2,1)-obs_vals(3,1), 2 * obs_vals(3,1), 2 * obs_vals(3,1)], ...
'Curvature', [1, 1], ...
'EdgeColor', 'b', ...
'LineWidth', 2);
hold on;
plot( cos(x_init(:,1)) + cos(x_init(:,1)+x_init(:,2)), sin(x_init(:,1)) + sin(x_init(:,1)+x_init(:,2)), 'r*')


%% plot the end effector position at end of solution
q1 = q_mat * chebinterp(x(:,1));
q2 = q_mat * chebinterp(x(:,2));
figure; plot( cos(q1) + cos(q1+q2), sin(q1) + sin(q1+q2))
hold on;
rectangle('Position', [obs_vals(1,1)-obs_vals(3,1), obs_vals(2,1)-obs_vals(3,1), 2 * obs_vals(3,1), 2 * obs_vals(3,1)], ...
'Curvature', [1, 1], ...
'EdgeColor', 'b', ...
'LineWidth', 2);
hold on;
plot( cos(x(:,1)) + cos(x(:,1)+x(:,2)), sin(x(:,1)) + sin(x(:,1)+x(:,2)), 'r*')











