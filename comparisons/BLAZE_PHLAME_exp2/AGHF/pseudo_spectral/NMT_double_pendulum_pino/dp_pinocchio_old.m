clear all;
close all;
% clc;

addpath(genpath('../AGHF_pinnochio/differentiate/pinocchio'));
addpath(genpath('../AGHF_pinnochio'));
addpath("cheb_helper_functions/");
addpath("aghf_fn/");
addpath("extract_controls/");
addpath('../AGHF_comparisons/urdfs/');
addpath('../AGHF_comparisons/urdfs/');
addpath('../AGHF_pinnochio/differentiate/pinocchio');

% Parameters
NB = 2;
x0 = [-pi/2; 0.0; 0; 0]; % initial angle and velocity at t = -1
xf = [ pi/2; 0.0; 0; 0];
s_max = 100;
K = 1e5;
N = 11;
abs_tol = 1e-10;
rel_tol = 1e-10;
urdf_fn = 'dpend_v6.urdf';
dt = 1e-3;
t = (-1:dt:1)';
output = 0;
use_jacobian = 1;


profile on
if use_jacobian
    [tau, sol, t_solve ] = run_dp_pino(NB, x0, xf, s_max, K, N, abs_tol, rel_tol, urdf_fn, output, @jac_aps);
else
    [tau, sol, t_solve ] = run_dp_pino(NB, x0, xf, s_max, K, N, abs_tol, rel_tol, urdf_fn, output);
end
 profile viewer

profile on
% [tau, sol, t_solve ] = run_dp_pino(NB, x0, xf, s_max, K, N, abs_tol, rel_tol, urdf_fn, output);
[tau, sol, t_solve ] = run_dp_pino(NB, x0, xf, s_max, K, N, abs_tol, rel_tol, urdf_fn, output);
profile viewer
fprintf("t solve :%f", t_solve)

%% Generate helper functions(used to get trajectories for any time)
syms r % time
syms c [N, 1] %
% these are all the integrals, note we are including the integration
% constant as well to make the mat function easy to use
q = matlabFunction(chebyshevT([ 0 : N ], r));
q_mat = apply_func_to_vector(q, t);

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

%% Extract controls(can be improved with vectorization)
X_t = zeros(2*NB, numel(t));
Xd_t = zeros(2*NB, numel(t));
U_real = zeros(NB, numel(t));
U_all = zeros(2*NB, numel(t));

for ii = 1 : 2 * NB
    X_t( ii, : ) = q_mat * chebinterp( x( :, ii ) );
    Xd_t( ii, : ) = q_mat * chebinterp( xd( :, ii ) );
end

fprintf("\nStarted extracting control\n");
for ii = 1 : numel(t)
    curr_x = X_t(:, ii);    
    curr_xd = Xd_t(:, ii);
    [u_all, u_real] = extract_point_control_pino(curr_x, curr_xd, which(urdf_fn));
    U_real(:, ii) = u_real;
    U_all(:, ii) = u_all;
end

fprintf("Finished extracting control\n");

%% Plot extracted controls
figure;
plot(t, U_real.')









