clear all;
close all;
clc;

% <<<<<<< Updated upstream
addpath(genpath('/home/cesarramos/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio'))
% =======
addpath(genpath('../AGHF_pinnochio'))
% >>>>>>> Stashed changes
addpath("cheb_helper_functions/");
% addpath("double_pendulum_pinocchio/double_pendulum_dynamics/");
addpath("aghf_fn/");
addpath("extract_controls/");
% addpath("sym_dynamics_pendulum/");
% <<<<<<< Updated upstream
addpath('/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/');

%addpath_recurse("spatial_v2/") add this path for create_model_from_urdf

% =======
addpath('../AGHF_comparisons/urdfs/');
addpath('../AGHF_pinnochio/differentiate/pinocchio')
% >>>>>>> Stashed changes
% Parameters
NB = 7;
x0 = [0, 0.5, 0, -0.5, 0, 0, 0, 0, 0,   0, 0,    0, 0, 0].';
xf = [0, -0.5, 0, 0.5, 0, 0, 0, 0,  0,   0, 0,   0, 0, 0].';

s_max = 100;
K = 1e10;
N = 11;
abs_tol = 1e-10;
rel_tol = 1e-10;
urdf_fn = 'kinova.urdf';
output = 0;

%%
dt = 1e-8;
t = (-1:dt:1)';
syms r % time
syms c [N, 1] %
% these are all the integrals, note we are including the integration
% constant as well to make the mat function easy to use
q = matlabFunction(chebyshevT([ 0 : N ], r));


q_mat = apply_func_to_vector(q, t);

%% Loading result from python and forward simulating
data = load("aps_kinova_nmt_barr_dondozo_small_cout.mat");
aps = data.aps;
% aps is a column vector whose elements are q1, q2, q1dot, q2dot
aps_helper = reshape( aps, N-1, NB * 2 );
% note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
x = [ xf'; aps_helper; x0' ];

%% Get xdot for the nodes
chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
D = chebdiff(chebnodes,N); %% this is used to compute the first derivative
D2 = D^2; %% use this to compute the second derivative
% 
xd = D * x;
xdd =  D2 * x;
%%
figure; 
hold on;
for ii = 1 : 2 * NB
    subplot(2,NB,ii); 
    plot( t, q_mat * chebinterp(x(:,ii)));
end
hold off;

%%
% figure;
% plot( t, q_mat * chebinterp(x(:, NB + 1))); hold on;
% plot( t, q_mat * chebinterp(xd(:, 1)));
%% control extraction and forward simulation
X_t = zeros(2*NB, numel(t));
Xd_t = zeros(2*NB, numel(t));
Xdd_t = zeros(2*NB, numel(t));

U_real = zeros(NB, numel(t));
U_all = zeros(2*NB, numel(t));

fprintf("Started interpolating cheby thing.\n");
for ii = 1 : 2 * NB
    X_t( ii, : ) = q_mat * chebinterp( x( :, ii ) );
    Xd_t( ii, : ) = q_mat * chebinterp( xd( :, ii ) );
    Xdd_t(ii, :) = q_mat * chebinterp( xdd(:, ii));
end
fprintf("Finished interpolating cheby thing.\n");
%% extract control
% fprintf("\nStarted extracting control\n");
% for ii = 1 : numel(t)
%     curr_x = X_t(:, ii);    
%     curr_xd = Xd_t(:, ii);
%     [u_all, u_real] = extract_point_control_pino(curr_x, curr_xd, which(urdf_fn));
%     U_real(:, ii) = u_real;
%     U_all(:, ii) = u_all;
% end
% 
% fprintf("Finished extracting control\n");

%% extract controls using rnea (inverse dynamics from pinocchio)
fprintf("\nStarted extracting control using rnea\n");
tau_pinocchio = differentiate_rnea_mex(which(urdf_fn), X_t(1 : NB, :), Xd_t(1 : NB, :), Xd_t(NB+1 : 2 *NB, :));
% for ii = 1 : numel(t)
%     % curr_x = X_t(:, ii);    
%     % curr_xd = Xd_t(:, ii);
%     q = X_t(1 : NB, ii);
%     qd = Xd_t(1 : NB, ii);
%     qdd = Xd_t(NB+1 : 2 *NB, :);
%     tau_pinocchio(1 : NB, ii) = differentiate_rnea_mex(which(urdf_fn), q, qd, qdd);
% end

fprintf("Finished extracting control using rnea \n");
% tau_pinocchio = differentiate_rnea_mex(urdf_filename, q, qd, qdd);

%% forward simulation
% using control extraction from the paper
% lam_func = @(tau, x) ode_fwd_integrate(tau, x, U_real, t, urdf_fn);

% using rnea for control extracdtion
% lam_func = @(tau, x) ode_fwd_integrate(tau, x, tau_pinocchio, t, urdf_fn);

% using rnea for control extraction and a spline to approx the controls
pp_spline = spline(t, tau_pinocchio);
lam_func = @(tau, x) ode_fwd_int_spline(tau, x, urdf_fn, pp_spline);

options = odeset('RelTol', 1e-20, 'AbsTol', 1e-20);
fprintf("Started ode15s \n ");
[t_fwd, X_ode_fwd] = ode15s(lam_func, t, x0, options);
fprintf("Finished ode15s \n ");


%% plot forward simulation vs ps solution
figure; 
hold on;
for ii = 1 : 2 * NB
    subplot(2,NB,ii); 
    plot( t, q_mat * chebinterp(x(:,ii))); hold on;
    plot(t, X_ode_fwd(:, ii))
end
hold off;











