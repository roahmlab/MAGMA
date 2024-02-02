%% Assumes we are in the pseudo_spectral folder
clear all;
% clc;
% close all;

addpath("extract_controls");
addpath(genpath("/home/cesarramos/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio"));
addpath('/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/pendulums');
addpath('/home/cesarramos/repos/AGHF/pseudo_spectral/cheb_helper_functions');
%%
FP_URDF = which('pen-4.urdf');
FP_MAT = "/home/cesarramos/repos/AGHF/pseudo_spectral/pendulums_experiments/data/debug_4link_opt_aps_ignoring_boundaries_psaghf_tuned_large_tolerances_1_e_min_4.mat";

raw_data = load(FP_MAT);
x0 = double(raw_data.x0);
xf = double(raw_data.xf);
D = double(raw_data.D);
sol = double(raw_data.sol);
N = double(raw_data.N);
NB = double(raw_data.NB);
aps = double(sol(end, :));
% aps is a column vector whose elements are q1, q2, q1dot, q2dot
aps_helper = reshape( aps, N-1, NB * 2 );
% note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
x = [ xf'; aps_helper; x0' ];

dt = 1e-4;
t = (-1:dt:1)';
syms r % time
syms c [N, 1] %
% these are all the integrals, note we are including the integration
% constant as well to make the mat function easy to use
q = matlabFunction(chebyshevT([ 0 : N ], r));
q_mat = apply_func_to_vector(q, t);

chebnodes = (cos( pi * (0:N)/N))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
% D = chebdiff(chebnodes,N); %% this is used to compute the first derivative
% 
xd = D * x;
s_span = raw_data.s_span;

t_new = [-1 1];
lam_func = @(tau, y) ode_fwd_integrate_ana_u(tau, y, x, xd, q, t, FP_URDF);
options = odeset('RelTol', 1e-5, 'AbsTol', 1e-5);
fprintf("Started ode45 \n ");
[t_fwd, X_ode_fwd] = ode45(lam_func, t_new, x0, options);
fprintf("Finished ode45 \n ");

aps = sol(800,:);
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
X_spec_t = zeros(2*NB,length(t));
Xd_spec_t = zeros(2*NB,length(t));
%% Extract control inputs
q_mat_i = apply_func_to_vector(q, t);
for ii = 1 : 2 * NB
    X_spec_t( ii, : ) = q_mat_i * chebinterp( x( :, ii ) );
    Xd_spec_t( ii, : ) = q_mat_i * chebinterp( xd( :, ii ) );
end

tau_rnea = differentiate_rnea_mex(which(FP_URDF),X_spec_t(1:NB,:),X_spec_t(NB+1:2*NB,:),Xd_spec_t(NB+1:2*NB,:));

sum( sum(tau_rnea.^2,1).*dt)



%% Plot fwd and solution

figure; 
hold on;
for ii = 1 : 2 * NB
    subplot(2,NB,ii); 
    plot( t, q_mat * chebinterp(x(:,ii)),'r'); hold on;
    plot(t_fwd, X_ode_fwd(:, ii),'g'); hold on
    % plot(t_ID_fwd,X_ID_ode_fwd(:,ii),'b')
    legend('AGHF solution','AGHF control extraction Fwd sim','ID controller Fwd sim')
end
hold off;


