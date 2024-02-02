% Load a n-link (single for now) pendulum from croco
% Load X, U
% Load urdf 
% 1. fwd simulate just using the extracted control and see if it matches with
%    the solution
% 2. fwd simulate with a simple Proportional controller

% We will first try the 4 link pendulum

%% Assumes we are in the pseudo_spectral folder
clear all;
clc;
% close all;

addpath("extract_controls");
addpath(genpath("/home/cesarramos/repos/AGHF/AGHF_pinnochio/differentiate/pinocchio"));
addpath('/home/cesarramos/repos/AGHF/AGHF_comparisons/urdfs/pendulums');
%%
% FP_PICKLE = "/pendulum_experiments/data/ps-aghf_n-links=4-trail=2-dt=0.01.pkl";
FP_URDF = which('pen-4.urdf');
FP_MAT = "/home/cesarramos/repos/AGHF/pseudo_spectral/pendulums_experiments/data/ps-aghf_n-links=4-trail=2-dt=0.01.mat";

raw_data = load(FP_MAT);
X = raw_data.data.X;
U = raw_data.data.U;
dt = raw_data.data.dt;
t_final = 2.0;
p_pos = 25; % proportional gain
p_vel = 5;

time_u = 0 : dt : t_final-dt;
time_simul = 0: dt: t_final;
% lam_ode = @(t, x) ode_fwd_integrate(t, x, U.', time_u, FP_URDF);
lam_ode = @(t, x) ode_fwd_integrate_tracking(t, x, U.', time_u, FP_URDF, X, time_simul, p_pos, p_vel);

x0 = X(1, :).';
[t_fwd, x_fwd] = ode45(lam_ode, time_simul, x0);

%% Plot fwd and solution
NB = size(X, 2) / 2;

figure;
for ii = 1 : 2*NB
    subplot(2, NB, ii);
    plot(t_fwd, x_fwd(:, ii));  
    hold on;
    plot(t_fwd, X(:, ii))
end





