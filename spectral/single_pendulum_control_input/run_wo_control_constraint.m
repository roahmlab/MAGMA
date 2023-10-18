clear; clc; close all;

x0 = [ -pi/2; 0]; % Initial state at t = -1;
xf = [ pi/2; 0]; % Final state at t = 1;
g_v = 9.81;
m_v = 1;
l_v = 1;
NB = 1;

s_max = 1;
chebnodes = 3;
s_span = [0, s_max];
N = 10;
curr_coeffs = zeros(N*NB, 1); % first N coefficients correspond to q1, last N to q2
options = odeset('RelTol', 1e-4, 'AbsTol', 1e-4);
[sol, coeffs, t, Int_optcoeffs, Int_all, ...
    x_optcoeffs, Int_bccoeffs, x_bccoeffs, t_solve] = ...
    run_single_pendulum_faster(N, chebnodes, g_v, l_v, NB, x0, xf, ...
    s_span, curr_coeffs, options, @N_func, [], [], []);
t_solve

%% simpler way to extract the controls

% generate q1, q1d, q1dd using the chebyshev coeff and the basis
% pass that through the control extraction formula


%% get the solution
dt_soln = 1e-5;
options_soln = odeset('RelTol', 1e-4, 'AbsTol', 1e-4);
[t_sol, x_fwd, x_spe, U_full] = get_solns_spectral(dt_soln, x0, xf, sol, Int_optcoeffs, x_optcoeffs,...
    Int_bccoeffs, x_bccoeffs, Int_all, N, NB, @mass_func, @cor_func, @gravity_func, options_soln);

figure();
subplot(2, 1, 1);
plot(t_sol, x_fwd(:, 1)); hold on;
plot(t_sol, x_spe(:, 1));
title('q1');
legend('fwd solution', 'pde simulation');

subplot(2, 1, 2);
plot(t_sol, x_fwd(:, 2)); hold on;
plot(t_sol, x_spe(:, 2));
title('q1 dot');
legend('fwd solution', 'pde simulation');