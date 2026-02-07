clear all; clc; close all;

x0 = [ -pi/2; 0]; % Initial state at t = -1;
% xf = [ pi/2; 0]; % Final state at t = 1;
xf = [-0.5988, 1.9228];
g_v = 9.81;
m_v = 1;
l_v = 1;
NB = 1;
Nact = 1;

s_max =1;
n_nodes = 5;
chebnodes = n_nodes;
s_span = [0, s_max];
N = n_nodes;

curr_coeffs = zeros(N*NB, 1); % first N coefficients correspond to q1, last N to q2
options = odeset('RelTol', 1e-4, 'AbsTol', 1e-4);
u_max = 100;

[sol, coeffs, t, Int_optcoeffs, Int_all, ...
    x_optcoeffs, Int_bccoeffs, x_bccoeffs, t_solve, dnt_ex] = ...
    run_single_pendulum_faster(N, chebnodes, g_v, l_v, NB, x0, xf, ...
    s_span, curr_coeffs, options, @N_w_control, u_max, @barr_func, @get_u_real);
t_solve

dt = 1e-2;
t = -1 : dt : 1;
dnt_mat = apply_func_to_vector(dnt_ex, t);

[t_sol, x_fwd, x_spe, u, u_extract_sym] = get_solns_spectral_new(dt, x0, xf, sol, ...
    Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all,...
    N, NB, @mass_func, @cor_func, @gravity_func, options, dnt_mat, Nact, ...
    l_v, m_v, @get_u_real);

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

% verify that the extracted controls u
% and apply get_u_real yield the same

figure()
plot(t_sol, u);
hold on;
plot(t_sol, u_extract_sym);
legend('new extract', 'symbolic extract(used inside the ode)')
dt_ch = pi / chebnodes;
t_ch = cos( ( 2 * (1:chebnodes)' - 1)/(2*chebnodes)* pi);
xline(t_ch);
grid on;






























