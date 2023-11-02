clear;
clc;
close all;

import spectral.solve_pendulum
import aghf.sym_generated.barr_2p
import aghf.sym_generated.barr_control_2p
import aghf.sym_generated.barr_states_2p
import aghf.sym_generated.get_u_real_2p
import aghf.sym_generated.N_2p_control_state_cons
import spectral.get_solns_spectral
import dynamics.sym_dynamics.sym_generated.D_2link_Ac_sg
import dynamics.sym_dynamics.sym_generated.C_2link_Ac_sg
import dynamics.sym_dynamics.sym_generated.G_2link_Ac_sg
import dynamics.pendulum_dynamics
%%
x0 = [pi; 0; 0; 0]; % initial angle and velocity at t = -1
% xf = [5.6987; 0.1849; 4.2089; -1.7886];
xf = [    5.2346    0.7520   -3.6478    1.9769];
g_v = 9.81;
m_v = 1;
l_v = 1;
NB = 2;
Nact = 2;
s_max = 1;
% s_max = 1e-15;
n_nodes = 10;
chebnodes = 10;
% chebnodes = n_nodes;
s_span = [0, s_max];
N = n_nodes;
init_coeffs = zeros(N*NB, 1); % first N coefficients correspond to q1, last N to q2
u_max_mag = inf;
u_max = [u_max_mag; u_max_mag];
x_max_mag = 5;
x_max = x_max_mag * ones(2*NB, 1);
options_int = odeset('RelTol', 1e-8, 'AbsTol', 1e-8);
N_func = @N_2p_control_state_cons; 
barr_func = @barr_2p;
get_u_real = @get_u_real_2p;
barr_func_control = @barr_control_2p;
barr_func_states = @barr_states_2p;

mass_func = @D_2link_Ac_sg;
cor_func = @C_2link_Ac_sg;
gravity_func = @G_2link_Ac_sg;

[t_solve, sol, coeffs_mat,...
    int_opt_coeffs_func, poly_opt_func, Int_bccoeffs, x_bccoeffs, ...
    cheby_basis_func, dtt_cheby_func, dt_cheby_func, int_cheby_func] = ...
    solve_pendulum(N, chebnodes, NB, x0, xf, N_func, u_max, ...
        barr_func, get_u_real, barr_func_control, barr_func_states, x_max, s_span, ...
        options_int, init_coeffs);

dt_int = 1e-3;
[Q_mat, Qd_mat, Qdd_mat, Qddd_mat, t_int] = get_solns_spectral(N, NB, dt_int, x0, xf, dt_cheby_func, sol, ...
    int_opt_coeffs_func, poly_opt_func, Int_bccoeffs, x_bccoeffs, int_cheby_func, ...
    cheby_basis_func, dtt_cheby_func);

u_real = spectral.call_get_u_real(get_u_real, Q_mat, Qd_mat, Qdd_mat, NB);

%%
ode_func = @(tau, x) pendulum_dynamics(tau, x, u_real.', t_int, m_v, l_v, ...
    mass_func, cor_func, gravity_func);
options_soln = odeset('RelTol', 1e-4, 'AbsTol', 1e-4);
[t_sol, x_fwd] = ode15s(ode_func, t_int, x0, options_soln);

%% plotting
figure();
plot(t_sol, x_fwd(:, 1:2)); hold on;
plot(t_sol, Q_mat);
title("q");
figure();
plot(t_sol, x_fwd(:, 3:4)); hold on;
plot(t_sol, Qd_mat);
title("qd")


%%
n_eval = spectral.call_N_func(N_func, Q_mat, Qd_mat, Qdd_mat, Qddd_mat, ...
    u_max, x_max, NB);












