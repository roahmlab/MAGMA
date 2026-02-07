clear;
clc;
close all;

x0 = [pi; 0]; % initial angle and velocity at t = -1
% xf = [5.6987; 0.1849; 4.2089; -1.7886];
xf = [    5.2346    0.7520   ];
g_v = 9.81;
m_v = 1;
l_v = 1;
NB = 1;
Nact = 1;
s_max = 1;
% s_max = 1e-15;
n_nodes = 6;
chebnodes = 6;
% chebnodes = n_nodes;

s_span = [0, s_max];
N = n_nodes;
init_coeffs = zeros(N*NB, 1); % first N coefficients correspond to 
                              % q1, last N to q2
% u_max_mag = 100;
% u_max = [u_max_mag; u_max_mag];
u_max = [];
% x_max_mag = 5;
% x_max = x_max_mag * ones(2*NB, 1);
x_max = [];
options_int = odeset('RelTol', 1e-8, 'AbsTol', 1e-8);
N_func = @aghf.sym_generated.N_1p; 
barr_func = [];
% get_u_real = @get_u_real_1p;
get_u_real = @aghf.sym_generated.get_u_real_1p;
barr_func_control = [];
barr_func_states = [];

mass_func = @dynamics.sym_dynamics.sym_generated.D_1link_Ac_sg;
cor_func = @dynamics.sym_dynamics.sym_generated.C_1link_Ac_sg;
gravity_func = @dynamics.sym_dynamics.sym_generated.G_1link_Ac_sg;

% get_lagr(q, qd, qdd, mass_func, cor_func, gravity_func, l_v, m_v)
lam_lagr = @(q, qd, qdd) get_lagr(q, qd, qdd, mass_func, cor_func, ...
    gravity_func, l_v, m_v);

%%
[t_solve, sol, coeffs_mat,...
    int_opt_coeffs_func, poly_opt_func, Int_bccoeffs, x_bccoeffs, ...
    cheby_basis_func, dtt_cheby_func, dt_cheby_func, int_cheby_func] = ...
    spectral.solve_pendulum(N, chebnodes, NB, x0, xf, N_func, u_max, ...
        barr_func, get_u_real, barr_func_control, barr_func_states, ...
        x_max, s_span, options_int, init_coeffs, lam_lagr);

%%
dt_int = 1e-3;
[Q_mat, Qd_mat, Qdd_mat, Qddd_mat, t_int] = ...
    spectral.get_solns_spectral(N, NB, dt_int, x0, xf, dt_cheby_func, sol, ...
    int_opt_coeffs_func, poly_opt_func, Int_bccoeffs, x_bccoeffs, int_cheby_func, ...
    cheby_basis_func, dtt_cheby_func);

u_real = spectral.call_get_u_real(get_u_real, Q_mat, Qd_mat, Qdd_mat, NB);

%%
ode_func = @(tau, x) dynamics.pendulum_dynamics(tau, x, ...
    u_real.', t_int, m_v, l_v, mass_func, cor_func, gravity_func);
options_soln = odeset('RelTol', 1e-4, 'AbsTol', 1e-4);
[t_sol, x_fwd] = ode15s(ode_func, t_int, x0, options_soln);

%% plotting
figure();
plot(t_sol, x_fwd(:, 1:2)); hold on;
plot(t_sol, Q_mat);
title("q and qd");

% figure();
% plot(t_sol, x_fwd(:, 3:4)); hold on;
% plot(t_sol, Qd_mat);
% title("qd")


%% Helper functions ( will reorganize later )
function L = get_lagr(q, qd, qdd, mass_func, cor_func, gravity_func, l_v, m_v)
    % this code assumes a fully actuated system
    n = length(q);
    M_matrix = mass_func(m_v, l_v, q);
    C = cor_func(m_v, l_v, q, qd);
    g = gravity_func(m_v, l_v, q); %gravity vector
    F_bar_inv = blkdiag(eye(n), M_matrix);

    % x2 = qd;
    % x1 = q;
    % F_d = [x2; (-g_v / l_v) * cos(x1)];
    F_d = [qd; M_matrix \ (-C * qd - g)];
    k_value = 1e100;
    D = diag([k_value * ones(2*n - n, 1); ones(n, 1)]);
    % D = diag([1e100; 1e100; 1; 1]);
    G = F_bar_inv' * D * F_bar_inv;

    xd = [ qd; qdd ];

    L = 0.5 * ( xd - F_d )' * G * ( xd - F_d );
end
