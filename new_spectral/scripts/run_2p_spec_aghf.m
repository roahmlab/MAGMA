clear;
clc;
close all;

import spectral.solve_pendulum
import aghf.sym_generated.barr_2p
import aghf.sym_generated.barr_control_2p
import aghf.sym_generated.barr_states_2p
import aghf.sym_generated.get_u_real_2p
import aghf.sym_generated.N_2p_control_state_cons


x0 = [pi; 0; 0; 0]; % initial angle and velocity at t = -1
% xf = [5.6987; 0.1849; 4.2089; -1.7886];
xf = [    5.2346    0.7520   -3.6478    1.9769];
g_v = 9.81;
m_v = 1;
l_v = 1;
NB = 2;
Nact = 2;
s_max = 1;
n_nodes = 10;
chebnodes = n_nodes;
s_span = [0, s_max];
N = n_nodes;
init_coeffs = zeros(N*NB, 1); % first N coefficients correspond to q1, last N to q2
u_max_mag = inf;
u_max = [u_max_mag; u_max_mag];
x_max_mag = inf;
x_max = x_max_mag * ones(2*NB, 1);
options_int = odeset('RelTol', 1e-8, 'AbsTol', 1e-8);
N_func = @N_2p_control_state_cons;
barr_func = @barr_2p;
get_u_real = @get_u_real_2p;
barr_func_control = @barr_control_2p;
barr_func_states = @barr_states_2p;


[t_solve, sol, coeffs_mat] = solve_pendulum(N, chebnodes, NB, x0, xf, N_func, u_max, ...
    barr_func, get_u_real, barr_func_control, barr_func_states, x_max, s_span, ...
    options_int, init_coeffs);