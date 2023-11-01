% N_w_control

clear; clc; close all;
% c_obs = [-0.5; 0.25];
% r_obs = 0.1;
% R_obs = 0.3;

% N_w_control
% N_w_control(q1,q2,qd1,qd2,qdd1,qdd2,qddd1,qddd2,u_max1,u_max2)

x0 = [pi; 0; 0; 0]; % initial angle and velocity at t = -1
% xf = [5.6987; 0.1849; 4.2089; -1.7886];
xf = [    5.2346    0.7520   -3.6478    1.9769];
g_v = 9.81;
m_v = 1;
l_v = 1;
NB = 2;
Nact = 2;
s_max = 1;
n_nodes = 6;
chebnodes = n_nodes;
s_span = [0, s_max];
N = n_nodes;
curr_coeffs = zeros(N*NB, 1); % first N coefficients correspond to q1, last N to q2
u_max_mag = inf;
u_max = [u_max_mag; u_max_mag];
x_max_mag = inf;
x_max = x_max_mag * ones(2*NB, 1);
options = odeset('RelTol', 1e-8, 'AbsTol', 1e-8);
[sol, coeffs, t, Int_optcoeffs, Int_all, ...
    x_optcoeffs, Int_bccoeffs, x_bccoeffs, t_solve, ...
    dnt_ex, dntt_ex] = ...
    run_double_pendulum_faster(N, chebnodes, g_v, l_v, NB, x0, xf, ...
    s_span, curr_coeffs, options, @N_w_control_state, u_max, @barr_func, @get_u_real, ...
     @barr_func_control, @barr_func_states, x_max);
t_solve

%% get the solution
dt_soln = 1e-5;
options_soln = odeset('RelTol', 1e-4, 'AbsTol', 1e-4);

[t_sol, x_fwd, x_spe, u, u_extracted_sym] = ...
    get_solns_spectral_new(dt_soln, x0, xf, sol, Int_optcoeffs, x_optcoeffs,...
    Int_bccoeffs, x_bccoeffs, Int_all, N, NB, @mass_func, @cor_func, @gravity_func, options_soln, ...
    dnt_ex, dntt_ex, Nact, l_v, m_v, @get_u_real);

%% Plot the aghf solution for each joint
figure();
subplot(2, 2, 1);
plot(t_sol, x_fwd(:, 1)); hold on;
plot(t_sol, x_spe(:, 1));
title('q1');
legend('fwd solution', 'pde simulation');

subplot(2, 2, 2);
plot(t_sol, x_fwd(:, 2)); hold on;
plot(t_sol, x_spe(:, 2));
title('q2');
legend('fwd solution', 'pde simulation');

subplot(2, 2, 3);
plot(t_sol, x_fwd(:, 3)); hold on;
plot(t_sol, x_spe(:, 3));
title('q1 dot');
legend('fwd solution', 'pde simulation');

subplot(2, 2, 4);
plot(t_sol, x_fwd(:, 4)); hold on;
plot(t_sol, x_spe(:, 4));
title('q2 dot');
legend('fwd solution', 'pde simulation');


%% Controls
norm(u.'-u_extracted_sym)

figure()
plot(t_sol, u(1, :));
hold on;
plot(t_sol, u(2, :));
legend('u1', 'u2');
dt_ch = pi / chebnodes;
t_ch = cos( ( 2 * (1:chebnodes)' - 1)/(2*chebnodes)* pi);
xline(t_ch);
grid on;








