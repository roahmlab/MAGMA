% Testing run_stepper_basis for the triple pendulum
% 09/10/2023
clear; clc; close all;

log_file = "test.txt";
diary(log_file);
NB = 3;
x0 = [0; 0; 0; 0; 0; 0]; % initial angle and velocity at t = -1
xf = [pi/2; 0; 0; 0; 0; 0]; % final angle at t = 1;
ini_N = 3;
step_N = 1;
max_N = 4;
g_v = 9.81;
m_v = 1;
l_v = 1;
s_max = 0.0001;
dt = 1e-3;
ode_options = odeset('RelTol', 1e-4, 'AbsTol', 1e-4);

[sol, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all, t, timing_matrix, ...
    q_matrix, x_fwd_matrix, N_vec] = ...
    run_stepper_basis(NB, x0, xf, ini_N, step_N, max_N, g_v, l_v, s_max, dt, ode_options);

% Plotting from q_matrix and x_fwd_matrix
%% x_fwd [q1; q2; q3; q1d; q2d; q3d], same for q_matrix
plot_from_matrices(NB, q_matrix, x_fwd_matrix, t, 1, N_vec, true);
diary off;

% %% Extracting data for plotting
% N = max_N;
% N_qd = N + 3; % number of chebyshev coefficients in x3 and x4 that are q1dot and q2dot
% N_q = N + 4; % number of chebyshev coefficients in x1 and x2 which are q1 and q2
% x0_q1 = x0(1 : 2 : end);
% xf_q1 = xf(1 : 2 : end);
% x0_q2 = x0(2 : 2 : end);
% xf_q2 = xf(2 : 2 : end);
% x0_q3 = x0(3 : 3 : end);
% xf_q3 = xf(3 : 3 : end);

% [ coeffs_q1, q1 ] = chebcoeffint( sol(end, 1 : N)', x0_q1, xf_q1, t, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );
% [ coeffs_q2, q2 ] = chebcoeffint( sol(end, N+1 : 2*N)', x0_q2, xf_q2, t, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );
% [ coeffs_q3, q3 ] = chebcoeffint( sol(end, 2*N+1 : 3*N)', x0_q3, xf_q3, t, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );

% coeffs_q1_d = coeffs_q1(2:end);
% coeffs_q2_d = coeffs_q2(2:end);
% coeffs_q3_d = coeffs_q3(2:end);

% q1_d = cos( acos(t) * [0:N_qd-1] ) * coeffs_q1_d;
% q2_d = cos( acos(t) * [0:N_qd-1] ) * coeffs_q2_d;
% q3_d = cos( acos(t) * [0:N_qd-1] ) * coeffs_q3_d;

% nx = 2*NB;
% U_full = extract_controls( [q1 q2 q3 q1_d q2_d q3_d]', 2/dt + 1, t, 1, 1, 9.8, nx, ...
%     @mass_func, @cor_func, @gravity_func);
%     u = U_full(NB+1 : end, :);
% ode_func = @(tau, x) pendulum_dynamics(tau, x, u, t, 1, 1, @mass_func, @cor_func, @gravity_func);
% [t_sol, x_fwd] = ode45(ode_func, t, x0, ode_options);

% %% Plotting2
% figure();
% subplot(2, 3, 1);
% plot(t, x_fwd(:, 1)); hold on;
% plot(t, q1);
% title('q1');
% legend('fwd solution', 'pde simulation');

% subplot(2, 3, 2);
% plot(t, x_fwd(:, 2)); hold on;
% plot(t, q2);
% title('q2');
% legend('fwd solution', 'pde simulation');

% subplot(2, 3, 3);
% plot(t, x_fwd(:, 3)); hold on;
% plot(t, q3);
% title('q3');
% legend('fwd solution', 'pde simulation');


% subplot(2, 3, 4);
% plot(t, x_fwd(:, 4)); hold on;
% plot(t, q1_d);
% title('q1 dot');
% legend('fwd solution', 'pde simulation');

% subplot(2, 3, 5);
% plot(t, x_fwd(:, 5)); hold on;
% plot(t, q2_d);
% title('q2 dot');
% legend('fwd solution', 'pde simulation');

% subplot(2, 3, 6);
% plot(t, x_fwd(:, 6)); hold on;
% plot(t, q3_d);
% title('q3 dot');
% legend('fwd solution', 'pde simulation');