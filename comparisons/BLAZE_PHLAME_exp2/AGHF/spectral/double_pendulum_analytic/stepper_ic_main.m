% We use the spectral method to solve the AGHF with a variation.
% We solve for the coefficient multiple times. We start
% with N0 coefficients and then use the coefficient solutions
% to solve for N0+step coefficients. And then idem.
NB = 2;
x0 = [pi; 0; 0; 0]; % initial angle and velocity at t = -1
xf = [pi/2; 0; 0; 0]; % final angle at t = 1;
ini_N = 15;
step_N = 1;
max_N = 20;
g_v = 9.81;
m_v = 1;
l_v = 1;
s_max = 1.0;
dt = 1e-3;
s_span = [0, s_max];
curr_coeffs = zeros(ini_N*NB, 1); % first N coefficients correspond to q1, last N to q2
options = odeset('RelTol', 1e-4, 'AbsTol', 1e-4);

for curr_N = ini_N : step_N : max_N
    [sol, coeffs, t, Int_optcoeffs, Int_all, x_optcoeffs, Int_bccoeffs, x_bccoeffs] = run_double_pendulum_faster(curr_N, dt, g_v, l_v, NB, x0, xf, s_span, curr_coeffs, options);
    coeffs_q1 = coeffs(5 : curr_N + 4);
    coeffs_q2 = coeffs( curr_N + 4 + 1 + 4 : 2 * (curr_N+4));
    curr_coeffs = [coeffs_q1; zeros(step_N, 1); coeffs_q2; zeros(step_N,1)];
end
N = curr_N;
N_qd = N + 3; % number of chebyshev coefficients in x3 and x4 that are q1dot and q2dot
N_q = N + 4; % number of chebyshev coefficients in x1 and x2 which are q1 and q2
%% Plotting
x0
xf
x0_q1 = x0(1 : 2 : end);
xf_q1 = xf(1 : 2 : end);
x0_q2 = x0(2 : 2 : end);
xf_q2 = xf(2 : 2 : end);

[ coeffs_q1, q1 ] = chebcoeffint( sol(end, 1 : N)', x0_q1, xf_q1, t, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );
[ coeffs_q2, q2 ] = chebcoeffint( sol(end, N+1 : 2*N)', x0_q2, xf_q2, t, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );
coeffs_q1_d = coeffs_q1(2:end);
coeffs_q2_d = coeffs_q2(2:end);
q1_d = cos( acos(t) * [0:N_qd-1] ) * coeffs_q1_d;
q2_d = cos( acos(t) * [0:N_qd-1] ) * coeffs_q2_d;
nx = 2*NB;
U_full = extract_controls( [q1 q2 q1_d q2_d]', 2/dt + 1, t, 1, 1, 9.8, nx, ...
    @mass_func, @cor_func, @gravity_func);
    u = U_full(NB+1 : end, :);
ode_func = @(tau, x) pendulum_dynamics(tau, x, u, t, 1, 1, @mass_func, @cor_func, @gravity_func);
    [t_sol, x_fwd] = ode45(ode_func, t, x0, options);
% actual plotting
figure();
subplot(2, 2, 1);
plot(t, x_fwd(:, 1)); hold on;
plot(t, q1);
title('q1');
legend('pde solution', 'fwd simulation');

subplot(2, 2, 2);
plot(t, x_fwd(:, 2)); hold on;
plot(t, q2);
title('q2');
legend('pde solution', 'fwd simulation');

subplot(2, 2, 3);
plot(t, x_fwd(:, 3)); hold on;
plot(t, q1_d);
title('q1 dot');
legend('pde solution', 'fwd simulation');

subplot(2, 2, 4);
plot(t, x_fwd(:, 4)); hold on;
plot(t, q2_d);
title('q2 dot');
legend('pde solution', 'fwd simulation');