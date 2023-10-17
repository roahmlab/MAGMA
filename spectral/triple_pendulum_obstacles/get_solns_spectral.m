% THIS IS HARD CODED FOR THE DOUBLE PENDULUM
function [t_sol, x_fwd, x_spe, U_full] = get_solns_spectral(dt, x0, xf, sol, Int_optcoeffs, x_optcoeffs,...
    Int_bccoeffs, x_bccoeffs, Int_all, N, NB, mass_func, cor_func, gravity_func, options)
    % t_sol: associated with the solution
    % x_fwd(:, 1) joint 1 for all time t_sol, obtained by forward simulating
    % x_spe(:, 1) joint 1 for all time t_sol, obtained by solving the system of odes
    N_qd = N + 3; % number of chebyshev coefficients in x3 and x4 that are q1dot and q2dot
    N_q = N + 4; % number of chebyshev coefficients in x1 and x2 which are q1 and q2
    t = (-1 : dt : 1)';
    x0_q1 = x0(1 : 2 : end);
    xf_q1 = xf(1 : 2 : end);
    x0_q2 = x0(2 : 2 : end);
    xf_q2 = xf(2 : 2 : end);
    x0_q3 = x0(3 : 3 : end);
    xf_q3 = xf(3 : 3 : end);

    
[ coeffs_q1, q1 ] = chebcoeffint( sol(end, 1 : N)', x0_q1, xf_q1, t, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );
[ coeffs_q2, q2 ] = chebcoeffint( sol(end, N+1 : 2*N)', x0_q2, xf_q2, t, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );
[ coeffs_q3, q3 ] = chebcoeffint( sol(end, N+1 : 2*N)', x0_q3, xf_q3, t, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );

coeffs_q1_d = coeffs_q1(2 : end);
coeffs_q2_d = coeffs_q2(2 : end);
coeffs_q3_d = coeffs_q3(2 : end);

    q1_d = cos( acos(t) * [0:N_qd-1] ) * coeffs_q1_d;
    q2_d = cos( acos(t) * [0:N_qd-1] ) * coeffs_q2_d;
    q3_d = cos( acos(t) * [0:N_qd-1] ) * coeffs_q3_d;

    nx = 2 * NB;
    U_full = extract_controls( [q1 q2 q3 q1_d q2_d q3_d]', round( 2/dt ) + 1, t, 1, 1, 9.8, nx, ...
        @mass_func, @cor_func, @gravity_func);
        u = U_full(NB+1 : end, :);
    ode_func = @(tau, x) pendulum_dynamics(tau, x, u, t, 1, 1, @mass_func, @cor_func, @gravity_func);
    [t_sol, x_fwd] = ode15s(ode_func, t, x0, options);

    x_spe = [q1, q2, q3, q1_d, q2_d, q3_d];
end