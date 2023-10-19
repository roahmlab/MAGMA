% THIS IS HARD CODED FOR THE SINGLE PENDULUM
function [t_sol, x_fwd, x_spe, u, u_extract_sym] = get_solns_spectral_new(dt, x0, xf, sol, ...
    Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all,...
    N, NB, mass_func, cor_func, gravity_func, options, dnt_mat, Nact, ...
    l_v, m_v, get_u_real)

    % t_sol: associated with the solution
    % x_fwd(:, 1) joint 1 for all time t_sol, obtained by forward simulating
    % x_spe(:, 1) joint 1 for all time t_sol, obtained by solving the system of odes
    N_qd = N + 3; % number of chebyshev coefficients in x3 and x4 that are q1dot and q2dot
    N_q = N + 4; % number of chebyshev coefficients in x1 and x2 which are q1 and q2
    t = (-1 : dt : 1)';
    x0_q1 = x0(1 : end);
    xf_q1 = xf(1 : end);

    [ coeffs_q1, q1 ] = chebcoeffint( sol(end, 1 : N)', x0_q1, xf_q1, t, ...
        Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );
    
    coeffs_q1_d = coeffs_q1(2:end);
    q1_d = cos( acos(t) * [0:N_qd-1] ) * coeffs_q1_d;
    q1_dd = dnt_mat * coeffs_q1_d;
    u = extract_controls_new(q1, q1_d, q1_dd, mass_func, ...
        cor_func, gravity_func, l_v, m_v, Nact, NB);
    u_extract_sym = get_u_real(q1, [], q1_dd, []);
    ode_func = @(tau, x) pendulum_dynamics(tau, x, u, t, 1, 1, @mass_func, @cor_func, @gravity_func);
    [t_sol, x_fwd] = ode15s(ode_func, t, x0, options); % change this to ODE45?

    x_spe = [q1, q1_d];    
end