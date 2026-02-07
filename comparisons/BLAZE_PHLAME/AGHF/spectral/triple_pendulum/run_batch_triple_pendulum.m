function [sol, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all, t, timing_matrix, x_pde_matrix, x_fwd_matrix, N_vec] = ...
    run_batch_triple_pendulum(NB, x0, xf, ini_N, step_N, max_N, g_v, l_v, s_max, dt, ode_options)
    s_span = [0, s_max];
    curr_coeffs = zeros(ini_N*NB, 1); % first N coefficients correspond to q1, last N to q2
    timing_matrix = [];
    t = (-1 : dt : 1)';
    x_pde_matrix = zeros( length(t), NB*2, max_N - ini_N + 1 ); % to store all the results
    x_fwd_matrix = zeros( length(t), NB*2, max_N - ini_N + 1 );
    N_vec = ini_N : step_N : max_N; % stores the number of basis functions per run
    x0_q1 = x0(1 : 2 : end);
    xf_q1 = xf(1 : 2 : end);
    x0_q2 = x0(2 : 2 : end);
    xf_q2 = xf(2 : 2 : end);
    x0_q3 = x0(3 : 3 : end);
    xf_q3 = xf(3 : 3 : end);
    
    idx_N = 1;
    for curr_N = ini_N : step_N : max_N
        [sol, coeffs, t, Int_optcoeffs, Int_all, x_optcoeffs, Int_bccoeffs, x_bccoeffs, t_solve] = ...
            run_triple_pendulum(curr_N, dt, g_v, l_v, NB, x0, xf, s_span, curr_coeffs, ode_options, t);
    
        coeffs_q1 = coeffs( 5 : curr_N + 4 );
        coeffs_q2 = coeffs( curr_N + 4 + 1 + 4 : 2 * ( curr_N + 4 ) );
        coeffs_q3 = coeffs( 2 * ( curr_N + 4 ) + 1 + 4 : 3 * ( curr_N + 4 ) );
        curr_coeffs = [coeffs_q1; zeros(step_N, 1); coeffs_q2; zeros(step_N,1); coeffs_q3; zeros(step_N,1)] * 0;
        timing_matrix = [timing_matrix; t_solve];
        fprintf("Took to solve %f\n", t_solve);
    
        % extract information for plotting later
        N = curr_N;
        N_qd = N + 3; % number of chebyshev coefficients in x3 and x4 that are q1dot and q2dot
        N_q = N + 4; % number of chebyshev coefficients in x1 and x2 which are q1 and q2
        [ coeffs_q1, q1 ] = chebcoeffint( sol(end, 1 : N)', x0_q1, xf_q1, t, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );
        [ coeffs_q2, q2 ] = chebcoeffint( sol(end, N+1 : 2*N)', x0_q2, xf_q2, t, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );
        [ coeffs_q3, q3 ] = chebcoeffint( sol(end, 2*N+1 : 3*N)', x0_q3, xf_q3, t, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );
        coeffs_q1_d = coeffs_q1(2:end);
        coeffs_q2_d = coeffs_q2(2:end);
        coeffs_q3_d = coeffs_q3(2:end);
        
        q1_d = cos( acos(t) * [0:N_qd-1] ) * coeffs_q1_d;
        q2_d = cos( acos(t) * [0:N_qd-1] ) * coeffs_q2_d;
        q3_d = cos( acos(t) * [0:N_qd-1] ) * coeffs_q3_d;
        
        nx = 2*NB;
        U_full = extract_controls( [q1 q2 q3 q1_d q2_d q3_d]', 2/dt + 1, t, 1, 1, 9.8, nx, ...
            @mass_func, @cor_func, @gravity_func);
            u = U_full(NB+1 : end, :);
        ode_func = @(tau, x) pendulum_dynamics(tau, x, u, t, 1, 1, @mass_func, @cor_func, @gravity_func);
        [t_sol, x_fwd] = ode45(ode_func, t, x0, ode_options);
        
        x_pde_matrix(:, 1, idx_N) = q1;
        x_pde_matrix(:, 2, idx_N) = q2;
        x_pde_matrix(:, 3, idx_N) = q3;
        x_pde_matrix(:, 4, idx_N) = q1_d;
        x_pde_matrix(:, 5, idx_N) = q2_d;
        x_pde_matrix(:, 6, idx_N) = q3_d;    
        x_fwd_matrix(:, :, idx_N) = x_fwd;
    
        idx_N = idx_N + 1;
    end

end