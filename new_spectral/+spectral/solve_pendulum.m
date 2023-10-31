% Uses the spectral method to solve the AGHF
function [t_solve, sol, coeffs_mat] = solve_pendulum(N, chebnodes, ...
    NB, x0, xf, N_func, u_max, barr_func, get_u_real, ...
    barr_func_control, barr_func_states, x_max, s_span, ...
    options_int, init_coeffs)
    % 
    % Inputs:
    % ------
    % N : int: number of chebyshev basis/coefficients that are evolved and
    %   NOT solved using boundary conditions.
    % chebnodes: int : number of chebyshev nodes for gauss-chebyshev 
    %   quadrature.
    % NB : int : number of bodies
    % x0: (2*NB, 1) : initial conditions, x0 = [q_0; qd_0]
    % xf: (2*NB, 1) : final   conditions, x0 = [qf_0; qfd_0]
    % N_func: function handle (Nate)
    % u_max: (Nact, 1) : maximum magnitude of control for each joint
    % barr_func : function handle : barrier function
    % get_u_real: function handle : extracts control from trajectory
    % barr_func_control: func handle: barrier function for controls
    % barr_func_states : barr function for states
    % x_max : (2*NB, 1) : maximum magnitude of state values
    % s_span : () : s domain points over which ode15s will evolve
    % options_int: options for ode15s that solves the system of ODEs
    % coeffs_mat: all coefficients for q, each column corresponds to a joint
    % init_coeffs:

    % Outputs:
    % --------
    % t_solve: time to solve the system of ODEs
    % sol: solution output from ode15s
    % coeffs: final coefficients

    N_q = N + 4; % +4 is due to the 4 boundary conditions q0 qf qd_0 qd_f
    N_qd = N + 3;

    t = cos( ( 2 * (1:chebnodes)' - 1)/(2*chebnodes)* pi); % quadrature points
    w_cheby = pi / chebnodes; % weights the quadrature points

    % Precompute matrices related to chebyshev basis
    % We will use the trigonometric definition of the basis
    % T_n(t) = cos( n * arccos(t) )
    syms r 'real' % time
    c = sym('c', [N_qd, 1], 'real'); % coefficients for qd
    % chebyshev basis and its derivatives, results are row vectors
    cheby_basis = simplify( cos( acos( r ) * [ 0 : (N_qd - 1) ] ), 'Steps', 100 );
    cheby_basis_func = matlabFunction(cheby_basis, 'Vars', { r });
    cheby_basis_mat = utils.apply_func_to_row_vector(cheby_basis_func, t);
    % the first 3 coefficients are computed from the boundary conditions
    cheby_basis_opt = cos( acos( r ) * [ 3 : (N_qd - 1) ] );
    % coefficients over which we will optimize, ignores first 3 due to BCs
    coeffs_opt = c( 4 : N_qd);
    % coefficients over which we WILL NOT optimize, they will be computed
    % using the boundary conditions
    % coeffs_bc = 

    dt_cheby = simplify( diff( cheby_basis, r, 1), 'Steps', 100 );
    dtt_cheby = simplify( diff( cheby_basis, r, 2), 'Steps', 100 );

    dt_cheby_func = matlabFunction( dt_cheby, 'Vars', { r });
    dtt_cheby_func = matlabFunction( dtt_cheby, 'Vars', { r });

    dt_cheby_mat = utils.apply_func_to_row_vector(dt_cheby_func, t);
    dtt_cheby_mat = utils.apply_func_to_row_vector(dtt_cheby_func, t);
    fprintf("Finished computing: dt_cheby_func, dtt_cheby_func \n");

    % integral of the chebyshev basis, all coefficients, not only opt_coeffs
    int_cheby = simplify( int( cheby_basis, r ), 'Steps', 100);
    int_cheby_func = matlabFunction(int_cheby, 'Vars', { r });
    int_cheby_mat = utils.apply_func_to_row_vector(int_cheby_func, t);

    % part of the function we are optizming through coeffs.
    poly_opt = simplify( cheby_basis_opt * coeffs_opt, 'Steps', 100 );
    poly_opt_func = matlabFunction(poly_opt, 'Vars', { r, c });
    % integrating the function represented by the linear combination
    % of chebyshev coefficients of basis of only the coefficients
    % that we are optimizing over (from the 5th to the end, counting
    % from 1)
    int_opt_coeffs = simplify( int( poly_opt, r ), 'Steps', 100);
    int_opt_coeffs_func = matlabFunction(int_opt_coeffs, 'Vars', { r, c });

    
    % I am not sure about the following two lines, just copied paste from the old
    % code...
    Int_bccoeffs = matlabFunction( simplify( int( cos( acos(r) * [ 0:2 ] ), r ), ...
        'Steps', 100 ), 'Vars', { r } );
    x_bccoeffs = matlabFunction( simplify( cos( acos(r) * [ 0:2 ] ), ...
        'Steps', 100 ), 'Vars', { r } );
    fprintf("Done precomputing. \n");

    % Now solving the system
    tic;
    [ ~, sol ] = ode15s(@(s, x) ode_spectral_pendulum(s, x, N, NB, t, ...
        int_opt_coeffs_func, poly_opt_func, Int_bccoeffs, x_bccoeffs, ...
        int_cheby_mat, cheby_basis_mat, u_max, x_max, w_cheby, x0, xf, ...
        dt_cheby_mat, dtt_cheby_mat, N_func, barr_func, get_u_real), ...
        s_span, init_coeffs, options_int);
    t_solve = toc;

    coeffs_mat = get_coeffs(sol, x0, xf, t, int_opt_coeffs_func, ...
        poly_opt_func, Int_bccoeffs, x_bccoeffs, int_cheby_func, N, NB);

end


% might move this function elsewhere later
function cout = ode_spectral_pendulum(s, opt_coeffs, N, NB, t, ...
    int_opt_coeffs_func, poly_opt_func, Int_bccoeffs, x_bccoeffs, ...
    int_cheby_mat, cheby_basis_mat, u_max, x_max, w_cheby, x0, xf, ...
    dt_cheby_mat, dtt_cheby_mat, N_func, barr_func, get_u_real)
    %
    % Inputs:
    % -------
    % s : current s domain value( we are evolving the trajectory over s )
    % opt_coeffs: (NB * N, 1): all the coefficients we are evolving over
    %   opt_coeffs(1 : N) corresponds to q1, opt_coeffs(N+1 : 2*N) to q2, ...
    % N : int: number of chebyshev basis/coefficients that are evolved and
    %   NOT solved using boundary conditions.    
    % NB : int : number of bodies
    % t: discrete time points
    % u_max : (NB ,1) : maximum magnitude for controls
    % x_max : (2*NB, 1) : maximum magnitude for states
    % w_cheby : (numel(t), 1) : weight for each time point for cheby-gauss quadrature
    % x0
    % xf
    % dnt_mat
    % dntt_mat
    % N_func
    % barr_func
    % get_u_real
    
    X_0 = extract_joint_from_states(x0, NB); % each column is a joint
    X_f = extract_joint_from_states(xf, NB); % each column is a joint
    opt_coeffs_mat = get_coeff_mat(opt_coeffs, N, NB); % each column corresponds to a joint

    [Q_mat, Qd_mat, Qdd_mat, Qddd_mat] = get_joint_derivatives(NB, X_0, X_f, ...    
        opt_coeffs_mat, int_opt_coeffs_func, poly_opt_func, Int_bccoeffs, x_bccoeffs, ...
        int_cheby_mat, cheby_basis_mat, t, dt_cheby_mat, dtt_cheby_mat);
    
    n_value = call_N_func(N_func, Q_mat, Qd_mat, Qdd_mat, Qddd_mat, ...
        u_max, x_max, NB);
    %--- I think the following line is not necessary, might be a mistake --- %
    % ---- %
    cout = compute_derivative_opt_coeff(n_value, N, NB, t, w_cheby);
    bf_value = call_barr_func(barr_func, Q_mat, Qd_mat, Qdd_mat, u_max, x_max, NB);
    u_real = call_get_u_real(get_u_real, Q_mat, Qd_mat, Qdd_mat, NB);

    % Print for debugging
    fprintf("S-step=%f -- norm(dc/ds)=%f -- max(bf_value)=%f -- max(u)=%f\n", ...
        s, norm(cout), max(bf_value), max(u_real, [], "all") );
end

function [coeffs_mat] = get_coeffs(ode_sol, x0, xf, t, int_opt_coeffs_func, poly_opt_func, ...
    Int_bccoeffs, x_bccoeffs, int_cheby_func, N, NB)
    % Input:
    % -----
    % x0: (2*NB, 1) : initial conditions, x0 = [q_0; qd_0]
    % xf: (2*NB, 1) : final   conditions, x0 = [qf_0; qfd_0]
    % % Ouptut:
    % ------
    % coeffs_mat: all the coefficients, not just the ones we are optimizing over
    %   each column corresponds to a joint.

    X_0 = extract_joint_from_states(x0, NB); % each column is a joint
    X_f = extract_joint_from_states(xf, NB); % each column is a joint

    coeffs_mat = zeros((N+4), NB); % each column corresponds to a joint
    opt_coeffs = ode_sol(end, :).';
    opt_coeffs_mat = get_coeff_mat(opt_coeffs, N, NB); % each column corresponds to a joint

    for ii = 1 : NB
        opt_coeffs = opt_coeffs_mat(:, ii);
        x0 = X_0(:, ii);
        xf = X_f(:, ii);
        coeffs_mat(:, ii) = spectral.chebcoeffint(opt_coeffs, x0, xf, t, int_opt_coeffs_func, ...
            poly_opt_func, Int_bccoeffs, x_bccoeffs, int_cheby_func);
    end
        
end

function [d_opt_coeff_ds] = compute_derivative_opt_coeff(n_value, N, NB, t, w_cheby)
    d_opt_coeff_ds = zeros(NB*N, 1);
    N_qd = N + 3;
    % each row corresponds to a coeff
    cheby_opt_mat = ( cos( acos(t) * [3:N_qd-1] ) ).';

    for ii = 1 : NB
        d_opt_coeff_ds( (ii-1)*N + 1 : ii * N ) = (2 / pi) * n_value(:, ii) .* w_cheby;
    end   

end

function [u_real] = call_get_u_real(get_u_real, Q_mat, Qd_mat, Qdd_mat, NB)
    cell_args = cell(3 * NB, 1);
    idx = 1;
    for ii = 1 : NB
        cell_args{idx, 1} = Q_mat(:, ii);
        idx = idx + 1;
    end
    for ii = 1 : NB
        cell_args{idx, 1} = Qd_mat(:, ii);
        idx = idx + 1;
    end
    for ii = 1 : NB
        cell_args{idx, 1} = Qdd_mat(:, ii);
        idx = idx + 1;
    end
    u_real = get_u_real(cell_args{ : });
end

function [bf_value] = call_barr_func(barr_func, Q_mat, Qd_mat, Qdd_mat, ...
    u_max, x_max, NB)
    % this will only make sense if we have both barrier function for states
    % and for control inputs.
    if isempty(u_max)
        bf_value = [];
    else
        cell_args = cell(NB * 4 + 2 * NB, 1);
        idx = 1;
        for ii = 1 : NB
            cell_args{idx, 1} = Q_mat(:, ii);
            idx = idx + 1;
        end
        for ii = 1 : NB
            cell_args{idx, 1} = Qd_mat(:, ii);
            idx = idx + 1;
        end
        for ii = 1 : NB
            cell_args{idx, 1} = Qdd_mat(:, ii);
            idx = idx + 1;
        end
        for ii = 1 : NB
            cell_args{idx, 1} = u_max(ii);
            idx = idx + 1;
        end
        for ii = 1 : 2*NB
            cell_args{idx, 1} = x_max(ii);
            idx = idx + 1;
        end
        bf_value = barr_func(cell_args{ : }); 
    end
end

function [n_value] = call_N_func(N_func, Q_mat, Qd_mat, Qdd_mat, Qddd_mat, ...
    u_max, x_max, NB)
    if isempty(u_max)
        cell_args = cell(NB * 4, 1);
        idx = 1;
        for ii = 1 : NB
            cell_args{idx, 1} = Q_mat(:, ii);
            idx = idx + 1;
        end
        for ii = 1 : NB
            cell_args{idx, 1} = Qd_mat(:, ii);
            idx = idx + 1;
        end
        for ii = 1 : NB
            cell_args{idx, 1} = Qdd_mat(:, ii);
            idx = idx + 1;
        end
        for ii = 1 : NB
            cell_args{idx, 1} = Qddd_mat(:, ii);
            idx = idx + 1;
        end
    else
        cell_args = cell(NB * 5 + 2 * NB, 1);
        idx = 1;
        for ii = 1 : NB
            cell_args{idx, 1} = Q_mat(:, ii);
            idx = idx + 1;
        end
        for ii = 1 : NB
            cell_args{idx, 1} = Qd_mat(:, ii);
            idx = idx + 1;
        end
        for ii = 1 : NB
            cell_args{idx, 1} = Qdd_mat(:, ii);
            idx = idx + 1;
        end
        for ii = 1 : NB
            cell_args{idx, 1} = Qddd_mat(:, ii);
            idx = idx + 1;
        end
        for ii = 1 : NB
            cell_args{idx, 1} = u_max(ii);
            idx = idx + 1;
        end
        for ii = 1 : 2*NB
            cell_args{idx, 1} = x_max(ii);
            idx = idx + 1;
        end             
    end

    n_value = N_func(cell_args{:});
end

function [Q_mat, Qd_mat, Qdd_mat, Qddd_mat] = get_joint_derivatives(NB, X_0, X_f, ...
    opt_coeffs_mat, int_opt_coeffs_func, poly_opt_func, Int_bccoeffs, x_bccoeffs, ...
    int_cheby_mat, cheby_basis_mat, t, dt_cheby_mat, dtt_cheby_mat)
    % X_0, X_f, opt_coeffs_mat: EACH COLUMN corresponds to a joint

    n_t = numel(t);
    Q_mat = zeros(n_t, NB); % each column corresponds to a joint q1 to q_NB
    Qd_mat = zeros(n_t, NB);
    Qdd_mat = zeros(n_t, NB);
    Qddd_mat = zeros(n_t, NB);

    for ii = 1 : NB
        opt_coeffs = opt_coeffs_mat(:, ii);
        x0 = X_0(:, ii);
        xf = X_f(:, ii);
        [q, qd, qdd, qddd] = get_coeff_joint_dynamics(opt_coeffs, x0, xf, t, ...
            int_opt_coeffs_func, poly_opt_func, Int_bccoeffs, x_bccoeffs, ...
            int_cheby_mat, cheby_basis_mat, dt_cheby_mat, dtt_cheby_mat);
        Q_mat(:, ii) = q;
        Qd_mat(:, ii) = qd;
        Qdd_mat(:, ii) = qdd;
        Qddd_mat(:, ii) = qddd;
    end

end

function [q, qd, qdd, qddd] = get_coeff_joint_dynamics(opt_coeffs, ...
    x0, xf, t, int_opt_coeffs_func, poly_opt_func, Int_bccoeffs, ...
    x_bccoeffs, int_cheby_mat, cheby_basis_mat, dt_cheby_mat, dtt_cheby_mat)

    [coeffs_q, q] = spectral.chebcoeffint_faster(opt_coeffs, x0, xf, t, ...
        int_opt_coeffs_func, poly_opt_func, Int_bccoeffs, x_bccoeffs, int_cheby_mat);
    coeffs_qd = coeffs_q(2 : end);
    qd = cheby_basis_mat * coeffs_qd;
    qdd = dt_cheby_mat * coeffs_qd;
    qddd = dtt_cheby_mat * coeffs_qd;
end

function coeff_mat = get_coeff_mat(opt_coeffs, N, NB)
    coeff_mat = zeros(N, NB); % each column corresponds to a joint
    for ii = 1 : NB
        coeff_mat(:, ii) = opt_coeffs( (ii-1)*N + 1 : ii * N);
    end
end

function Q = extract_joint_from_states(x, NB)
    % x = [q; qd], dim(q) = NB
    % Q = [q1;q1d, q2; q2d, ..., q_nb; q_NB_d]    
    Q = zeros(2, NB);
    Q(1, :) = x( 1 : NB );
    Q(2, :) = x( NB + 1 : 2 * NB);

end
