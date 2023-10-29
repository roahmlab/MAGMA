% Uses the spectral method to solve the AGHF
function [t_solve, sol] = solve_pendulum(N, chebnodes, NB, x0, xf, N_func, u_max, ...
    barr_func, get_u_real, barr_func_control, barr_func_states, x_max, s_span, ...
    options_int)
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

    % Outputs:
    % --------
    % t_solve: time to solve the system of ODEs
    % sol: solution output from ode15s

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
    cheby_basis = cos( acos( r ) * [ 0 : (N_qd - 1) ] );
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

    % integral of the chebyshev basis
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
    x_bccoeffs = matlabFunction( simplify( cos( acos(r) * [ 0:2 ] ), 'Steps', 100 ), 'Vars', { r } );
    fprintf("Done precomputing. \n");

end


% might move this function elsewhere later
function cout = ode_spectral_pendulum(s, N, NB, opt_coeffs)
    %
    % Inputs:
    % -------
    % s : current s domain value( we are evolving the trajectory over s )
    % N : int: number of chebyshev basis/coefficients that are evolved and
    %   NOT solved using boundary conditions.    
    % NB : int : number of bodies
    % opt_coeffs: (NB * N, 1): all the coefficients we are evolving over
    %   opt_coeffs(1 : N) corresponds to q1, opt_coeffs(N+1 : 2*N) to q2, ...
    
    Q_0 = extract_joint_from_states(x0, NB); % each column is a joint
    Q_f = extract_joint_from_states(xf, NB); % each column is a joint
    coeffs_mat = get_coeff_mat(opt_coeffs, N, NB); % each column corresponds to a joint

    % make a function for single joints to obtain coeffs, q1, q1d, q1dd, q1ddd

end



function coeff_mat = get_coeff_mat(opt_coeffs, N, NB)
    coeff_mat = zeros(N, NB); % each column corresponds to a joint
    for ii = 1 : NB
        coeff_mat(:, ii) = opt_coeffs( (ii-1)*N + 1 : ii * N);
    end
end

function Q = extract_joint_from_states(x, NB);
    % x = [q; qd], dim(q) = NB
    % Q = [q1;q1d, q2; q2d, ..., q_nb; q_NB_d]    
    Q = zeros(2, NB);
    Q(1, :) = x( 1 : NB );
    Q(2, :) = x( NB + 1 : 2 * NB);

end
