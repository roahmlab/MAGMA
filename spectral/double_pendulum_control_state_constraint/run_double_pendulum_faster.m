function [sol, coeffs, t, Int_optcoeffs, Int_all, x_optcoeffs, Int_bccoeffs, x_bccoeffs, ...
    t_solve, dnt_ex, dntt_ex] = ...
    run_double_pendulum_faster(N, chebnodes, g_v, l_v, NB, x0, xf, s_span, init_coeffs, options, N_func, ...
    u_max, barr_func, get_u_real, barr_func_control, barr_func_states, x_max)
% N:  number of chebyshev coeficcients that we have to solve for during integration for both q1 and q2
% notice that these are the 3 thru (2+Nth) coefficients of q_i, coefficients -1 thru 2 are fixed by the boundary conditions

N_qd = N + 3; % number of chebyshev coefficients in x3 and x4 that are q1dot and q2dot
N_q = N + 4; % number of chebyshev coefficients in x1 and x2 which are q1 and q2
% +4 is due to the 4 boundary conditions q0 qf qd_0 qd_f    

% we will use gauss-chebyshev quadrature to integrate
dt = pi / chebnodes;
t = cos( ( 2 * (1:chebnodes)' - 1)/(2*chebnodes)* pi);

% helper functions
syms r % time
syms c [N_qd, 1] % 

% dntt = matlabFunction( simplify( diff( cos( acos(r) * [ 0:(N_qd-1) ] ) * c, r, 2 ), 'Steps', 100 ), 'Vars', { r c } );
dntt_ex = matlabFunction( simplify( diff( cos( acos(r) * [ 0:(N_qd-1) ] ), r, 2 ), 'Steps', 100 ), ...
                          'Vars', { r } );
fprintf("a\n");
dntt_mat = apply_func_to_vector(dntt_ex, t);

% dnt = matlabFunction( simplify( diff( cos( acos(r) * [ 0:(N_qd-1) ] ) * c, r, 1 ), 'Steps', 100 ), 'Vars', { r c } );
dnt_ex = matlabFunction( simplify( diff( cos( acos(r) * [ 0:(N_qd-1) ] ), r, 1 ), 'Steps', 100 ),...
                         'Vars', { r } );
fprintf("a\n");
dnt_mat = apply_func_to_vector(dnt_ex, t);

Int_all = matlabFunction( simplify( int( cos( acos(r) * [ 0:(N_qd-1) ] ), r ), 'Steps', 100 ), ...
                          'Vars', r );
fprintf("a\n");
Int_all_mat = apply_func_to_vector(Int_all, t);

Int_optcoeffs = matlabFunction( simplify( int( cos( acos(r) * [ 3:(N_qd-1) ] ) * c(4:(N_qd)), r ), ...
    'Steps', 100 ), 'Vars', { r c } );
fprintf("a\n");

x_optcoeffs = matlabFunction( simplify( cos( acos(r) * [ 3:(N_qd-1) ] ) * c(4:(N_qd)), 'Steps', 100 ), ...
    'Vars', { r c } );
fprintf("a\n");

Int_bccoeffs = matlabFunction( simplify( int( cos( acos(r) * [ 0:2 ] ), r ), ...
    'Steps', 100 ), 'Vars', { r } );
fprintf("a\n");
x_bccoeffs = matlabFunction( simplify( cos( acos(r) * [ 0:2 ] ), 'Steps', 100 ), 'Vars', { r } );



x0_q1 = x0(1 : 2 : end);
xf_q1 = xf(1 : 2 : end);
x0_q2 = x0(2 : 2 : end);
xf_q2 = xf(2 : 2 : end);

% using the correct G_inv
tic;
[ tau, sol] = ode15s(@(s, x) odec(s, x, t, dt, x0, xf, dntt_mat, dnt_mat, Int_optcoeffs, ...
    x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all_mat, N_func, NB, u_max, barr_func, get_u_real, ...
    barr_func_control, barr_func_states, x_max), ...
    s_span, init_coeffs, options);
t_solve = toc;
[ coeffs_q1, q1 ] = chebcoeffint( sol(end, 1 : N)', x0_q1, xf_q1, t, Int_optcoeffs, ...
    x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );
[ coeffs_q2, q2 ] = chebcoeffint( sol(end, N+1 : 2*N)', x0_q2, xf_q2, t, Int_optcoeffs, ...
    x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );

coeffs = [coeffs_q1; coeffs_q2];

end

function cout = odec(s, pcoeffs, t, dt, x0, xf, dntt_mat, dnt_mat, Int_optcoeffs, ...
    x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all_mat, N_func, NB, u_max, barr_func, get_u_real, ...
        barr_func_control, barr_func_states, x_max)
% Extracting coefficients for x1 (recall x1 is the integral of x2 and
% x2( t, s ) = \sum_i c_i(s) T_i(x)) because of the constraints on x1
% at t = -1 and t = 1, two of the coefficients of x1 are known (in
% particular the integration constant and c_0. We will use these
% arguments to build the list of coeffients for x1

x0_q1 = x0(1 : 2 : end);
xf_q1 = xf(1 : 2 : end);
x0_q2 = x0(2 : 2 : end);
xf_q2 = xf(2 : 2 : end);

N = length(pcoeffs) / NB;
N_qd = N + 3;

pcoeffs_q1 = pcoeffs(1 : N);
pcoeffs_q2 = pcoeffs( N + 1 : 2 * N);

[ coeffs_q1, q1 ] = chebcoeffint_faster( pcoeffs_q1, x0_q1, xf_q1, t, Int_optcoeffs, x_optcoeffs, ...
    Int_bccoeffs, x_bccoeffs, Int_all_mat );
[ coeffs_q2, q2 ] = chebcoeffint_faster( pcoeffs_q2, x0_q2, xf_q2, t, Int_optcoeffs, x_optcoeffs, ...
     Int_bccoeffs, x_bccoeffs, Int_all_mat );

coeffs_q1_dot = coeffs_q1(2 : end);
coeffs_q2_dot = coeffs_q2(2 : end);

% computing d/dt (q_i) and d^3/dt (q_i)
q1_d = cos( acos(t) * [0:N_qd-1] ) * coeffs_q1_dot;
% q1_dd = dnt(t, coeffs_q1_dot);
% q1_ddd = dntt(t, coeffs_q1_dot);
q1_dd = dnt_mat * coeffs_q1_dot;
q1_ddd = dntt_mat * coeffs_q1_dot;

q2_d = cos( acos(t) * [0:N_qd-1] ) * coeffs_q2_dot;
% q2_dd = dnt(t, coeffs_q2_dot);
% q2_ddd = dntt(t, coeffs_q2_dot);
q2_dd = dnt_mat * coeffs_q2_dot;
q2_ddd = dntt_mat * coeffs_q2_dot;

% computing integrand except for T_i
% each of the arguments to N_func is a vector, first entry corresponds to t=0
% n_value = N_func(q1, q1_d, q1_dd, q1_ddd, q2, q2_d, q2_dd, q2_ddd); %
% error
if isempty(u_max)
    n_value = N_func(q1, q2, q1_d, q2_d, q1_dd, q2_dd, q1_ddd, q2_ddd);    
else
    n_value = N_func(q1, q2, q1_d, q2_d, q1_dd, q2_dd, q1_ddd, q2_ddd, u_max(1), ...
        u_max(2), x_max(1), x_max(2), x_max(3), x_max(4));
end

partial_int_p1 = 2/pi * ( n_value(:, 1) ) .* sqrt( 1 - t.^2 ).^(-1);
partial_int_p2 = 2/pi * ( n_value(:, 2) ) .* sqrt( 1 - t.^2 ).^(-1);

cout_p1 = ( cos( acos(t) * [3:N_qd-1] ) )' * ( partial_int_p1 ) .* dt;
cout_p2 = ( cos( acos(t) * [3:N_qd-1] ) )' * ( partial_int_p2 ) .* dt;

cout = [cout_p1; cout_p2];


% barr_func, get_u_real, ...
% barr_func_control, barr_func_states, x_max

bf_value_control = barr_func_control(q1, q2, q1_d, q2_d, q1_dd, q2_dd, u_max(1), u_max(2));
bf_value_states = barr_func_states(q1, q2, q1_d, q2_d, q1_dd, q2_dd, x_max(1), x_max(2), ...
    x_max(3), x_max(4));
bf_value = barr_func(q1, q2, q1_d, q2_d, q1_dd, q2_dd, u_max(1), u_max(2), x_max(1), x_max(2), ...
    x_max(3), x_max(4));

u_real = get_u_real(q1, q2, q1_d, q2_d, q1_dd, q2_dd);
% get the barrier function values
% q1, q2, q1_d, q2_d, q1_dd, q2_dd
% n_nodes = size(q1);
% bf_vec = zeros(n_nodes, 1);
% for ii = 1 : n_nodes
%     % change arguments of the function
%     [~, u_real] = extract_point_control(x, xd, NB, mass_func, ...
%         cor_func, gravity_func, l_v, m_v);
% 
% end
    
fprintf('Time step = %f, Stopping Criterion = %f, max(bf_value): %f,  max u: (%f, %f) \n', ...
    s,  norm( cout ), max( bf_value ), max(abs(u_real(:, 1))), max(abs(u_real(:, 2))) );


end


























