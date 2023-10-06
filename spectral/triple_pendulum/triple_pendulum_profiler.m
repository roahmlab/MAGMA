clear all;
close all;
clc;

N = 2; % number of chebyshev coefficients that we have to solve for during integration for both q1 and q2
% notice that these are the 3 thru (2+Nth) coefficients of q_i, coefficients -1 thru 2 are fixed by the boundary conditions
N_qd = N + 3; % number of chebyshev coefficients in x3 and x4 that are q1dot and q2dot
N_q = N + 4; % number of chebyshev coefficients in x1 and x2 which are q1 and q2
% +4 is due to the 4 boundary conditions q0 qf qd_0 qd_f
dt = 1e-2;
t = (-1 : dt : 1)';
g_v = 9.81; % gravity
l_v = 1.0; % length of the pendulum
m_v = 1.0; % mass of the pendulum
NB = 3; % number of bodies

options = odeset('RelTol', 1e-4, 'AbsTol', 1e-4);

% helper functions
syms r % time
syms c [N_qd, 1] % 

% dntt = matlabFunction( simplify( diff( cos( acos(r) * [ 0:(N_qd-1) ] ) * c, r, 2 ), 'Steps', 100 ), 'Vars', { r c } );
% fprintf("Finished dntt \n");
dntt_ex = matlabFunction( simplify( diff( cos( acos(r) * [ 0:(N_qd-1) ] ), r, 2 ), 'Steps', 100 ), ...
                          'Vars', { r } );
fprintf("Finished dntt_ex \n");
dntt_mat = apply_func_to_vector(dntt_ex, t);
fprintf("Finished apply funct to vector \n");

% dnt = matlabFunction( simplify( diff( cos( acos(r) * [ 0:(N_qd-1) ] ) * c, r, 1 ), 'Steps', 100 ), 'Vars', { r c } );
% fprintf("Finished dnt \n");
% BEFORE I WAS TAKING 100 steps to simplify
dnt_ex = matlabFunction( simplify( diff( cos( acos(r) * [ 0:(N_qd-1) ] ), r, 1 ), 'Steps', 1 ),...
                         'Vars', { r c } );
fprintf("Finished dnt_ex \n");
dnt_mat = apply_func_to_vector(dnt_ex, t);
fprintf("Finished apply funct to vector \n");

Int_all = matlabFunction( simplify( int( cos( acos(r) * [ 0:(N_qd-1) ] ), r ), 'Steps', 100 ), ...
                          'Vars', r );
fprintf("Finished Int_all \n");
Int_all_mat = apply_func_to_vector(Int_all, t);
fprintf("Finished apply funct to vector \n");

Int_optcoeffs = matlabFunction( simplify( int( cos( acos(r) * [ 3:(N_qd-1) ] ) * c(4:(N_qd)), r ), 'Steps', 100 ), 'Vars', { r c } );
fprintf("Finished Int_optcoeffs \n");
x_optcoeffs = matlabFunction( simplify( cos( acos(r) * [ 3:(N_qd-1) ] ) * c(4:(N_qd)), 'Steps', 100 ), 'Vars', { r c } );
fprintf("Finished x_optcoeffs \n");
Int_bccoeffs = matlabFunction( simplify( int( cos( acos(r) * [ 0:2 ] ), r ), 'Steps', 100 ), 'Vars', { r } );
fprintf("Finished Int_bccoeffs \n");
x_bccoeffs = matlabFunction( simplify( cos( acos(r) * [ 0:2 ] ), 'Steps', 100 ), 'Vars', { r } );
fprintf("Finished x_bccoeffs \n");

init_coeffs = zeros(N*NB, 1); % first N coefficients correspond to q1, last N to q2

%% x = [q; qd]
x0 = [0; 0; 0; 0; 0; 0]; % initial angle and velocity at t = -1
xf = [pi/2; 0; 0; 0; 0; 0]; % final angle at t = 1;
x0_q1 = x0(1 : 2 : end);
xf_q1 = xf(1 : 2 : end);
x0_q2 = x0(2 : 2 : end);
xf_q2 = xf(2 : 2 : end);
x0_q3 = x0(3 : 3 : end);
xf_q3 = xf(3 : 3 : end);

s_span = [0, 0.001]; % for the integration of the coefficients on the s domain

% using the correct G_inv
profile on
[ tau, sol] = ode15s(@(s, x) odec(s, x, t, dt, x0, xf, dntt_mat, dnt_mat, Int_optcoeffs, ...
    x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all_mat, @N_func, NB), ...
    s_span, init_coeffs, options);
profile viewer
t_fin = toc;

%% plotting
s_span
x0
xf

[ coeffs_q1, q1 ] = chebcoeffint( sol(end, 1 : N)', x0_q1, xf_q1, t, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );
[ coeffs_q2, q2 ] = chebcoeffint( sol(end, N+1 : 2*N)', x0_q2, xf_q2, t, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );
[ coeffs_q3, q3 ] = chebcoeffint( sol(end, N+1 : 2*N)', x0_q3, xf_q3, t, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );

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
    [t_sol, x_fwd] = ode45(ode_func, t, x0, options);

%% actual plotting
figure();
subplot(2, 3, 1);
plot(t, x_fwd(:, 1)); hold on;
plot(t, q1);
title('q1');
legend('pde solution', 'fwd simulation');

subplot(2, 3, 2);
plot(t, x_fwd(:, 2)); hold on;
plot(t, q2);
title('q2');
legend('pde solution', 'fwd simulation');

subplot(2, 3, 3);
plot(t, x_fwd(:, 3)); hold on;
plot(t, q3);
title('q3');
legend('pde solution', 'fwd simulation');


subplot(2, 3, 4);
plot(t, x_fwd(:, 4)); hold on;
plot(t, q1_d);
title('q1 dot');
legend('pde solution', 'fwd simulation');

subplot(2, 3, 5);
plot(t, x_fwd(:, 5)); hold on;
plot(t, q2_d);
title('q2 dot');
legend('pde solution', 'fwd simulation');

subplot(2, 3, 6);
plot(t, x_fwd(:, 6)); hold on;
plot(t, q3_d);
title('q3 dot');
legend('pde solution', 'fwd simulation');


%% ODE system
function cout = odec(s, pcoeffs, t, dt, x0, xf, dntt_mat, dnt_mat, Int_optcoeffs, ...
    x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all_mat, N_func, NB)
% Extracting coefficients for x1 (recall x1 is the integral of x2 and
% x2( t, s ) = \sum_i c_i(s) T_i(x)) because of the constraints on x1
% at t = -1 and t = 1, two of the coefficients of x1 are known (in
% particular the integration constant and c_0. We will use these
% arguments to build the list of coeffients for x1

x0_q1 = x0(1 : 2 : end);
xf_q1 = xf(1 : 2 : end);
x0_q2 = x0(2 : 2 : end);
xf_q2 = xf(2 : 2 : end);
x0_q3 = x0(3 : 3 : end);
xf_q3 = xf(3 : 3 : end);

N = length(pcoeffs) / NB;
N_qd = N + 3;

pcoeffs_q1 = pcoeffs(1 : N);
pcoeffs_q2 = pcoeffs( N + 1 : 2 * N);
pcoeffs_q3 = pcoeffs( 2 * N + 1 : 3 * N);

[ coeffs_q1, q1 ] = chebcoeffint_faster( pcoeffs_q1, x0_q1, xf_q1, t, Int_optcoeffs, x_optcoeffs, ...
    Int_bccoeffs, x_bccoeffs, Int_all_mat );
[ coeffs_q2, q2 ] = chebcoeffint_faster( pcoeffs_q2, x0_q2, xf_q2, t, Int_optcoeffs, x_optcoeffs, ...
     Int_bccoeffs, x_bccoeffs, Int_all_mat );
[ coeffs_q3, q3 ] = chebcoeffint_faster( pcoeffs_q3, x0_q3, xf_q3, t, Int_optcoeffs, x_optcoeffs, ...
    Int_bccoeffs, x_bccoeffs, Int_all_mat );     

coeffs_q1_dot = coeffs_q1(2 : end);
coeffs_q2_dot = coeffs_q2(2 : end);
coeffs_q3_dot = coeffs_q3(2 : end);

% computing d/dt (q_i) and d^3/dt (q_i)
q1_d = cos( acos(t) * [0:N_qd-1] ) * coeffs_q1_dot;
q1_dd = dnt_mat * coeffs_q1_dot;
q1_ddd = dntt_mat * coeffs_q1_dot;

q2_d = cos( acos(t) * [0:N_qd-1] ) * coeffs_q2_dot;
q2_dd = dnt_mat * coeffs_q2_dot;
q2_ddd = dntt_mat * coeffs_q2_dot;

q3_d = cos( acos(t) * [0:N_qd-1] ) * coeffs_q3_dot;
q3_dd = dnt_mat * coeffs_q3_dot;
q3_ddd = dntt_mat * coeffs_q3_dot;

% computing integrand except for T_i
% each of the arguments to N_func is a vector, first entry corresponds to t=0
% n_value = N_func(q1, q1_d, q1_dd, q1_ddd, q2, q2_d, q2_dd, q2_ddd); %
% error
n_value = N_func(q1, q2, q3, q1_d, q2_d, q3_d, q1_dd, q2_dd, q3_dd, q1_ddd, q2_ddd, q3_ddd);

partial_int_p1 = 2/pi * ( n_value(:, 1) ) .* sqrt( 1 - t.^2 ).^(-1);
partial_int_p2 = 2/pi * ( n_value(:, 2) ) .* sqrt( 1 - t.^2 ).^(-1);
partial_int_p3 = 2/pi * ( n_value(:, 3) ) .* sqrt( 1 - t.^2 ).^(-1);

% computing integral with T_i and throwing away endpoints that blow up
cout_p1 = ( cos( acos(t( 2:end-1 )) * [3:N_qd-1] ) )' * ( partial_int_p1( 2:end-1 ) ) .* dt;
cout_p2 = ( cos( acos(t( 2:end-1 )) * [3:N_qd-1] ) )' * ( partial_int_p2( 2:end-1 ) ) .* dt;
cout_p3 = ( cos( acos(t( 2:end-1 )) * [3:N_qd-1] ) )' * ( partial_int_p3( 2:end-1 ) ) .* dt;

cout = [cout_p1; cout_p2; cout_p3];
    
fprintf('Time step = %f, S topping Criterion = %f \n', s,  norm( cout ) );

end