% This code uses the spectral method to solve the AGHF reformulation with M and N
% for the double pendulum.
% Our state x = [q1 q2 q1_d q2_d]
%          xd = [q1_d q2_d q1_dd q2_dd]
%        xddd = [q1_dd q2_dd q1_ddd q2_ddd]
% We will aproximate q1(t, s) and q2(t, s) using Chebyshev polynomials
% q1(t, s) = \sum c^1_i(s) * T^1_i(t)
% q2(t, s) = \sum c^2_i(s) * T^2_i(t)
% where c^i_j(s) is the j-th coefficient for the i-th link
%      T^i_j(t) is the j-th basis function for the i-th link

clear all;
close all;
clc;

N = 15; % number of chebyshev coeficcients that we have to solve for during integration for both q1 and q2
% notice that these are the 3 thru (2+Nth) coefficients of q_i, coefficients -1 thru 2 are fixed by the boundary conditions
Nx2 = N + 3; % number of chebyshev coefficients in x3 and x4
Nx1 = N + 4; % number of chebyshev coefficients in x1 and x2 since d/dt(x1) = x3 and d/dt(x2) = x4
dt = 1e-3;
t = (-1 : dt : 1)';
g = 9.81; % gravity
l = 1.0; % length of the pendulum
% x0 = [-pi/2; 0; 0; 0]; % initial angle and velocity at t = -1
% xf = [pi/2; 0; 0; 0]; % final angle at t = 1;
x0_q1 = [-pi/2; 0];
xf_q1 = [pi/2; 0];
x0_q2 = [0; 0];
xf_q2 = [0; 0];

% helper functions
syms r % stands for time
syms c [Nx2, 1] % the coefficients for q1 or q2, here we use them to construct functions only

dntt = matlabFunction( simplify( diff( cos( acos(r) * [ 0:(Nx2-1) ] ) * c, r, 2 ), 'Steps', 100 ), 'Vars', { r c } );
dnt = matlabFunction( simplify( diff( cos( acos(r) * [ 0:(Nx2-1) ] ) * c, r, 1 ), 'Steps', 100 ), 'Vars', { r c } );
Int_optcoeffs = matlabFunction( simplify( int( cos( acos(r) * [ 3:(Nx2-1) ] ) * c(4:(Nx2)), r ), 'Steps', 100 ), 'Vars', { r c } );
x_optcoeffs = matlabFunction( simplify( cos( acos(r) * [ 3:(Nx2-1) ] ) * c(4:(Nx2)), 'Steps', 100 ), 'Vars', { r c } );
Int_bccoeffs = matlabFunction( simplify( int( cos( acos(r) * [ 0:2 ] ), r ), 'Steps', 100 ), 'Vars', { r } );
x_bccoeffs = matlabFunction( simplify( cos( acos(r) * [ 0:2 ] ), 'Steps', 100 ), 'Vars', { r } );
Int_all = matlabFunction( simplify( int( cos( acos(r) * [ 0:(Nx2-1) ] ), r ), 'Steps', 100 ), 'Vars', r );


%%
init_coeffs_q1 = zeros(N, 1);
init_coeffs_q2 = zeros(N, 1);
% stacking the coefficients
init_coeffs = [init_coeffs_q1; init_coeffs_q2];

s_span = [0, 1];
options = odeset('RelTol', 1e-4, 'AbsTol', 1e-4);
% ODE System


[ tau, sol] = ode15s(@(s, x) odec(s, x, t, dt, g, l, x0_q1, x0_q2, xf_q1, xf_q2, dntt, dnt, Int_optcoeffs, ...
    x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all, @N_func), ...
    s_span, init_coeffs, options);

%%
% plotting solutions
[ coeffs_x1_q1, x1_q1 ] = chebcoeffint( sol(end, 1 : N)', x0_q1, xf_q1, t, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );
[ coeffs_x1_q2, x1_q2 ] = chebcoeffint( sol(end, N+1 : 2*N)', x0_q2, xf_q2, t, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );


coeffs_x2_q1 = coeffs_x1_q1(2:end);
coeffs_x2_q2 = coeffs_x1_q2(2:end);


x2_q1 = cos( acos(t) * [0:Nx2-1] ) * coeffs_x2_q1;
x2_q2 = cos( acos(t) * [0:Nx2-1] ) * coeffs_x2_q2;

%%
nx = 4;
NB = nx / 2; % only valid because the system is fully actuated
U_full = extract_controls( [x1_q1 x1_q2 x2_q1 x2_q2]', 2/dt + 1, t, 1, 1, 9.8, nx, ...
    @mass_func, @cor_func, @gravity_func);
%%
u = U_full(NB+1 : end, :);
%%
x0 = [-pi/2; 0; 0; 0];
ode_func = @(tau, x) pendulum_dynamics(tau, x, u, t, 1, 1, @mass_func, @cor_func, @gravity_func);
[t_sol, x_fwd] = ode45(ode_func, t, x0, options);

%% plotting
figure();
subplot(2, 2, 1);
plot(t, x_fwd(:, 1)); hold on;
plot(t, x1_q1);
title('q1');
legend('pde solution', 'fwd simulation');

subplot(2, 2, 2);
plot(t, x_fwd(:, 2)); hold on;
plot(t, x1_q2);
title('q2');
legend('pde solution', 'fwd simulation');

subplot(2, 2, 3);
plot(t, x_fwd(:, 3)); hold on;
plot(t, x2_q1);
title('q1 dot');
legend('pde solution', 'fwd simulation');

subplot(2, 2, 4);
plot(t, x_fwd(:, 4)); hold on;
plot(t, x2_q2);
title('q2 dot');
legend('pde solution', 'fwd simulation');


%%
function dxdt = pendulum_dynamics(tau, x, u, time_u, m_v, l_v, mass_func, cor_func, gravity_func)
    n = length(x) / 2;
    q = x(1 : n);
    qd = x(n+1 : 2*n);
    M = mass_func(m_v, l_v, q);
    C = cor_func(m_v, l_v, q, qd);
    g = gravity_func(m_v, l_v, q); %gravity vector
    u_curr = interp1(time_u, u', tau)';

    qdd = M \ (u_curr - C*qd -g);
    dxdt = [qd; qdd];

end


function cout = odec(s, pcoeffs_x2, t, dt, g, l, x0_q1, x0_q2, xf_q1, xf_q2, dntt, dnt, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all, N_func)
    % Extracting coefficients for x1 (recall x1 is the integral of x2 and
    % x2( t, s ) = \sum_i c_i(s) T_i(x)) because of the constraints on x1
    % at t = -1 and t = 1, two of the coefficients of x1 are known (in
    % particular the integration constant and c_0. We will use these
    % arguments to build the list of coeffients for x1

    N = length( pcoeffs_x2 ) / 2; % note this doesn't include c_0 in x_2 and doesn't include the integration constant
    Nx2 = N + 3; % number of chebyshev coefficients in x2
    
    pcoeffs_x2_q1 = pcoeffs_x2(1 : N);
    pcoeffs_x2_q2 = pcoeffs_x2(N + 1 : 2 * N);

    [ coeffs_x1_q1, x1_q1 ] = chebcoeffint( pcoeffs_x2_q1, x0_q1, xf_q1, t, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );
    [ coeffs_x1_q2, x1_q2 ] = chebcoeffint( pcoeffs_x2_q2, x0_q2, xf_q2, t, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );
    
    coeffs_x2_q1 = coeffs_x1_q1(2:end);
    coeffs_x2_q2 = coeffs_x1_q2(2:end);
    
    % computing x2 and d^2x2/dt2 evaluated at t
    % x2_q1 is q1_dot, x2_q2 is q2_dot
    x2_q1 = cos( acos(t) * [0:Nx2-1] ) * coeffs_x2_q1;
    x2_q1_t = dnt(t, coeffs_x2_q1);
    x2_q1_tt = dntt( t, coeffs_x2_q1 );

    x2_q2 = cos( acos(t) * [0:Nx2-1] ) * coeffs_x2_q2;
    x2_q2_t = dnt(t, coeffs_x2_q2);
    x2_q2_tt = dntt( t, coeffs_x2_q2 );

    % for q1:
    % x1_q1 :    q1(t)
    % x2_q1 :    q1_d(t)
    % x2_q1_t :  q1_dd(t)
    % x2_q1_tt:  q1_ddd(t)
    % and similarily for q2(t)

    
    % computing integrand except for T_i
    n_value = N_func(x1_q1, x2_q1, x2_q1_t, x2_q1_tt, x1_q2, x2_q2, x2_q2_t, x2_q2_tt);

    
    % each of the arguments to N_func is a vector, first entry corresponds to t=0

    % check dimensions of partial_int_p1
    partial_int_p1 = 2/pi * ( n_value(:, 1) ) .* sqrt( 1 - t.^2 ).^(-1);
    partial_int_p2 = 2/pi * ( n_value(:, 2) ) .* sqrt( 1 - t.^2 ).^(-1);


    % computing integral with T_i and throwing away endpoints that blow up
    cout_p1 = ( cos( acos(t( 2:end-1 )) * [3:Nx2-1] ) )' * ( partial_int_p1( 2:end-1 ) ) .* dt;
    cout_p2 = ( cos( acos(t( 2:end-1 )) * [3:Nx2-1] ) )' * ( partial_int_p2( 2:end-1 ) ) .* dt;

    cout = [cout_p1; cout_p2];
    
    fprintf('Time step = %f, Stopping Criterion = %f \n', s,  norm( cout ) );

    % fprintf('Time step = %f, Stopping Criterion = %f, x0 = %f, dx0 = %f, xf = %f, dxf = %f\n', s,  norm( cout ), x1(1), x2(1), x1(end), x2(end) );
    
    % norm(( x2_tt - g/l * sin(x1) .* x2 ))
    % s
    end