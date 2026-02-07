% Constants
N = 10; % number of chebyshev coefficients that we have to solve for during integration notice that these are the 3 thru (2+Nth) coefficients of x2, coefficients -1 thru 2 are fixed by the boundary conditions
Nx2 = N + 3; % number of chebyshev coefficients in x2  
Nx1 = N + 4; % number of chebyshev coefficients in x1 since d/dt(x1) = x2
dt = 1e-3;
t = (-1:dt:1)';
g = 9.81; % Gravity
l = 1.0; % Length of pendulum
x0 = [ -pi/2; 0]; % Initial angle at t = -1
xf = [ pi/2; 0 ]; % Final angle at t = 1


% helper functions
syms r
syms c [Nx2 1]
dntt = matlabFunction( simplify( diff( cos( acos(r) * [ 0:(Nx2-1) ] ) * c, r, 2 ), 'Steps', 100 ), 'Vars', { r c } );
Int_optcoeffs = matlabFunction( simplify( int( cos( acos(r) * [ 3:(Nx2-1) ] ) * c(4:(Nx2)), r ), 'Steps', 100 ), 'Vars', { r c } );
x_optcoeffs = matlabFunction( simplify( cos( acos(r) * [ 3:(Nx2-1) ] ) * c(4:(Nx2)), 'Steps', 100 ), 'Vars', { r c } );
Int_bccoeffs = matlabFunction( simplify( int( cos( acos(r) * [ 0:2 ] ), r ), 'Steps', 100 ), 'Vars', { r } );
x_bccoeffs = matlabFunction( simplify( cos( acos(r) * [ 0:2 ] ), 'Steps', 100 ), 'Vars', { r } );
Int_all = matlabFunction( simplify( int( cos( acos(r) * [ 0:(Nx2-1) ] ), r ), 'Steps', 100 ), 'Vars', r );


init_coeffs = zeros(N,1);
s_span = [0, 1];
options = odeset('RelTol', 1e-4, 'AbsTol', 1e-4);
tic;
[ tau, sol] = ode15s(@(s, x) odec(s, x, t, dt, g, l, x0, xf, dntt, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all), s_span, init_coeffs, options);
t_fin = toc;
t_fin

% plotting solutions
[ coeffs_x1, x1 ] = chebcoeffint( sol(end,:)', x0, xf, t, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );
coeffs_x2 = coeffs_x1(2:end);
x2 = cos( acos(t) * [0:Nx2-1] ) * coeffs_x2;
U_full = extract_controls( [x1 x2 ]', 2/dt + 1, t, 1, 1, 9.8, 2, @mass_func, @cor_func, @gravity_func);
u = U_full(2, :);
ode_func = @(tau, x) single_pendulum_dynamics(tau, x, u, t, 1, 1, 9.8);
[t_sol, x_fwd] = ode45(ode_func, t, x0, options);


% ODE System
function cout = odec(s, pcoeffs_x2, t, dt, g, l, x0, xf, dntt, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all)
% Extracting coefficients for x1 (recall x1 is the integral of x2 and
% x2( t, s ) = \sum_i c_i(s) T_i(x)) because of the constraints on x1
% at t = -1 and t = 1, two of the coefficients of x1 are known (in
% particular the integration constant and c_0. We will use these
% arguments to build the list of coeffients for x1
N = length( pcoeffs_x2 ); % note this doesn't include c_0 in x_2 and doesn't include the integration constant
Nx2 = N + 3; % number of chebyshev coefficients in x2  


[ coeffs_x1, x1 ] = chebcoeffint( pcoeffs_x2, x0, xf, t, Int_optcoeffs, x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all );

coeffs_x2 = coeffs_x1(2:end);

% computing x2 and d^2x2/dt2 evaluated at t
x2 = cos( acos(t) * [0:Nx2-1] ) * coeffs_x2;
x2_tt = dntt( t, coeffs_x2 );

% computing integrand except for T_i
partial_int = 2/pi * ( x2_tt - g/l * sin(x1) .* x2 ) .* sqrt( 1 - t.^2 ).^(-1);
% computing integral with T_i and throwing away endpoints that blow up
cout = ( cos( acos(t( 2:end-1 )) * [3:Nx2-1] ) )' * ( partial_int( 2:end-1 ) ) .* dt;

sc = ( x2_tt - g/l .* sin(x1) .* x2 );


fprintf('Time step = %f, Stopping Criterion = %f, x0 = %f, dx0 = %f, xf = %f, dxf = %f\n', s,  norm( cout ), x1(1), x2(1), x1(end), x2(end) );

% norm(( x2_tt - g/l * sin(x1) .* x2 ))
% s
end
