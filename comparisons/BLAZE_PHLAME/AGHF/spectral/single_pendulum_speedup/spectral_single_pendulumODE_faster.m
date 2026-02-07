% We will precompute the time depending functions into a big a matrix
% with the aim of computing things faster.
close; clear; clc;

N = 10; % number of chebyshev coefficients
Nx2 = N + 3; % number of chebishev coefficients in x2
Nx1 = N + 4; % number of chebyshev coefficients in x1
dt = 1e-3;
t = ( - 1 : dt : 1)';
g = 9.81; % gravity
l = 1.0; % length of the pendulum
x0 = [ -pi/2; 0]; % Initial state at t = -1;
xf = [ pi/2; 0]; % Final state at t = 1;

% helper functions
syms r
syms c [Nx2 1]

%% dntt but without c
dntt_ex = matlabFunction( ...
    simplify( diff( cos( acos(r) * [ 0:(Nx2-1) ] ), r, 2 ), 'Steps', 100 ), ...
    'Vars', { r } );
dntt_mat = apply_func_to_vector(dntt_ex, t);

% Int_optcoeffs_ex = matlabFunction( simplify( int( cos( acos(r) * [ 3:(Nx2-1) ] ), r ), 'Steps', 100 ), ...
%     'Vars', { r } );
% Int_optcoeffs_mat = apply_func_to_vector(Int_optcoeffs_ex , t);
% 
% x_optcoeffs_ex = matlabFunction( simplify( cos( acos(r) * [ 3:(Nx2-1) ] ), 'Steps', 100 ), ...
%     'Vars', { r } );
% x_opt_coeffs_mat = apply_func_to_vector(x_optcoeffs_ex , t);

Int_all = matlabFunction( simplify( int( cos( acos(r) * [ 0:(Nx2-1) ] ), r ), 'Steps', 100 ), 'Vars', r );
Int_all_mat = apply_func_to_vector(Int_all, t);

%% not sure which I won't use anymore
% dntt = matlabFunction( simplify( diff( cos( acos(r) * [ 0:(Nx2-1) ] ) * c, r, 2 ), 'Steps', 100 ), 'Vars', { r c } );
Int_optcoeffs = matlabFunction( simplify( int( cos( acos(r) * [ 3:(Nx2-1) ] ) * c(4:(Nx2)), r ), 'Steps', 100 ), 'Vars', { r c } );
x_optcoeffs = matlabFunction( simplify( cos( acos(r) * [ 3:(Nx2-1) ] ) * c(4:(Nx2)), 'Steps', 100 ), 'Vars', { r c } );
Int_bccoeffs = matlabFunction( simplify( int( cos( acos(r) * [ 0:2 ] ), r ), 'Steps', 100 ), 'Vars', { r } );
x_bccoeffs = matlabFunction( simplify( cos( acos(r) * [ 0:2 ] ), 'Steps', 100 ), 'Vars', { r } );
% Int_all = matlabFunction( simplify( int( cos( acos(r) * [ 0:(Nx2-1) ] ), r ), 'Steps', 100 ), 'Vars', r );

init_coeffs = zeros(N,1);
s_span = [0, 1];
options = odeset('RelTol', 1e-4, 'AbsTol', 1e-4);

tic;
[ tau, sol] = ode15s(@(s, x) odec(s, x, t, dt, g, l, x0, xf, dntt_mat, Int_optcoeffs, ...
                                  x_optcoeffs, Int_bccoeffs, x_bccoeffs, Int_all_mat), ...
                    s_span, init_coeffs, options);
t_fin = toc;
t_fin
%% Move to common functions later
function [matrix] = apply_func_to_vector(func, values)
    % func is a function handle
    % values: column vector
    temp_res = func(values(1));
    n_cols = length(temp_res);
    matrix = zeros(length(values), n_cols);
    for ii = 1 : length(values)
        matrix(ii, :) = func(values(ii));
    end
end

% ODE System
function cout = odec(s, pcoeffs_x2, t, dt, g, l, x0, xf, dntt_mat, Int_optcoeffs, x_optcoeffs, ...
    Int_bccoeffs, x_bccoeffs, Int_all_mat)
    % Extracting coefficients for x1 (recall x1 is the integral of x2 and
    % x2( t, s ) = \sum_i c_i(s) T_i(x)) because of the constraints on x1
    % at t = -1 and t = 1, two of the coefficients of x1 are known (in
    % particular the integration constant and c_0. We will use these
    % arguments to build the list of coeffients for x1

    % note this doesn't include c_0 in x_2 and doesn't include the integration constant
    N = length( pcoeffs_x2 );
    Nx2 = N + 3; % number of chebyshev coefficients in x2  
    
    
    [ coeffs_x1, x1 ] = chebcoeffint_faster( pcoeffs_x2, x0, xf, t, Int_optcoeffs, x_optcoeffs, ...
        Int_bccoeffs, x_bccoeffs, Int_all_mat );
    
    coeffs_x2 = coeffs_x1(2:end);
    
    % computing x2 and d^2x2/dt2 evaluated at t
    x2 = cos( acos(t) * [0:Nx2-1] ) * coeffs_x2;
    % x2_tt = dntt( t, coeffs_x2 );
    x2_tt = dntt_mat * coeffs_x2;
    
    % computing integrand except for T_i
    partial_int = 2/pi * ( x2_tt - g/l * sin(x1) .* x2 ) .* sqrt( 1 - t.^2 ).^(-1);
    % computing integral with T_i and throwing away endpoints that blow up
    cout = ( cos( acos(t( 2:end-1 )) * [3:Nx2-1] ) )' * ( partial_int( 2:end-1 ) ) .* dt;
    
    sc = ( x2_tt - g/l .* sin(x1) .* x2 );
    
    
    fprintf('Time step = %f, Stopping Criterion = %f, \n', s,  norm( cout ));
    
    % norm(( x2_tt - g/l * sin(x1) .* x2 ))
    % s
    end