% This is mostly a copy of `lambda_any_linear_system.m`

close all; clear; clc;
% MODIFY HERE
nx = 2;
nu = 2;
A_num = [1, 2; 3, 4];
% A_num = [1, 0; 0, 0];
rank(A_num)

B_num = diag([1, 1]);
% B_num = [1; 0];
rank(ctrb(A_num, B_num))
Y0 = [0; 0; 0; 0];
Yf = [1; 0; 0; 0];
% Y0 = [0; 0; 0];
% Yf = [1; 0; 0];

A = sym("A", [nx, nx], 'real');
B = sym("B", [nx, nu], 'real');
xi_s = sym('x_ini', [nx, 1], 'real');
xf_s = sym('x_fin', [nx, 1], 'real');
ui_s = sym('u_ini', [nu, 1], 'real');
uf_s = sym('u_fin', [nu, 1], 'real');

% for the augmented dynamics
syms k 'real'; % lambda
N = 15;
syms h 'real'; % delta t

y_matrix = sym('y_mat', [nx + nu, N - 2], 'real'); % 1st and last are BCs
Y0_s = [xi_s; ui_s];
Yf_s = [xf_s; uf_s];
y_matrix = [Y0_s, y_matrix, Yf_s];

%% obtaining lagrangian and its partials symbolically
[L, pL_pyd, pL_py, f_vec, A_vec] = get_main_symbolics(A, B, nx, nu);

%% Solve the system using pdepe

% Parameters
m = 0;
T = 1;
Nt = N;
Ns = 200;
smax = 1000;
k_num = 50000;
tstack = linspace(0, T, N);
s_mesh = [0 logspace(-4, log10(smax), Ns-1)];
opts_pde = odeset('AbsTol', 1e-4);

% Solving the pde
sol = my_pdepe(m, ...
    @(t, s, y, DyDt) get_pde(t, s, y, DyDt, A_num, B_num, nx, nu, k_num, f_vec, A_vec), ...
    @(t) get_ic(t, Y0, Yf, T, nx, nu),...
    @(tl, xl, tr, xr, s) get_bc(tl, xl, tr, xr, s, Y0, Yf), ...
    tstack,...
    s_mesh,...
    opts_pde);
tspan_pdepe = 0 : T / (N - 1) : T;

% hard-coded for the 2x2 system
x_traj = [sol(end, :, 1)', sol(end, :, 2)'];
u_traj = [sol(end, :, 3)', sol(end, :, 4)'];

% forward simulation
[t_sim_pdepe, x_sim_pdepe] = fwd_simulate(A_num, B_num, u_traj, tspan_pdepe, ...
    Y0(1 : nx), tspan_pdepe);

Y_sol = []; % (x1 x2 u1 u2)_t=0, (x1 x2, u1, u2)t=1, ...
for ii = 1 : length(sol(end, :, 1))
    Y_sol = [Y_sol; sol(end, ii, 1); sol(end, ii, 2); sol(end, ii, 3); ...
            sol(end, ii, 4)];
end

figure(1);
plot(tspan_pdepe, x_traj(:, 1)); hold on; 
plot(tspan_pdepe, x_traj(:, 2)); hold on; 
title('pdepe-method solution and forward simulation');
plot(t_sim_pdepe, x_sim_pdepe(:, 1)); hold on; 
plot(t_sim_pdepe, x_sim_pdepe(:, 2)); hold on; 
legend('pdepe solution: x1', 'pdepe solution: x2', ...
     'pdepe fwd simul: x1', 'pdep2 fwd simul x2');
title('pdepe-method forward simulation');
grid on;

%% Now generating the finite-difference equations
y_matrix = sym('y_mat', [nx + nu, N - 2], 'real'); % 1st and last are BCs
Y0_s = [xi_s; ui_s];
Yf_s = [xf_s; uf_s];
y_matrix = [Y0_s, y_matrix, Yf_s];

% construct the main matrix
dy_ds_matrix = sym(zeros([nx + nu, N]));
for ii = 2 : size(y_matrix, 2) - 1
    fprintf("ii: %d \n", ii);
    y_curr = y_matrix(:, ii);
    y_plus = y_matrix(:, ii + 1);
    y_minus = y_matrix(:, ii - 1);

    f_plus_half = f_vec( ...
        get_f_plus_half(y_plus, y_curr), ...
        get_derivative_plus_half(y_plus, y_curr, h), ...
        A, ...
        B);
    
    f_minus_half = f_vec( ...
        get_f_minus_half(y_minus, y_curr), ...
        get_derivative_minus_half(y_curr, y_minus, h), ...
        A, ...
        B);

    A_plus_half = A_vec( ...
        get_f_plus_half(y_plus, y_curr), ...
        get_derivative_plus_half(y_plus, y_curr, h), ...
        A, ...
        B, ...
        k);
    
    A_minus_half = A_vec( ...
        get_f_minus_half(y_minus, y_curr), ...
        get_derivative_minus_half(y_curr, y_minus, h), ...
        A, ...
        B, ...
        k);

    num_p1 = f_plus_half - f_minus_half;
    num_p2 = (A_plus_half + A_minus_half) * (h / 2);
    dy_ds_matrix(:, ii) = (num_p1 + num_p2) / h;
end

% Obtain Z, b: we want to solve Zx = b
Z = [];
b = [];
Z_lambda = [];
Z_not_lambda = [];

dy_ds_matrix = subs(dy_ds_matrix, [A, B], [A_num, B_num]);

y_vec_aligned = y_matrix(:, 2 : end - 1); % ignore initial and final condition
y_vec_aligned = y_vec_aligned(:); % ordered by time in ascending order
y0_s_aligned = Y0_s(:);
yf_s_aligned = Yf_s(:);

for ii = 2 : size(y_matrix, 2) - 1 % skip the boundary condition
    fprintf("ii: %d \n", ii);
    for jj = 1 : (nx + nu)
        % iterate through the states
        part = dy_ds_matrix(jj, ii);
        p_lambda = jacobian(part, k); % scalar
        p_not_lambda = simplify(part - k * p_lambda);

        mat_rhs = [jacobian(p_lambda, y_vec_aligned); ...
                   jacobian(p_not_lambda, y_vec_aligned)];
        mat_lhs = [...
            jacobian(p_lambda, y0_s_aligned) * y0_s_aligned - ...
            jacobian(p_lambda, yf_s_aligned) * yf_s_aligned;...

            jacobian(p_not_lambda, y0_s_aligned) * y0_s_aligned - ...
            jacobian(p_not_lambda, yf_s_aligned) * yf_s_aligned;...
            ];
        Z = [Z; mat_rhs];
        b = [b; mat_lhs];
        Z_lambda = [Z_lambda; p_lambda];
        Z_not_lambda = [Z_not_lambda; p_not_lambda];
    end
end

%% Replace values from the solution in pdepe and see if make Z_lambda identically equal to zero
vec_symbolics = [h; y0_s_aligned; yf_s_aligned];
h_num = T / (N - 1);
Z_lambda_num = subs(Z_lambda, vec_symbolics, [h_num; Y0; Yf]);
%% Helper functions
function [t_sim, x_sim] = fwd_simulate(A, B, u_traj, t_traj, x0, tspan)
    function [x_next] = dynamics(t, x)
        u_interp = get_interp_control(t_traj, u_traj, t);
        x_next = A*x + B*u_interp';
    end
    [t_sim, x_sim] = ode45(@(t, x) dynamics(t, x), tspan, x0);
end

function u = get_interp_control(t_all, u_all, t)
    u = interp1(t_all, u_all, t);
end

function [c, f, a] = get_pde(t, s, y, DyDt, A_num, B_num, nx, nu, k, f_vec, A_vec)
    c = ones(nx + nu, 1);
    f = f_vec(y, DyDt, A_num, B_num);
    a = A_vec(y, DyDt, A_num, B_num, k);
end

function [pl, ql, pr, qr] = get_bc(tl, xl, tr, xr, s, Y0, Yf)
    % hard coded for this example
    pl = xl - Y0;

    ql = zeros(size(Y0, 1), 1);
    
    pr = xr - Yf;
    qr = zeros(size(Yf, 1), 1);
end

function yt_0 = get_ic(t, Y0, Yf, T, nx, nu)
    yt_0 = Y0 + t * ( Yf - Y0 ) / T;
    % for controls we need a sinusoid
    yt_0(nx + 1 : nx + nu) = yt_0(nx + 1 : nx + nu) + sin(pi * (t/T));

    % yt_0(3) = Y0(3) + sin(pi * (t/T)); 
    % yt_0(4) = Y0(4) + sin(pi * (t/T));
    % what happens if you start with
    % an unfeasible trajectory?
end


function [L, pL_pyd, pL_py, f_vec, A_vec] = get_main_symbolics(A, B, nx, nu)
    % (A, B) from the system dynamics
    f_vec = [];
    A_vec = [];
    % symbolics
    k = sym('k', [1, 1], 'real');
    ydot = sym('yd', [nx + nu, 1], 'real');
    y = sym('y', [nx + nu, 1], 'real');
    x = y(1 : nx);
    u = y(nx + 1 : end);
    G = diag([k * ones(1, nx), ones(1, nu)]);
    G_inv = diag([(1/k) * ones(1, nx), ones(1, nu)]);      
    Fd = [A*x + B*u; zeros(nu, 1)];
    F = [zeros(nx, nu); eye(nu, nu)];
    L = (ydot - Fd)' * G * (ydot - Fd);
    pL_pyd = jacobian(L, ydot)'; % row vector
    pL_py = jacobian(L, y)'; % row vector
    % get output
    f_vec = simplify(G_inv * pL_pyd);
    A_vec = simplify(- G_inv * pL_py);

    f_vec = matlabFunction(f_vec, "Vars", {y, ydot, A, B});
    A_vec = matlabFunction(A_vec, "Vars", {y, ydot, A, B, k});
    pL_pyd = matlabFunction(pL_pyd, "Vars", {y, ydot, A, B, k});
    pL_py = matlabFunction(pL_py, "Vars", {y, ydot, A, B, k});
end

function f_plus_half = get_f_plus_half(f_plus, f_curr)
    % assumes constant delta t
    f_plus_half = f_curr + (f_plus - f_curr) / 2;
end

function f_minus_half = get_f_minus_half(f_minus, f_curr)
    f_minus_half = f_minus + (f_curr - f_minus) / 2;
end

function df_dt = get_derivative_plus_half(f_plus, f_curr, h)
    % dy(i+1/2, s) /dt
    df_dt = (f_plus - f_curr) / h;
end

function df_dt = get_derivative_minus_half(f_curr, f_minus, h)
% dy(i-1/2, s) / dt
    df_dt = (f_curr - f_minus) / h;
end
