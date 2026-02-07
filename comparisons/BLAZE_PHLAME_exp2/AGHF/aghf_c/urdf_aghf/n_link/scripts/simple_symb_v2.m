
close all; clear; clc;
% dynamics of this simple system xdot = [1; 0] u , xdot = A * u

A = [1; 0];
xi = [0; 0];
xf = [1; 0];
Y0 = [0; 0; 0];
Yf = [1; 0; 0];

% for the augmented dynamics system
syms k 'real'; % lambda
y_s = sym('y', [3, 1], 'real');
yd_s = sym('yd', [3, 1], 'real');

G = diag([k, k, 1]);
G_inv = diag([1/k, 1/k, 1]);
Fd = [y_s(3); 0; 0];
F = [0; 1];
L = (yd_s - Fd)' * G * (yd_s - Fd);

pL_py = simplify(jacobian(L, y_s))'; % column
pL_py_d = simplify(jacobian(L, yd_s))'; % col

f = G_inv * pL_py_d;
A = -G_inv * pL_py;


%%
N = 200; % number of discrete points, the first one corresponds 
% to the initial condition and the last one the the final condition

syms h 'real'; % delta t
% these matrices are for the numerical method
% y_matrix = sym('y_mat', [3, N - 2]);
% dy_ds_matrix = sym('yd_mat', [3, N - 2]);
% y_matrix = [Y0, y_matrix, Yf];
% dy_ds_matrix = [zeros(3, 1), dy_ds_matrix, zeros(3, 1)];

y_matrix = sym('y_mat', [3, N-2], 'real'); % first and last col are BCs
Y0_s = sym("Y0", [3, 1], 'real');
Yf_s = sym("Yf", [3, 1], 'real');
y_matrix = [Y0_s, y_matrix, Yf_s];

% dy_ds_matrix = sym('yd_mat', [3, N]); % first and last col are BCs
dy_ds_matrix = sym(zeros([3, N]));

for ii = 2 : size(y_matrix, 2) - 1 % ignore boundary conditions
    y_curr = y_matrix(:, ii);
    y_plus = y_matrix(:, ii + 1);
    y_minus = y_matrix(:, ii - 1);

    f_plus_half = 2 * [
        get_derivative_plus_half(y_plus(1), y_curr(1), h) ...
            - get_f_plus_half(y_plus(3), y_curr(3));
        get_derivative_plus_half(y_plus(2), y_curr(2), h);
        get_derivative_plus_half(y_plus(3), y_curr(3), h);
    ];

    f_minus_half = 2 * [
        get_derivative_minus_half(y_curr(1), y_minus(1), h) ...
            - get_f_minus_half(y_minus(3), y_curr(3));
        get_derivative_minus_half(y_curr(2), y_minus(2), h);
        get_derivative_minus_half(y_curr(3), y_minus(3), h);
    ];

    A_plus_half = [
        0;
        0;
        2 * k * (get_derivative_plus_half(y_plus(1), y_curr(1), h) - ...
            get_f_plus_half(y_plus(3), y_curr(3)) ...
        );
    ];

    A_minus_half = [
        0;
        0;
        2 * k * (get_derivative_minus_half(y_curr(1), y_minus(1), h) - ...
        get_f_minus_half(y_minus(3), y_curr(3)) ...
        );
    ];
    
    num_p1 = f_plus_half - f_minus_half;
    num_p2 = (A_plus_half + A_minus_half) * (h / 2);

    % dy_ds_matrix(:, ii) = simplify((num_p1 + num_p2) / h);
    dy_ds_matrix(:, ii) = (num_p1 + num_p2) / h;
end

%%
% form the matrices Z, b to solve Zx = b
Z = sym(zeros(3*N, 2 * (N - 2)));
b = sym(zeros(3*N, 1));

y_vec_aligned = y_matrix([1, 3], :); % aliged to my notes
y_vec_aligned = reshape(y_vec_aligned, [2 * N, 1]);
y_vec_aligned = y_vec_aligned(3 : end - 2, 1);

y0_s_aligned = Y0_s([1, 3]);
yf_s_aligned = Yf_s([1, 3]);
%% assembling Z, b


for ii = 2 : size(y_matrix, 2) - 1 % ignore boundary conditions
    fprintf("ii: %d \n", ii);
    p1 = dy_ds_matrix(1, ii); % related to y1, we ignore evolution of y2
    p2 = dy_ds_matrix(3, ii); % related to y3
    p2_lambda = jacobian(p2, k);
    p2_not_lambda = simplify(p2 - k * p2_lambda);

    row_c_rhs = jacobian(p1, y_vec_aligned);
    row_b_rhs = jacobian(p2_not_lambda, y_vec_aligned);
    row_a_rhs = jacobian(p2_lambda, y_vec_aligned);

    row_c_lhs = -jacobian(p1, y0_s_aligned) * y0_s_aligned ...
                -jacobian(p1, yf_s_aligned) * yf_s_aligned;
    row_b_lhs = -jacobian(p2_not_lambda, y0_s_aligned) * y0_s_aligned ...
                -jacobian(p2_not_lambda, yf_s_aligned) * yf_s_aligned;
    row_a_lhs = -jacobian(p2_lambda, y0_s_aligned) * y0_s_aligned ...
                -jacobian(p2_lambda, yf_s_aligned) * yf_s_aligned;
    
    % to choose the correct row
    jj = ii - 1;
    r1 = (jj - 1) * 3 + 1;
    r2 = (jj - 1) * 3 + 2;
    r3 = (jj - 1) * 3 + 3;
    
    Z(r1, :) = row_a_rhs;
    Z(r2, :) = row_b_rhs;
    Z(r3, :) = row_c_rhs;

    b(r1) = row_a_lhs;
    b(r2) = row_b_lhs;
    b(r3) = row_c_lhs;
end

%% replacing symbols by values
vec_symbolics = [h; y0_s_aligned; yf_s_aligned ];
T = 10;
h_num = T / (N - 1);

Z_numeric = double(subs(Z, vec_symbolics, [h_num; Y0([1, 3]); Yf([1, 3]) ]));
b_numeric = double(subs(b, vec_symbolics, [h_num; Y0([1, 3]); Yf([1, 3]) ]));

% fix?
b_numeric = b_numeric(1 : end - 6);
Z_numeric = Z_numeric(1 : end - 6, :);
%% solving the system
tspan = (0 : 1 : N-1) * h_num;

[y_vec_sol, err_sol] = get_y_err(Z_numeric, b_numeric);
% extract the states
[y1_sol, y3_sol] = extract_states(Y0, Yf, y_vec_sol);

% simulating the system
x0 = Y0(1);
[t_sim, x_sim] = ode45( ...
    @(t,y) get_interp_control(tspan, y3_sol, t), ...
    tspan, x0);

% plotting results
figure(1)
plot(tspan, y1_sol); hold on;
plot(tspan, x_sim);
title("x1 pde solution");
legend("pde solution", "forward simulated");
title("state x1");
%% helper functions
function u = get_interp_control(t_all, u_all, t)
    u = interp1(t_all, u_all, t);
end

% this is hard-coded for this specific case
function [x1_traj, u_traj] = extract_states(y0, yf, y_vec)
    x1_traj = [y0(1); y_vec(1:2:length(y_vec), :); yf(1)];
    u_traj = [y0(3); y_vec(2:2:length(y_vec), :); yf(3)];
end


function [y_vec, err] = get_y_err(A, b)
    y_vec = A\b; % does this make sense?
    err = norm(A*y_vec - b);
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




















