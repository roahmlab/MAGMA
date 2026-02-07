% try to apply the lambda method to an arbitrary linear system
close all; clear; clc;
% MODIFY HERE
nx = 2;
nu = 2;
A_num = [1, 2; 3, 4];
B_num = diag([1, 1]);
Y0 = [0; 0; 0; 0];
Yf = [1; 1; 0; 0];

% nx = 3;
% nu = 3;
% A_num = magic(nx);
% A_num = [1, 2, 3;
%         4, 5, 6;
%         7, 8, 9
%     ];
% B_num = diag(ones(nu, 1));
% % Y0 = [rand(nx, 1); zeros(nu, 1)];
% Y0 = [zeros(nx, 1); zeros(nu, 1)];
% Yf = [ones(nx, 1); zeros(nu, 1)];
% Yf = [rand(nx, 1) * 3; zeros(nu, 1)];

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
[L, f_vec, A_vec] = get_main_symbolics(A, B, nx, nu);
% for f_vec {y, ydot, A, B}
% for A_vec  {y, ydot, A, B, k}

%% construct the main matrix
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

%% substitute and simplify some things
% A, B

Z = []; % not sure of the shape
b = []; % not sure of the shape

dy_ds_matrix = subs(dy_ds_matrix, [A, B], [A_num, B_num]);
% the symbols inside dy_ds_matrix are (h, k, y_matrix(:))

y_vec_aligned = y_matrix(:, 2 : end - 1);
y_vec_aligned = y_vec_aligned(:); % ordered by time in ascending order
y0_s_aligned = Y0_s(:);
yf_s_aligned = Yf_s(:);

for ii = 2 : size(y_matrix, 2) - 1 % skip boundary conditions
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
    end

end

%% replacing symbols by values
vec_symbolics = [h; y0_s_aligned; yf_s_aligned];
T = 10;
h_num = T / (N - 1);


Z_numeric = double(subs(Z, vec_symbolics, [h_num; Y0; Yf]));
b_numeric = double(subs(b, vec_symbolics, [h_num; Y0; Yf]));

%% solving the system
tspan = (0 : 1 : N-1) * h_num;
y_vec_solution = Z_numeric\b_numeric;
[x_traj, u_traj] = extract_states(Y0, Yf, y_vec_solution, nx, nu);

%% error
err = norm(Z_numeric * y_vec_solution - b_numeric)
%% forward simulate the system
% [t_sim, x_sim] = fwd_simulate(A_num, B_num, u_traj', tspan, Y0(1:nx), tspan);
[t_sim, x_sim] = fwd_simulate(A_num, B_num, u_traj', tspan, Y0(1:nx), [0, T]);

%% plotting
figure(1);
plot(tspan, x_traj(1, :)); hold on;
plot(tspan, x_sim(:, 1));
ylabel("x1");
xlabel("t");
legend("L-method pde solution", "L-method forward simulation");
grid on;
title("State x1")

figure(2);
plot(tspan, x_traj(2, :)); hold on;
plot(tspan, x_sim(:, 2));
ylabel("x2");
xlabel("t");
legend("L-method pde solution", "L-method forward simulation");
grid on;
title("State x2")

pause
%% now let us attempt the trick
Z_num_mod = Z_numeric;
b_numeric_mod = b_numeric;
% scale the rows associated with the not lambda part
step = (nx + nu) * 2;
ini_s1 = 2 * nx + nu;
ini_s2 = 2 * (nx + nu);
s1 = ini_s1 : step : size(Z_numeric, 1);
s2 = ini_s2 : step : size(Z_numeric, 1);
series_u_nl = sort([s1, s2]);

Z_num_mod(series_u_nl, :) = 0.01 * Z_numeric(series_u_nl, :);
% b_numeric_mod(series_u_nl, :)  = 0.01 * b_numeric(series_u_nl, :);
% Z_num_mod = Z_num_mod * 0.01;

% get the solution
y_vec_solution_scaled = Z_num_mod\b_numeric_mod;
[x_traj_scaled, u_traj_scaled] = extract_states(Y0, Yf, y_vec_solution_scaled, nx, nu);
% forward simulate
[t_sim_scaled, x_sim_scaled] = fwd_simulate(A_num, B_num, u_traj_scaled', tspan, Y0(1:nx), tspan);
% plotting
% state x1
figure(3);
plot(tspan, x_traj_scaled(1, :)); hold on;
plot(tspan, x_sim_scaled(:, 1));
ylabel("x1");
xlabel("t");
legend("Ls-method pde solution", "Ls-method forward simulation");
grid on;
title("Ls-method: State x1")
% state x2
figure(4);
plot(tspan, x_traj_scaled(2, :)); hold on;
plot(tspan, x_sim_scaled(:, 2));
ylabel("x2");   
xlabel("t");
legend("Ls-method pde solution", "Ls-method forward simulation");
grid on;
title("Ls-method: State x2")

%% 
pause
%% comparing the control signal of trick vs no trick
% figure(5);
% plot(tspan, u_traj(1, :)); hold on;
% plot(tspan, u_traj_scaled(1, :));
% legend("u1 no scaling trick", "u1 with scaling trick");
% title("u1");
% ylabel("u1");
% xlabel("time");
% grid on;

% figure(6);
% plot(tspan, u_traj(2, :)); hold on;
% plot(tspan, u_traj_scaled(2, :));
% legend("u2 no scaling trick", "u2 with scaling trick");
% title("u2");
% ylabel("u2");
% xlabel("time");
% grid on;

%% LB method: scaling both sides
Z_num_lb = Z_numeric;
b_num_lb = b_numeric;
% scale the rows associated with the not lambda part
s1 = 6 : 8 : size(Z_num_lb, 1);
s2 = 8 : 8 : size(b_num_lb, 1);
series_u_nl = sort([s1, s2]);
% scaling both sides(shouldn't have any effect)
Z_num_lb(series_u_nl, :) = 0.0 * Z_num_lb(series_u_nl, :);
b_num_lb(series_u_nl, :) = 0.0  * b_num_lb(series_u_nl, :);
% get the solution
y_vec_sol_lb = Z_num_lb \ b_num_lb;
[x_traj_lb, u_traj_lb] = extract_states(Y0, Yf, y_vec_sol_lb, nx, nu);
% forward simulate
[t_sim_lb, x_sim_lb] = fwd_simulate(A_num, B_num, u_traj_lb', tspan, Y0(1 : nx), tspan);
% plotting Lb method
figure(5);
plot(tspan, x_traj_lb(1, :)); hold on;
plot(tspan, x_sim_lb(:, 1));
ylabel("x1");
xlabel("t");
legend("Lb-method pde solution", "Lb-method forward simulation");
grid on;
title("Lb method: State x1")
% state x2
figure(6);
plot(tspan, x_traj_lb(2, :)); hold on;
plot(tspan, x_sim_lb(:, 2));
ylabel("x2");
xlabel("t");
legend("Lb-method pde solution", "Lb-method forward simulation");
grid on;
title("Lb: State x2")
%% what if we remove the equations that correspond to the control
% the number of equations being removed will be 2 * (N - 2)
Z_cheap = Z_numeric(setdiff(1 : end, series_u_nl), :);
b_cheap = b_numeric(setdiff(1 : end, series_u_nl), :);
y_vec_sol_cheap = Z_cheap \ b_cheap;
[x_traj_cheap, u_traj_cheap] = extract_states(Y0, Yf, y_vec_sol_cheap, nx, nu);
% forward simulate
[t_sim_cheap, x_sim_cheap] = fwd_simulate(A_num, B_num, u_traj_cheap', tspan, Y0(1 : nx), tspan);
% plotting
figure(7);
plot(tspan, x_traj_cheap(1, :)); hold on;
plot(tspan, x_sim_cheap(:, 1));
ylabel("x1");
xlabel("t");
legend("L-cheap-method pde solution", "L-cheap-method forward simulation");
grid on;
title("L-cheap method: State x1")
% state x2
figure(8);
plot(tspan, x_traj_cheap(2, :)); hold on;
plot(tspan, x_sim_cheap(:, 2));
ylabel("x2");
xlabel("t");
legend("L-cheap-method pde solution", "L-cheap-method forward simulation");
grid on;
title("Lb: State x2")

%%
% it seems to work
% do the forward simulation and compare
% then try the trick if it fails
% if it works stop and start thinking of what the trick is doing to 
% the convergence of the algo?
% then try "harder" linear systems
% then try the same with a simple nonlinear
%% helper functions
function [t_sim, x_sim] = fwd_simulate(A, B, u_traj, t_traj, x0, tspan)
    function [x_next] = dynamics(t, x)
        u_interp = get_interp_control(t_traj, u_traj, t);
        x_next = A*x + B*u_interp';
    end
    [t_sim, x_sim] = ode45(@(t, x) dynamics(t, x), tspan, x0);
end

function [x_traj, u_traj] = extract_states(y0, yf, y_vec, nx, nu)
    % make_series = @(ini) ini : nx+nu : length(y_vec);
    % series_x = [];
    % for ii = 1 : nx
    %     series_x = [series_x, make_series(ii)];
    % end
    % series_x = sort(series_x);

    s1 = 1 : 4 : length(y_vec);
    s2 = 2 : 4 : length(y_vec);
    series_x = sort([s1, s2]);
    
    s3 = 3 : 4 : length(y_vec);
    s4 = 4 : 4 : length(y_vec);
    series_u = sort([s3, s4]);

    % series_u = [];
    % for ii = nx + 1 : nx + nu
    %     series_u = [series_u, make_series(ii)]; 
    % end
    % series_u = sort(series_u);

    x_traj = [y0(1 : nx), reshape(y_vec(series_x), nx, []) , yf(1 : nx)];
    u_traj = [y0(nx + 1 : end), reshape(y_vec(series_u), nu, []) , yf(nx + 1 : end)];
end

function u = get_interp_control(t_all, u_all, t)
    u = interp1(t_all, u_all, t);
end

% function to obtain f, A symbolically. Here f, A refer to the vectors
% of the pde we want to solve
function [L, f_vec, A_vec] = get_main_symbolics(A, B, nx, nu)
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




















