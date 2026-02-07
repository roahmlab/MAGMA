clear; close all; clc;

Y0 = [0; 0; 0];
Yf = [1; 0; 0];
N = 200; % number of discretization points in t
T = 1;

h = T / (N - 1); % delta_t in my notes
tspan = (0 : 1 : N-1) * h;

[A_1, b_1] = get_A_b(Y0, Yf, N, T);
% fprintf("N: %d, T: %f, cond(A): %f\n", N, T, cond(A));
[A_2, b_2] = get_A_b(Y0, Yf, N, T/5);

% y_vec = A\b; % does this make sense?
% err_inv = norm(A*y_vec - b);
[y_vec_1, err_inv_1] = get_y_err(A_1, b_1);
[y_vec_2, err_inv_2] = get_y_err(A_2, b_2);

err_inv_1
err_inv_2
cond(A_1)
cond(A_2)
% fprintf("Error by the best vector approximation %f \n", err_inv)


%%
% extract states
[y1_sol, y3_sol] = extract_states(Y0, Yf, y_vec_1);

% figure(2);
% plot(tspan, y3_sol);
% title("control u")
% 
% figure(4);
% plot(tspan, y1_sol);    
% title("x1 pde solution");


%%
% now we use the controls on the real system and see if we get the same
% trajectories
x0 = Y0(1);

[t_sim, x_sim] = ode45( ...
    @(t,y) get_interp_control(tspan, y3_sol, t), ...
    tspan, x0);


% plotting results
figure(1)
plot(tspan, y1_sol); hold on;
plot(tspan, x_sim);
title("x1 pde solution");
legend("lambda solution", "lambda forward simulated");
title("Lambda solution: state x1");
% 
% figure(2);
% plot(tspan, y3_sol);
% title("control u")
% 
% figure(4);
% plot(tspan, y1_sol);
% title("x1 pde solution");
% 
% figure(3);
% plot(t_sim, x_sim);
% title("x1 forward simulated");

%% helper functions

function [y_vec, err] = get_y_err(A, b)
    tic;
    y_vec = A\b; % does this make sense?
    toc
    err = norm(A*y_vec - b);
end

function [A, b] = get_A_b(Y0, Yf, N, T)
    h = T / (N - 1); % delta_t in my notes
    n_cols = 2 * (N - 2);

    % boundary condition left
    lhs_b_left = [
        Y0(3)/2 + Y0(1) / h;
        -Y0(3)/h^2;
        -Y0(1)/h^2 - Y0(3)/(2*h);
    ];

    % fix
    lhs_b_left(2) = 2 * lhs_b_left(2);
    lhs_b_left(3) = 2 * lhs_b_left(3);

    rhs_b_left = zeros(3, n_cols);
    rhs_b_left(1 : 3, 1 : 4) = [
        0, -1, 1/h, -1/2;
        0, -2/h^2, 0, 1/h^2;
        % -2/h^2, 0, 1/h^2, -1/(2*h^2);
        -2/h^2, 0, 1/h^2, -1/(2*h);
    ];

    % fix
    rhs_b_left(2, 1 : 4) = 2 * rhs_b_left(2, 1 : 4);
    rhs_b_left(3, 1 : 4) = 2 * rhs_b_left(3, 1 : 4);

    % middle points
    lhs_b_mid = zeros(3 * (N - 4), 1);
    rhs_b_mid = zeros(3 * (N - 4), n_cols);

    mask = [
        -1/h, -1/2, 0, -1, 1/h, -1/2;
        0, 1/h^2, 0, -2/h^2, 0, 1/h^2;
        1/h^2, 1/(2*h), -2/h^2, 0, 1/h^2, -1/(2*h);
    ];

    % fix
    mask(2, :) = 0.01 * mask(2, :); % If I replace 2 by 0.01 it works...
    mask(3, :) = 2 * mask(3, :);
    

    for i = 1 : N - 4
        v_ini = (i-1)*3 + 1;
        v_fin = v_ini + 2;
        h_ini = (i-1)*2 + 1;
        h_fin = h_ini + 5;
        % sprintf("i: %d, (%d : %d, %d : %d)\n", i, v_ini, v_fin, h_ini, h_fin)
        rhs_b_mid(v_ini : v_fin, h_ini : h_fin ) = mask;
    end


    % boundary condition right
    lhs_b_right = [
        -Yf(1)/h + Yf(3)/2;
        -Yf(3)/h^2;
        -Yf(1)/h^2 + Yf(3)/(2*h);
    ];
    lhs_b_right(2) = 2 * lhs_b_right(2);
    lhs_b_right(3) = 2 * lhs_b_right(3);

    rhs_b_right = zeros(3, n_cols);
    rhs_b_right(1 : 3, n_cols-3 : n_cols) = [
        -1/h, -1/2, 0, -1;
        0, 1/h^2, 0, -2/h^2;
        1/h^2, 1/(2*h), -2/h^2, 0;
    ];
    rhs_b_right(2 : 3, n_cols-3 : n_cols) = 2 * rhs_b_right(2 : 3, n_cols-3 : n_cols);

    % putting everything together
    % A = zeros(3 * (N-2), (N-2)*2);
    A = [rhs_b_left; rhs_b_mid; rhs_b_right];

    b = [lhs_b_left; lhs_b_mid; lhs_b_right];
end

function u = get_interp_control(t_all, u_all, t)
    u = interp1(t_all, u_all, t);
end

% this is hard-coded for this specific case
function [x1_traj, u_traj] = extract_states(y0, yf, y_vec)
    x1_traj = [y0(1); y_vec(1:2:length(y_vec), :); yf(1)];
    u_traj = [y0(3); y_vec(2:2:length(y_vec), :); yf(3)];
end



































