% TODO:
% - RK4 integration scheme [x]
% - Implement it for the RHS lambda method
% - Understand the lagrange multipliers argument to solve(must be similar
% to when optimizing). [ ]
% - Make it work for an arbitrary g(), right now it works only for scalar
% valued g.

%% forward simulating the example 4.1 pg 110.
close all;
clear all;
clc;

% N = 1e3;
% M = 4;
% y0 = [0; 0; 1; 1];
% h = 0.1;
% tol = 1e-6;
% 
% y_curr = y0;
% y_cont = zeros(M, N);
% err_g_vec = zeros(N);
% for ii = 1 : N
%     [y_next, y_tilde_next, n_iter, err_g] = standard_projection_step(@f_ex_41, @g_ex_41, h, @rk4,...
%         tol, y_curr, @jacobian_g_ex_41);
%     y_cont(:, ii) = y_next;
%     y_curr = y_next;
%     err_g_vec(ii) = err_g;
% end
% 
% figure(1);
% subplot(2, 2, 1);
% plot(y_cont(1, :));
% subplot(2, 2, 2);
% plot(y_cont(2, :));
% subplot(2, 2, 3);
% plot(y_cont(3, :));
% subplot(2, 2, 4);
% plot(y_cont(4, :));
% 
% figure(2);
% plot(err_g_vec)
% 
% figure(3);
% plot(y_cont(3, :).^2 + y_cont(4, :).^2 )

%% Extending the lambda method: for the single pendulum

% importing helper functinos...
s_aghf = makefuns_aghf();
f_plot = makefuns_plot();

% constants
FP_BASE = '/home/cesarramos/repos/AGHF';
urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/single_pend_v1.urdf";
NB = 1;
Nact = 1;
T = 1.0;
Y0 = [-pi/2; 0; 0];
Yf = [0; 0; 0];
Nt = 20;
Ns = 200;
mass = 1;
l = 1;
tol_pde = 1e-2;
folder_sym = 'sym_generated';
mass_fn = 'D_1link_Ac_sg';
cor_fn = 'C_1link_Ac_sg';   
gravity_fn = 'G_1link_Ac_sg';
partial_lagr_fn = 'dL_dy_1link_arm';
sel_mode = "symbolic";
smax = 10000;
k = 5e6;
k_num = k;
% Solve aghf
aghf = aghf_method(NB, Nact, T, Y0, Yf, Nt, Ns, smax, k, tol_pde, @pde_ic);
aghf.init_symb(mass, l, folder_sym, mass_fn, cor_fn, gravity_fn, partial_lagr_fn);
res = aghf.get_res(sel_mode);

% Get results 
[Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol] = aghf.get_result_Y(res.sol);
X_sol = X_sol.';

% Forward simulate
[t, X_ode] = aghf.get_fwd_dyn(sel_mode, Y_sol);

% Plot q1 q1_dot
f_plot.plot_trajectory(Y_sol, X_ode, [], [], 1, 1, res, []);
f_plot.plot_trajectory(Y_sol, X_ode, [], [], 2, 2, res, []);

%% We obtain dy_ds matrix symbolicallly(the right hand side of the pde)

% constants
nx = 2 * NB;
nu = Nact;
N = Nt;
% N = 100;

% functions for the pde rhs
[f_vec, A_vec] = get_main_symbolics(nx, nu, aghf);

% symbols
xi_s = sym('x_ini', [nx, 1], 'real');
xf_s = sym('x_fin', [nx, 1], 'real');
ui_s = sym('u_ini', [nu, 1], 'real');
uf_s = sym('u_fin', [nu, 1], 'real');
syms k 'real'; % lambda
syms h 'real'; % delta t
y_matrix = sym('y_mat', [nx + nu, N - 2], 'real'); % 1st and last are BCs
Y0_s = [xi_s; ui_s];
Yf_s = [xf_s; uf_s];
y_matrix = [Y0_s, y_matrix, Yf_s];

% construct the rhs of the system of odes symbolically(what we call H())
% the first and last column is 0 because we do not deform the initial
% and final condition.
dy_ds_matrix = sym(zeros([nx + nu, N]));
for ii = 2 : size(y_matrix, 2) - 1
    fprintf("Constructing `dy_ds_matrix` \t ii: %d \n", ii);
    y_curr = y_matrix(:, ii);
    y_plus = y_matrix(:, ii + 1);
    y_minus = y_matrix(:, ii - 1);

    f_plus_half = f_vec( ...
        get_f_plus_half(y_plus, y_curr), ...
        get_derivative_plus_half(y_plus, y_curr, h));
    
    f_minus_half = f_vec( ...
        get_f_minus_half(y_minus, y_curr), ...
        get_derivative_minus_half(y_curr, y_minus, h));

    A_plus_half = A_vec( ...
        get_f_plus_half(y_plus, y_curr), ...
        get_derivative_plus_half(y_plus, y_curr, h), k);
    
    A_minus_half = A_vec( ...
        get_f_minus_half(y_minus, y_curr), ...
        get_derivative_minus_half(y_curr, y_minus, h), k);

    num_p1 = f_plus_half - f_minus_half;
    num_p2 = (A_plus_half + A_minus_half) * (h / 2);
    dy_ds_matrix(:, ii) = (num_p1 + num_p2) / h;
    dy_ds_matrix(:, ii) = dy_ds_matrix(:, ii);
end

% Each "block of rows" of dy_ds_matrix is of the form
% dy_ds(:, ii) = k * M_mat(:, ii)  + N_mat(:, ii)
% In this part we extract M_mat(.) and N_mat(.) and
% then form M_vec = M_mat(:), N_vec = N_mat(:)

n_entries = (size(y_matrix, 2) - 2) * (nx + nu);
% M_vec = sym(zeros(n_entries, 1));
% N_vec = sym(zeros(n_entries, 1));
M_vec = [];
N_vec = [];

% THIS PART OF THE CODE IS BAD: jacobian could be use better,
% the inner loop can be removed, arrays can be preallocated
for ii = 2 : size(y_matrix, 2) - 1
    fprintf("Constructing `M_mat` and `N_mat` \t ii: %d \n", ii);
    for jj = 1 : (nx + nu)
        part = dy_ds_matrix(jj, ii);
        p_lambda = jacobian(part, k);
        p_not_lambda = simplify(part - k * p_lambda);
        M_vec = [M_vec; p_lambda];
        N_vec = [N_vec; p_not_lambda];
    end
end
%%

% Replacing symbols by values
y0_s_aligned = Y0_s(:);
yf_s_aligned = Yf_s(:);
vec_symbolics = [h; y0_s_aligned; yf_s_aligned];
h_num_pde = T / (N - 1);
vec_numerics = [h_num_pde; Y0; Yf];
M_vec = subs(M_vec, vec_symbolics, vec_numerics);
N_vec = subs(N_vec, vec_symbolics, vec_numerics);

% Creating ydot = f(y), g(y) = 0 for the projection method
y_vec_aligned = y_matrix(:, 2 : end - 1);
y_vec_aligned = y_vec_aligned(:); % ordered by time in ascending order
m_func = matlabFunction(M_vec, "Vars", {y_vec_aligned}); % g for the projection
n_func = matlabFunction(N_vec, "Vars", {y_vec_aligned}); % f for the projection

% Creating the jacobian of g(y) for the projection method
jac_m_vec = jacobian(M_vec, y_vec_aligned);
jac_m_func = matlabFunction(jac_m_vec, "Vars", {y_vec_aligned});

% Now the bridge to the projection method

% generate the intial condition(a line)
tspan = linspace(0, T, N);
init_traj = pde_ic_vec(tspan, Y0, Yf, T);
% remove initial and final condition in the time domain
init_traj = init_traj(:, 2 : N - 1);
% make it a vector as expected by the projection method
init_traj = init_traj(:);

%% making sure M(.) = 0 and N(.) = 0
Y_sol_without = Y_sol (:, 2 : end - 1);
Y_sol_without  = Y_sol_without(:);
norm(m_func(Y_sol_without))
norm(n_func(Y_sol_without) )
norm(m_func(Y_sol_without) * k_num + n_func( Y_sol_without ) )


%%
% pause
%%
% extend standard_projection_step to work when jac_g is a matrix and not a row
% notice that now lambda is a vector?

h_s = 1e-6; % this might be the problem, when solving using ode15s
%  we used a variable step size, I think ...
tol = 1e-5;
M_deform = 1e7; % number of deformations, s-domain
n_values = size(init_traj, 1);
y_cont = zeros(n_values, M_deform);
y_curr = init_traj;
err_g_vec = zeros(M_deform, 1);
for ii = 1 : M_deform
    [y_next, y_tilde_next, n_iter, err_g, n_value] = ...
    standard_projection_step(n_func, m_func, h_s, @rk4, tol, y_curr, ...
        jac_m_func);
    y_cont(:, ii) = y_next;
    y_curr = y_next;    
    err_g_vec(ii) = err_g;
    fprintf("Deforming: ii: %d \t n_iter = %d \t N(.) = %f  err_g: %f\n",...
        ii, n_iter, norm(n_value), err_g);
end

%%
figure(4);
plot(err_g_vec);
title("error in satisfying g(y) = 0");

%%


%% animation of the deformation
% idx_state = 3;
% y_ini = pde_ic_vec(tspan, Y0, Yf, T);
% figure(41)
% 
% plot(y_ini(idx_state, :)); %hold on;
% for ii = 1 : M_deform
%     % set(h, 'YData', y_traj = y_cont(idx_state, ii));
%     y_all = y_cont(:, ii);
%     y3_curr = y_all(3 : 3 : n_values);
%     y3_curr = [Y0(3); y3_curr; Yf(3)];
%     plot(y3_curr);
%     drawnow;
%     pause(0.001);
% end

%%
y_final = y_cont(:, 3715771-1);
% extract the states
y1 = y_final(1 : 3 : n_values);
y2 = y_final(2 : 3 : n_values);
y3 = y_final(3 : 3 : n_values);
% add the initial and final condition
y1 = [Y0(1); y1; Yf(1)];
y2 = [Y0(2); y2; Yf(2)];
y3 = [Y0(3); y3; Yf(3)];


y_ini = pde_ic_vec(tspan, Y0, Yf, T);
figure(5)
subplot(3, 1, 1);
plot(y1); hold on;
plot(y_ini(1, :));
legend("deformed curve", "initial curve");

subplot(3, 1, 2);
plot(y2); hold on;
plot(y_ini(2, :));

subplot(3, 1, 3);
plot(y3); hold on;
plot(y_ini(3, :));

%% forward simulate
% control signal: y3
% time corresponding to control : tspan
Y_sol_proj = [y1'; y2'; y3'];
aghf.tstack = tspan; % hack to re-usue my functions
[t_proj, X_ode_proj] = aghf.get_fwd_dyn('symbolic', Y_sol_proj);

% compare
figure(6)
sgtitle('using the projection method');

subplot(2, 1, 1);
plot(tspan, y1, tspan, X_ode_proj(:, 1));
ylabel('q');
legend('pde solution', 'forward simulation');

subplot(2, 1, 2);
plot(tspan, y2, tspan, X_ode_proj(:, 2));
ylabel('q_dot');
legend('pde solution', 'forward simulation');


%% Helper functions

% -------- Functions for the projection method --------------------%
function delta_lambda = ...
    get_delta_lambda(jacobian_g, y_tilde, curr_lambda, g)

    jac_val = jacobian_g(y_tilde);
    % p1 = -inv(jac_val * jac_val');
    % p1 = -pinv(jac_val * jac_val');
    % TRY pinv

    % a hack to make it invertible
    p1 = -inv(jac_val * jac_val' + 0.001 * eye(size(jac_val, 1))); 
    
    p2 = g(y_tilde + jac_val' * curr_lambda);
    delta_lambda = p1 * p2;%
end
%
function [x_next] = fwd_euler(x_now, f, h)
    x_dot = f(x_now);
    x_next = x_now + x_dot * h;
end

function [x_next] = rk4(x_now, f, h)
    % x_now: col vector : current x
    % f : function : R^n -> R^n, RHS of the ode
    % h : float : step size
    k1 = f(x_now);
    k2 = f(x_now + k1 * h / 2);
    k3 = f(x_now + k2 * h / 2);
    k4 = f(x_now + k3 * h);
    x_next = x_now + ( (k1 + 2 * k2 + 2 * k3 + k4) * h ) / 6;
end

function [val] = g_ex_41(x)
    p1 = x(1);
    p2 = x(2);
    q1 = x(3);
    q2 = x(4);
    val = q1*p1 + q2*p2;    
end

function [jac_row] = jacobian_g_ex_41(x)
    p1 = x(1);
    p2 = x(2);
    q1 = x(3);
    q2 = x(4);
    jac_row = [q1, q2, p1, p2];
end

function [xdot] = f_ex_41(x)
    p1 = x(1);
    p2 = x(2);
    q1 = x(3);
    q2 = x(4);

    lambda = (p1^2 + p2^2 - q2) / (q1^2 + q2^2);

    p1_dot = -q1 * lambda;
    p2_dot = -1 - q2 * lambda;
    q1_dot = p1;
    q2_dot = p2;

    xdot = [p1_dot; p2_dot; q1_dot; q2_dot];

end

function [y_next, y_tilde_next, n_iter, err_g, n_value] = ...
    standard_projection_step(f, g, h, int_scheme, tol, y_now, jac_g)
    % --------------------------------------------------------------%
    % Implementation of Algorithm 4.2 (Standard Projection Method) page 110
    % from the book "Geometric Numerical Integration" by Hairer, ...
    % --------------------------------------------------------------%

    % Solves {y(t) | ydot = f(y) and g(y) = 0 \forall t}
    % dim(y) = q
    % Inputs:
    % ------
    % f : function handle : returns a vector of dim(y)
    % g : function handle : R^q -> R^p, g(y) = 0
    % h : float: step size of integration
    % int_scheme: function handle : integration scheme, fwd simulates using
    % %           x, xdot and step size.
    % tol: float : tolerance on ||g(x)|| 
    % y_now : col vector
    % jac_g : function handle : jacobian of g with respect to y

    err_g = inf;
    dim_codomain_g = size(g(y_now), 1);
    curr_lambda = zeros(dim_codomain_g, 1); % might be a vector when g is not scalar valued function
    y_tilde_next = int_scheme(y_now, f, h);
    n_iter = 0;
    while (err_g > tol)
        
        delta_lambda = get_delta_lambda(jac_g, y_tilde_next, curr_lambda, g);
        curr_lambda = curr_lambda + delta_lambda;
        y_next = y_tilde_next + jac_g(y_tilde_next)' * curr_lambda;
        err_g = norm(g(y_next));
        % y_now = y_next;
        % fprintf("err_g : %f \n", err_g);
        n_iter = n_iter + 1;
    end
    n_value = f(y_next);
end

% ---------- functions for AGHF ------------------%
function xt_0 = pde_ic(t, X0, Xf, T)
    
    xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
    xt_0(3) = X0(3) + sin(pi*(t/T));
    
end

% ---------- functions for the lambda projection method ------------------%

function xt_0 = pde_ic_vec(t, X0, Xf, T)
    
    xt_0 = X0 + t.*(Xf-X0)/T; % straight line connecting initial point to end point
    xt_0(3, :) = X0(3) + sin(pi*(t/T));
    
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

function [x_traj, u_traj] = extract_states(y0, yf, y_vec, nx, nu)
    % hard coded for 2 states
    % THERE IS A BUG HERE, I AM NOT EXTRACTING ALL THE STATES COMPLETELY
    % I REALIZED OF THIS WHEN TRYING TO START WITH BETTER INITIAL
    % CONDITIONS
    s1 = 1 : 4 : length(y_vec);
    s2 = 2 : 4 : length(y_vec);
    series_x = sort([s1, s2]);
    
    s3 = 3 : 4 : length(y_vec);
    s4 = 4 : 4 : length(y_vec);
    series_u = sort([s3, s4]);
    x_traj = [y0(1 : nx), reshape(y_vec(series_x), nx, []) , yf(1 : nx)];
    u_traj = [y0(nx + 1 : end), reshape(y_vec(series_u), nu, []) , yf(nx + 1 : end)];
end

function [f_vec, A_vec] = get_main_symbolics(nx, nu, aghf)
    k = sym('k', [1, 1], 'real');
    ydot = sym('yd', [nx + nu, 1], 'real');
    y = sym('y', [nx + nu, 1], 'real');
    % x = y(1 : nx);
    % u = y(nx + 1 : end);
    [q, qd, u] = aghf.get_aug_states(y);
    G = diag([k * ones(1, nx), ones(1, nu)]);
    G_inv = diag([(1/k) * ones(1, nx), ones(1, nu)]);

    Fd = aghf.get_Fd_symbolic(y);
    dL_dy = aghf.get_pL_py(q, qd, u, ydot, k, aghf.l, aghf.mass);
    L = (ydot - Fd)' * G * (ydot - Fd);
    % dL_dy_alt = simplify(jacobian(L, y));

    
    % dL_dyd = G * (ydot - Fd);
    
    % attempting the simplification, i.e, simplified way to compute dL_dy
    pF_d_py = jacobian(Fd, y);
    pF_d_py_transp = pF_d_py';
    P_Z_mat = pF_d_py_transp(:, 1 : nx);
    G_fl = diag([1 * ones(1, nx), k * ones(1, nu)]);
    A_vec_alt = - 2 * G_fl * P_Z_mat * (2 * Fd(1 : nx) - ydot(1 : nx));

    % get output
    % f_vec = simplify(G_inv * dL_dyd);
    f_vec = simplify(ydot - Fd);
    A_vec = simplify(-G_inv * dL_dy);
    % get functions
    f_vec = matlabFunction(f_vec, "Vars", {y, ydot});
    A_vec = matlabFunction(A_vec, "Vars", {y, ydot, k});
end
