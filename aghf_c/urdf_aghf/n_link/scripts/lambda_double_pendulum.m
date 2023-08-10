clear all; clc; close all;
% lambda method for a robotics system without contacts
% M(q) * qdd + C(q, qd) = B * u

%% First I will make sure the AGHF pdepe works well for the single pendulum
% NB, Nact, T, Y0, Yf, N, Ns, smax, lambda, tol_pde, pde_ic
FP_BASE = '/home/cesarramos/repos/AGHF';
NB = 2;
Nact = 2;
T = 1.0;
Y0 = [pi/2 0 0 0 0 0]'; %initial value
Yf = [0 0.0 0 0 0 0]'; %final value
% Yf = [0 0 0 0 0 0]'; %final value
Nt = 200;
Ns = 200;
mass = 1;
l = 1;

tol_pde = 1e-2; % this value is not being used

folder_sym = 'sym_generated';
mass_fn = 'D_2link_Ac_sg';
cor_fn = 'C_2link_Ac_sg';   
gravity_fn = 'G_2link_Ac_sg';
partial_lagr_fn = 'dL_dy_2link_arm_sg';
sel_mode = "symbolic";
smax = 100;
k = 50000;


aghf = aghf_method(NB, Nact, T, Y0, Yf, Nt, Ns, smax, k, tol_pde, @pde_ic);
aghf.init_symb(mass, l, folder_sym, mass_fn, cor_fn, gravity_fn, partial_lagr_fn);
tic;
res = aghf.get_res(sel_mode);   
toc
% plotting
f_plot = makefuns_plot();
[Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol] = aghf.get_result_Y(res.sol);
% [Y_sol, Yd_sol, X_sol, Xd_sol, U_sol, Ud_sol] =  aghf.get_result_Y_indexed(res.sol, end);
X_sol = X_sol.';
[t, X_ode] = aghf.get_fwd_dyn(sel_mode, Y_sol);

f_plot.plot_trajectory(Y_sol, X_ode, [], [], 1, 1, res, []);
f_plot.plot_trajectory(Y_sol, X_ode, [], [], 2, 2, res, []);

%% get all the solutions along the way
N = Nt;

Y_sol_cont = cell(Ns, 1);
for ii = 1 : Ns 
    Y_sol_cont{ii, 1} = aghf.get_result_Y_indexed(res.sol, ii);
end


%% now the lambda method
% nx = 2;
% nu = 1;
nx = 2 * NB;
nu = Nact;

[f_vec, A_vec, A_vec_alt] = get_main_symbolics(nx, nu, aghf);
% for f_vec {y, ydot}
% for A_vec  {y, ydot, k}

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
y_matrix_unk = y_matrix(:, 2 : end - 1);

%% construct the main matrix of nonlinear algebraic equations
dy_ds_matrix = sym(zeros([nx + nu, N]));
dy_ds_matrix_alt = sym(zeros([nx + nu, N]));

for ii = 2 : size(y_matrix, 2) - 1
    fprintf("ii: %d \n", ii);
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

    % adding alternative versions
    A_plus_half_alt = A_vec_alt( ...
        get_f_plus_half(y_plus, y_curr), ...
        get_derivative_plus_half(y_plus, y_curr, h), k);
    A_minus_half_alt = A_vec_alt( ...
        get_f_minus_half(y_minus, y_curr), ...
        get_derivative_minus_half(y_curr, y_minus, h), k); 

    num_p1 = f_plus_half - f_minus_half;
    num_p2 = (A_plus_half + A_minus_half) * (h / 2);
    dy_ds_matrix(:, ii) = (num_p1 + num_p2) / h;
    
    num_p2_alt = (A_plus_half_alt + A_minus_half_alt) * (h / 2); 
    dy_ds_matrix_alt(:, ii) = (num_p1 + num_p2_alt) / h;
end

%% get the vector of algebraic equations
y_vec_aligned = y_matrix(:, 2 : end - 1);
y_vec_aligned = y_vec_aligned(:); % ordered by time in ascending order
y0_s_aligned = Y0_s(:);
yf_s_aligned = Yf_s(:);
Z = []; % not sure of the shape
Z_lambda = [];
Z_not_lambda = [];
Z_lambda_alt = [];
for ii = 2 : size(y_matrix, 2) - 1
    fprintf("ii: %d \n", ii);
    for jj = 1 : (nx + nu)
        % iterate through the equations
        % part = dy_ds_matrix(jj, ii);
        % p_lambda = jacobian(part, k);
        % p_not_lambda = simplify(part - k * p_lambda);
        % Z = [Z; p_lambda; p_not_lambda];
        % Z_lambda = [Z_lambda; p_lambda];
        % Z_not_lambda = [Z_not_lambda; p_not_lambda];

        part_alt = dy_ds_matrix_alt(jj, ii);
        p_lambda_alt = jacobian(part_alt, k);
        Z_lambda_alt = [Z_lambda_alt; p_lambda_alt];
    end
end

%% replacing symbols by values
vec_symbolics = [h; y0_s_aligned; yf_s_aligned];
h_num = T / (N - 1);
Z_lambda_num = subs(Z_lambda, vec_symbolics, [h_num; Y0; Yf]);
Z_lambda_num_alt = subs(Z_lambda_alt, vec_symbolics, [h_num; Y0; Yf]);


%% DOING IT FOR ALL THE s values along the homotopy of pdepe
M_norm = [];
M_norm_alt = [];
for ii = 1 : Ns
    fprintf("deformation ii : %d \n", ii)
    curr_y_sol = Y_sol_cont{ii};
    Z_lambda_num_curr = double(subs(Z_lambda_num, y_matrix(:), curr_y_sol(:)));
    M_norm = [M_norm; norm(Z_lambda_num_curr)];

    Z_lambda_num_curr_alt = double(subs(Z_lambda_num_alt, y_matrix(:), curr_y_sol(:)));
    M_norm_alt = [M_norm_alt; norm(Z_lambda_num_curr_alt)];
end

%% plotting along deformation
figure(10);
plot(aghf.s, M_norm_alt)
ylabel('norm of M');
xlabel('s value');

figure(11);
plot(aghf.s(2: end), M_norm_alt(2:end))
ylabel('norm of M');
xlabel('s value');
set(gca, 'YScale', 'log')

%% helper functions
function xt_0 = pde_ic(t, X0, Xf, T)
    
    xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
    xt_0(5) = X0(5) + sin(pi*(t/T));
    xt_0(6) = X0(6) + sin(pi*(t/T));
    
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

function [f_vec, A_vec, A_vec_alt] = get_main_symbolics(nx, nu, aghf)
    k = sym('k', [1, 1], 'real');
    ydot = sym('yd', [nx + nu, 1], 'real');
    y = sym('y', [nx + nu, 1], 'real');
    % x = y(1 : nx);
    % u = y(nx + 1 : end);
    [q, qd, u] = aghf.get_aug_states(y);
    G = diag([k * ones(1, nx), ones(1, nu)]);
    G_inv = diag([(1/k) * ones(1, nx), ones(1, nu)]);

    dL_dy = aghf.get_pL_py(q, qd, u, ydot, k, aghf.l, aghf.mass);
    Fd = aghf.get_Fd_symbolic(y);
    dL_dyd = G * (ydot - Fd);
    % get output
    % f_vec = simplify(G_inv * dL_dyd);
    f_vec = simplify(ydot - Fd);
    A_vec = simplify(-G_inv * dL_dy);


    % attempting the simplification, i.e, simplified way to compute dL_dy
    pF_d_py = jacobian(Fd, y);
    pF_d_py_transp = pF_d_py';
    P_Z_mat = pF_d_py_transp(:, 1 : nx);
    G_fl = diag([1 * ones(1, nx), k * ones(1, nu)]);
    A_vec_alt = simplify(- 2 * G_fl * P_Z_mat * (Fd(1 : nx) - ydot(1 : nx)));

    % get functions
    f_vec = matlabFunction(f_vec, "Vars", {y, ydot});
    A_vec = matlabFunction(A_vec, "Vars", {y, ydot, k});    
    A_vec_alt = matlabFunction(A_vec_alt, "Vars", {y, ydot, k});
end