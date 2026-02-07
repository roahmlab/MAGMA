clear all; clc; close all;
% lambda method for a robotics system without contacts
% M(q) * qdd + C(q, qd) = B * u

%% validate dynamics
% first we want to make sure that the dynamics of the single pendulum symbolic version
% is the same one as the analytic one (s_aghf = makefuns_aghf();)

% first the symbolic version
FP_BASE = "/home/cesarramos/repos/AGHF";

s_aghf = makefuns_aghf();
s_plot = makefuns_plot();

urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/single_pend_v1.urdf";
% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);
n = model.NB;
m_dim = n; % I assumed this
B = eye(n, m_dim);

% used in Challen's code
mass = 1;
l = 1;

% comparing matrices M, C
q_s = sym('q', [n, 1], 'real');
qd_s = sym('qd', [n, 1], 'real');
[M, C, ~, ~] = differentiate_FDcrb(model, q_s, qd_s);

M_s = D_1link_Ac_sg(mass, l, q_s);
C_s = C_1link_Ac_sg(mass, l, q_s, qd_s);
g_s = G_1link_Ac_sg(mass, l, q_s); %gravity vector

simplify(M)
M_s


%% First I will make sure the AGHF pdepe works well for the single pendulum
% NB, Nact, T, Y0, Yf, N, Ns, smax, lambda, tol_pde, pde_ic
FP_BASE = '/home/cesarramos/repos/AGHF';
NB = 1;
Nact = 1;
T = 1.0;
Y0 = [-pi/2; 0; 0];
Yf = [0; 0; 0];
% NB = 2;
% Nact = 2;
% T = 1.0;
% Y0 = [pi/2 0 0 0 0 0]'; %initial value
% Yf = [0 -pi/2 0 0 0 0]'; %final value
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
% mass_fn = 'D_2link_Ac_sg';
% cor_fn = 'C_2link_Ac_sg';   
% gravity_fn = 'G_2link_Ac_sg';
% partial_lagr_fn = 'dL_dy_2link_arm';
sel_mode = "symbolic";
smax = 1000;
k = 50000;
% smax = 100;
% k = 50000;
tic;
aghf = aghf_method(NB, Nact, T, Y0, Yf, Nt, Ns, smax, k, tol_pde, @pde_ic);
aghf.init_symb(mass, l, folder_sym, mass_fn, cor_fn, gravity_fn, partial_lagr_fn);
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

[f_vec, A_vec] = get_main_symbolics(nx, nu, aghf);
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

    num_p1 = f_plus_half - f_minus_half;
    num_p2 = (A_plus_half + A_minus_half) * (h / 2);
    dy_ds_matrix(:, ii) = (num_p1 + num_p2) / h;
    dy_ds_matrix(:, ii) = dy_ds_matrix(:, ii);
end

%% I asserted that k comes in linearly in all the elements of dy_ds_matrix
% now I want to verify it
% clc;
% test_expr = dy_ds_matrix(1, 2);
% symvar(test_expr)
% symvar(jacobian(test_expr, k))
% symvar(simplify(jacobian(simplify(test_expr), k)))
% simplify(jacobian(test_expr, k))
% symvar(simplify(jacobian(test_expr, k)))

%%
% symvar(jacobian(simplify(test_expr), k))
%% get the vector of algebraic equations
y_vec_aligned = y_matrix(:, 2 : end - 1);
y_vec_aligned = y_vec_aligned(:); % ordered by time in ascending order
y0_s_aligned = Y0_s(:);
yf_s_aligned = Yf_s(:);
Z = []; % not sure of the shape
Z_lambda = [];
Z_not_lambda = [];
for ii = 2 : size(y_matrix, 2) - 1
    fprintf("ii: %d \n", ii);
    for jj = 1 : (nx + nu)
        % iterate through the equations
        part = dy_ds_matrix(jj, ii);
        p_lambda = jacobian(part, k);
        % p_not_lambda = simplify(part - k * p_lambda);
        % Z = [Z; p_lambda; p_not_lambda];
        Z_lambda = [Z_lambda; p_lambda];
        % Z_not_lambda = [Z_not_lambda; p_not_lambda];
    end
end

%% replacing symbols by values
vec_symbolics = [h; y0_s_aligned; yf_s_aligned];
h_num = T / (N - 1);
% Z_2 = subs(Z, vec_symbolics, [h_num; Y0; Yf]);
% Z_num_full = double(subs(Z_2, y_matrix, Y_sol));
%% replacing with the pdepe zolution
% Z_sol_pdepe = subs(Z_2, y_matrix(:), Y_sol(:));
% extract the m terms...
Z_lambda_num = subs(Z_lambda, vec_symbolics, [h_num; Y0; Yf]);
% Z_lambda_num = double(subs(Z_lambda_num, y_matrix(:), Y_sol(:)));

% Z_not_lambda_num = double(subs(Z_not_lambda, [vec_symbolics; y_matrix(:)], [h_num; Y0; Yf; Y_sol(:)]));



%% DOING IT FOR ALL THE s values along the homotopy of pdepe
M_norm = [];
N_norm = [];
for ii = 1 : Ns
    fprintf("deformation ii : %d \n", ii)
    curr_y_sol = Y_sol_cont{ii};
    Z_lambda_num_curr = double(subs(Z_lambda_num, y_matrix(:), curr_y_sol(:)));
    M_norm = [M_norm; norm(Z_lambda_num_curr)];
end

%%
figure(10);
plot(aghf.s, M_norm)
ylabel('norm of M');
xlabel('s value');

figure(11);
plot(aghf.s(2: end), M_norm(2:end))
ylabel('norm of M');
xlabel('s value');
set(gca, 'YScale', 'log')



%% solving the nonlinear system of equations
% y_vec_unk = y_matrix_unk(:);
% Z_2_func = matlabFunction(Z_2, "Vars", {y_vec_unk});
% 
% % Y_sol
% tspan_l = (0 : 1 : N-1) * h_num;
% tspan_l = tspan_l(1, 2 : end - 1);
% tspan_aghf = (0 : 1 : Nt-1) * ( T / (Nt - 1) );
% 
% y_init_improved = interp1(tspan_aghf, Y_sol', tspan_l);
% y_init_improved = y_init_improved';
% y_init = y_init_improved(:);
% % y_init = rand(size(y_vec_unk));
% 
% options = optimoptions('fsolve', 'Display', 'iter-detailed', ...
%     'FunctionTOlerance', 1e-12, 'MaxFunctionEvaluations', 1e10, ...
%     'MaxIterations', 1e5);
% % options = optimoptions('fsolve','Display','none','PlotFcn',@optimplotfirstorderopt);
% 
% 
% soln = fsolve(Z_2_func, y_init,options );
% [x_traj, u_traj] = extract_states(Y0, Yf, soln, nx, nu);
% 
% % BUG HERE: THE DIMENSION OF X_TRAJ DOES NOT MATCH WITH TSPAN_L
% % THERE IS SOMETHING WRONG WITH THE EXTRACT_STATES FUNCTION
% % plotting
% figure(3);
% plot(tspan_l, [Y0(1), x_traj(1, :), Yf(1)]);
% % figure(4);
% % plot(tspan_l, u_traj(1, :))
%% helper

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

% this is for the analytic version
function dxdt = odefun(t, x, n, model, B)
    q = x(1 : n);
    qd = x(n + 1 : 2 * n);
    %getting the right u (each iteration takes about 0.14ms)
    % if t == t_stack(end)
    %     index_stack = find(t_stack>=t);
    % else
    %     index_stack = find(t_stack>t);
    % end

    % index = index_stack(1) - 1;
    % u = U(:, index);
    u = zeros(n, 1);
    [M, C, ~, ~] = differentiate_FDcrb(model, q, qd);
    qdd = M \ (B*u - C);
    dxdt = [qd; qdd];
end

% this is for the symbolic version
function dxdt = odefun_c(t, x, n, mass, l)
    q = x(1 : n);
    qd = x(n + 1 : 2 * n);
    M = D_1link_Ac_sg(mass, l, q);
    C = C_1link_Ac_sg(mass, l, q, qd);
    g = G_1link_Ac_sg(mass, l, q); %gravity vector
    qdd = M\(-C*qd - g);
    
    dxdt = [qd;
            qdd];
end

function xt_0 = pde_ic(t, X0, Xf, T)
    
    xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
    xt_0(3) = X0(3) + sin(pi*(t/T));
    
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