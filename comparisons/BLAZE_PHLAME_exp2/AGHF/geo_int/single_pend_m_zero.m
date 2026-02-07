%% a
clear all;
clc;
close all;

%% We verify that for the equation dx(t, s) / ds = k M(.) + N(.) + 1/k T(.)
% M(.) = 0 for a feasible trajectory
% To evaluate the RHS we will use the formulas that we derived explicitly
% for the singlue pendulum.
% What was described wil lbe done for the continuous M(.) and the discretize
% version of M(.), which we call M_d
Nact = 1;
NB = 1;
% Symbols will be x and xdot
u = sym('u', [Nact, 1], 'real');
q = sym('q', [NB, 1], 'real');
qd = sym('qd', [NB, 1], 'real');
syms k mass l real;
% x = [q; qd];
% xd = sym('xd', [2*NB, 1], 'real');

% Functions for dynamics
mass_fn = "D_1link_Ac_sg";
cor_fn = "C_1link_Ac_sg";
gravity_fn = "G_1link_Ac_sg";

mass_func = str2func(string(mass_fn));
cor_func = str2func(string(cor_fn)); % has to be multiplied by qdot
gravity_func = str2func(string(gravity_fn));

M = mass_func(mass, l, q);
C = cor_func(mass, l, q, qd);
g = gravity_func(mass, l, q);

%% Explicit version test(explicitly satisfied)
n = 1;
m = 1;
mass_v = 1;
l_v = 1;
k_v = 1;
q_v = rand([n, 1]);
qd_v = rand([n, 1]);
u_v = rand([m, 1]);

M_v = mass_func(mass_v, l_v, q_v);
C_v = cor_func(mass_v, l_v, q_v, qd_v);
g_v = gravity_func(mass_v, l_v, q_v);

qdd_v = -inv(M_v) * (C_v * qd_v + g_v - u_v);
x_v = [q_v; qd_v];
xd_v = [qd_v; qdd_v];
norm(get_M_explicit(mass_v, l_v, x_v, qd_v))

%% Now we generate a feasible trajectory by forward integrating
X0_v = [-pi/2; 0];
T = 1.0;
N_t = 100;
h_v =  T / (N_t - 1);
tspan_v = linspace(0,  T, N_t);

% using the same scheme we used to discretize M into M_d and N into N_d
ode_lambda = @(t, x) pendulum_dynamics(t, x, @(t) 2 * t, mass_func, ...
    cor_func, gravity_func, mass_v, l_v);
[t_sol, x_sol] = fwd_integrate(ode_lambda, tspan_v, X0_v);
%% Explicit discretized version


% Xf_v = [0; 0];
Xf_v = x_sol(:, end); % just so comparison is easier
nx = 2 * n;
nu = m;

xi_s = sym('x_ini', [nx, 1], 'real');
xf_s = sym('x_fin', [nx, 1], 'real');
syms k h 'real';
x_matrix = sym('x_mat', [nx, N_t - 2], 'real');
x_matrix = [xi_s, x_matrix, xf_s];

M_d = sym(zeros([nx, N_t]));
N_d = sym(zeros([nx, N_t]));

% discrete versions of M and N
% discretized over time
for ii = 2 : size(x_matrix, 2) - 1
    fprintf("Constructing `M_d` and `N_d` \t ii: %d \n", ii);
    x_curr = x_matrix(:, ii);
    x_plus = x_matrix(:, ii + 1);
    x_minus = x_matrix(:, ii - 1);
    
    xd = (x_plus - x_curr) / h;


    if (ii == 2) || (ii == (size(x_matrix, 2) - 1) )
        % for second order I will use central difference
        % for the "boundaries"
        % https://en.wikipedia.org/wiki/Finite_difference
        xdd = (x_plus - 2 * x_curr + x_minus) / (h^2);
    else
        % second order forward
        x_plus_plus = x_matrix(:, ii + 2);
        xdd = (x_plus_plus - 2 * x_plus + x_curr) / h^2;
    end
    

    M_d(:, ii) = simplify(get_M_explicit(mass_v, l_v, x_curr, xd));
    N_d(:, ii) = simplify(get_N_explicit(l_v, x_curr, xd, xdd));

end

%% We replace the values in M and N with the feasible trajectory
% we expect M = 0 and N != 0
M_d_val = double(subs(M_d, [x_matrix(:); h], [x_sol(:); h_v]));
N_d_val = double(subs(N_d, [x_matrix(:); h], [x_sol(:); h_v]));

%%
fprintf("norm(M_d_val(1, :)): %d \n", norm(M_d_val(1, :)));
fprintf("norm(M_d_val(2, :)): %d \n", norm(M_d_val(2, :)));

% norm(N_d_val(1, :)) % 0.1425 with ~100, 0.0628 ~ 500, 0.0443 ~ 1000, with
% central difference for all
% norm(N_d_val(1, :)) % 0.0288 with ~ 100, 0.0056 ~ 500, 0.0028 ~ 1000
fprintf("norm(N_d_val(1, :)): %d \n", norm(N_d_val(1, :)));
fprintf("norm(N_d_val(1, 3 : end-2)): %d \n", norm(N_d_val(1, 3 : end-2)));

% If I remove the points where I had to use the central difference for the
% second derivative
% norm(N_d_val(1, 3 : end-2)) % 1e-9 for 1000 time discrete points

% Could I do central difference for the borders too when forward
% simulating?
fprintf("norm(N_d_val(2, :)): %d \n", norm(N_d_val(2, :)));
fprintf("norm(N_d_val(2, 3 : end-2)): %d \n", norm(N_d_val(2, 3 : end-2)));

%% Let us create the functions more cleanly
m_vec_symbolic = subs(M_d, h, h_v);
f_sym_m = simplify(sum(sum(m_vec_symbolic.^2)));
m_func_mat_inp = matlabFunction(f_sym_m, "Vars", {x_matrix});

n_vec_symbolic = subs(N_d, h, h_v);
n_func_mat_inp = matlabFunction(n_vec_symbolic, "Vars", {x_matrix});

% jacobian of m
x_vec_aligned = x_matrix(:, 2 : end - 1); % remove initial and final conditions
x_vec_aligned = x_vec_aligned(:);
jac_m_vec = jacobian(f_sym_m, x_vec_aligned);
jac_m_vec = [zeros(1, n*2), jac_m_vec, zeros(1, n*2)]; % zeros in the beginning and end because of the initial and final cond
jac_m_func_mat_inp = matlabFunction(jac_m_vec, "vars", {x_matrix});
%% Now the projection method

% vector version of M and N. Ordered in ascending time order

% remove first and last 
% M_vec = M_d(:, 2 : end - 1);
% N_vec = N_d(:, 2 : end - 1);
% 
% M_vec = M_vec(:);
% N_vec = N_vec(:);
% 
% vec_symbolics = [h; xi_s; xf_s];
% vec_numerics = [h_v; X0_v; Xf_v];
% 
% 
% M_vec = subs(M_vec, vec_symbolics, vec_numerics);
% N_vec = subs(N_vec, vec_symbolics, vec_numerics);
% 
% x_vec_aligned = x_matrix(:, 2 : end - 1); % remove initial and final conditions
% x_vec_aligned = x_vec_aligned(:);
% 
% m_func = matlabFunction(M_vec, "Vars", {x_vec_aligned});
% m_func_scalar = matlabFunction(sum(M_vec), "Vars", {x_vec_aligned});
% n_func = matlabFunction(N_vec, "Vars", {x_vec_aligned});
% 
% %% creating the jacobian of g(y) or m_func(y) for us, used by
% % the projection method
% jac_m_vec = jacobian(M_vec, x_vec_aligned);
% jac_m_func = matlabFunction(jac_m_vec, "Vars", {x_vec_aligned});
% 
% jac_m_scalar = jacobian(sum(M_vec), x_vec_aligned);
% jac_m_func_scalar = matlabFunction(jac_m_scalar, "Vars", {x_vec_aligned});

%% initial condition as a line
init_traj = pde_ic_vec(tspan_v, X0_v, Xf_v, T);
% % remove initial and final condition in the time domain
% init_traj = init_traj(:, 2 : end - 1);
% % make the initial trajectory a vector as is expected
% init_traj = init_traj(:);

%% initial trajectory from a feasible solution
% v1 = x_sol(1, 1 : end - 1);
% v2 = x_sol(2, 1 : end - 1);
% init_traj_sol = zeros(2, length(v1));
% for ii = 1 : length(v1)
%     init_traj_sol(:, ii) = [v1(ii); v2(ii)];
% end
% init_traj_sol = init_traj_sol(:);

%% the projection method for a trajectory that we now is feasible
% n_func_mat_inp
% m_func_mat_inp
% jac_m_func_mat_inp

h_s_val = 1e-10;
tol = 1e-8;
M_deform = 1e7;
% x_curr = x_sol;
x_curr = init_traj;

for ii = 1 : M_deform
    [x_next, x_tilde_next, n_iter, err_g, n_value] = ...
        standard_projection_step(n_func_mat_inp, m_func_mat_inp, h_s_val, ...
            @fwd_euler, tol, x_curr, jac_m_func_mat_inp);
    fprintf("Deforming: ii: %d \t n_iter = %d \t norm(N) = %f  norm(M): %f\n",...
        ii, n_iter, norm(n_value), err_g);
    x_curr = x_next;
end

%% the projection method
h_s = 1e-9;
tol = 1e-5;
M_deform = 1e7;
n_values = size(init_traj, 1);
x_cont = zeros(n_values, M_deform); % to record the deformation
x_curr = init_traj;
err_g_vec = zeros(M_deform, 1);
for ii = 1 : M_deform
    [x_next, x_tilde_next, n_iter, err_g, n_value] = ...
        standard_projection_step(n_func, m_func_scalar, h_s, @fwd_euler, tol, x_curr,...
            jac_m_func_scalar);
    x_cont(:, ii) = x_next;
    x_curr = x_next;    
    err_g_vec(ii) = err_g;
    fprintf("Deforming: ii: %d \t n_iter = %d \t norm(N) = %f  norm(M): %f\n",...
        ii, n_iter, norm(n_value), err_g);
end


%% Helper functions

% --------- Functions for the projection method --------------%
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

    
    dim_codomain_g = size(g(y_now), 1);
    curr_lambda = zeros(dim_codomain_g, 1); % might be a vector when g is not scalar valued function
    y_tilde_next = int_scheme(y_now, f, h);
    err_g = norm(g(y_tilde_next));
    n_iter = 0;
    if err_g <= tol
        y_next = y_tilde_next;
    else
        while (err_g > tol)
            
            delta_lambda = get_delta_lambda(jac_g, y_tilde_next, curr_lambda, g);
            curr_lambda = curr_lambda + delta_lambda;
            jac_matrix = reshape(jac_g(y_tilde_next), size(y_tilde_next));
            % y_next = y_tilde_next + jac_g(y_tilde_next)' * curr_lambda;
            y_next = y_tilde_next + jac_matrix .* curr_lambda;
    
            err_g = norm(g(y_next));
            % y_now = y_next;
            % fprintf("err_g : %f \n", err_g);
            n_iter = n_iter + 1;
        end
    end
    n_value = f(y_next);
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

function [x_next] = fwd_euler(x_now, f, h)
    x_dot = f(x_now);
    x_next = x_now + x_dot * h;
end

function delta_lambda = get_delta_lambda(jacobian_g, y_tilde, curr_lambda, g)
    jac_val = jacobian_g(y_tilde(:) );
    p1 = -inv(jac_val * jac_val');
    % p1 = -pinv(jac_val * jac_val');
    % TRY pinv

    % a hack to make it invertible, A VERY BAD IDEA
    % p1 = -inv(jac_val * jac_val' + 0.001 * eye(size(jac_val, 1))); 
    jac_as_matrix = reshape(jac_val, size(y_tilde));
    


    % p2 = g(y_tilde + jac_val' * curr_lambda); % have to convert jac_val
    p2 = g(y_tilde + jac_as_matrix .* curr_lambda);
    % into the y_tilde format
    delta_lambda = p1 * p2;%
end


function [t_sol, x_sol] = fwd_integrate(ode_func, tspan, x0)
    h = tspan(2) - tspan(1);
    n = size(x0, 1);
    N_t = length(tspan);
    x_sol = zeros(n, N_t);
    x_sol(:, 1) = x0;
    for ii = 2 : N_t
        t_prev = tspan(ii - 1);
        x_prev = x_sol(:, ii - 1);
        
        dxdt = ode_func(t_prev, x_prev);
        x_sol(:, ii) = x_prev + dxdt * h;
    end
    t_sol = tspan;
end

function M = get_M_explicit(m, l, x, xd)
    M = [
        0;
        ( (1)/(m^2 * l^4) ) * (xd(1) - x(2));
    ];
end

function N = get_N_explicit(l, x, xd, xdd)
    g = 9.81;
    N = [
        xdd(1) - xd(2);
        xdd(2) - (1/l) * (g * sin(x(1)) * xd(1)); % not sure
    ];
end

function [dxdt] = pendulum_dynamics(t, x, u_func, mass_func, cor_func, g_func, m, l)
    q = x(1);
    qd = x(2);
    M = mass_func(m, l, q);
    C = cor_func(m, l, q, qd);
    g_func = g_func(m, l, q);
    qdd = M \ (u_func(t) - C * qd - g_func);
    dxdt = [qd; qdd];
end

function xt_0 = pde_ic_vec(t, X0, Xf, T)
    
    xt_0 = X0 + t.*(Xf-X0)/T; % straight line connecting initial point to end point
    % xt_0(3, :) = X0(3) + sin(pi*(t/T));
    
end