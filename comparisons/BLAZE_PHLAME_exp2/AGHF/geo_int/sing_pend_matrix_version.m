clear all;
clc;
close all;

%% We verify that for the equation dx(t, s) / ds = k M(.) + N(.) + 1/k T(.)
% M(.) = 0 for a feasible trajectory
% To evaluate the RHS we will use the formulas that we derived explicitly
% for the singlue pendulum.
% What was described wil lbe done for the continuous M(.) and the discretize
% version of M(.), which we call M_d
% In this case our M(.) will NOT be a scalar valued function

%% Making sure that continuous M(.)=0
Nact = 1;
NB = 1;
% Symbols will be x and xdot
u = sym('u', [Nact, 1], 'real');
q = sym('q', [NB, 1], 'real');
qd = sym('qd', [NB, 1], 'real');
syms mass l real;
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

%% We generate a feasible trajectory
X0_v = [-pi/2; 0];
T = 1.0;
N_t = 100;
h_v =  T / (N_t - 1);
tspan_v = linspace(0,  T, N_t);

% using the same scheme we used to discretize M into M_d and N into N_d
ode_lambda = @(t, x) pendulum_dynamics(t, x, @(t) 2 * t, mass_func, ...
    cor_func, gravity_func, mass_v, l_v);
[t_sol, x_sol] = fwd_integrate(ode_lambda, tspan_v, X0_v);
Xf_v = x_sol(:, end); % just so comparison is easier
nx = 2 * n;
nu = m;

% Constructing the discrete versions of M and N
% xi_s = sym('x_ini', [nx, 1], 'real');
% xf_s = sym('x_fin', [nx, 1], 'real');
% x_matrix = sym('x_mat', [nx, N_t - 2], 'real');
% x_matrix = [xi_s, x_matrix, xf_s];
[M_d_func, N_d_func] = construct_M_N_discrete(nx, N_t, @get_M_explicit, @get_N_explicit, mass_v, l_v);

%% We test that M and N are fine: M(.) = 0
test_M_N_discrete(M_d_func, N_d_func, x_sol, h_v);


%% get function handles
[m_vec_func, m_mat_func, n_vec_func, n_mat_func, ...
    jac_m_vec_func, jac_m_mat_func, ...
    scalar_m_vec_func, scalar_m_mat_func, ...
    scalar_m_jac_vec_func, scalar_m_jac_mat_func, ...
    old_g_func, old_jac_g_func] = ...
        get_functions(M_d_func, N_d_func, nx, N_t, h_v, X0_v, Xf_v);

%% get the straight line initial trajectory
init_traj = pde_ic_vec(tspan_v, X0_v, Xf_v, T);

%%
test_M_N_discrete(M_d_func, N_d_func, init_traj, h_v);
%% run the projection method
h_s = 1e-5;
tol = 1e-5;
M_deform = 1e7;
x_curr = init_traj(:);
% x_curr = x_sol(:);
G_mat = [1, 0; 0, mass_v^2 * l_v^4];


for ii = 1 : M_deform
    [x_next, x_tilde_next, n_iter, err_g, n_value] = ...
        standard_projection_step(n_vec_func, old_g_func, h_s, @rk4, ...
            tol, x_curr, old_jac_g_func);        
        % standard_projection_step(n_vec_func, m_vec_func, h_s, @fwd_euler, 
        %     tol, x_curr, jac_m_vec_func);

    n_stacked = reshape(n_value, [nx, N_t]);
    n_clipped = n_stacked(:, 3 : end - 3);
    n_scalar_full = sum(sum(n_stacked .* (G_mat * n_stacked)));
    n_scalar_clipped = sum(sum(n_clipped .* (G_mat * n_clipped)));

    fprintf("Deforming: ii: %d \t n_iter = %d \t N_G_N = %f  norm(M): %f --" + ...
        "norm(x_ini-x_next) = %f \n",...
        ii, n_iter, -n_scalar_clipped, err_g, norm(init_traj(:)-x_next));
    % fprintf("Change: norm(x_ini-x_next) = %f \n", norm(init_traj(:)-x_next));
    x_curr = x_next;
    if ii == 15
        aab = 1;
    end
end


%% Helper functions

% functions for the projection method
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

    % dim_codomain_g = size(g(y_now), 1);
    dim_codomain_g = size( g(y_now(3 : end - 2) ), 1);
    curr_lambda = zeros(dim_codomain_g, 1);
    y_tilde_next = int_scheme(y_now, f, h);


    %%%% hard coding ode15s instead of forward euler
    % tspan_v = [0, 0.1];
    % ode_func = @(t, y) f(y);
    % [~, y_tilde_next_mat] = ode15s(ode_func, tspan_v, y_now);
    % and then extract the first next step
    % y_tilde_next = 1;


    %%%%%


    % err_g = norm(g(y_tilde_next));
    err_g = norm(g(y_tilde_next(3 : end - 2)));


    % JUST TO SEE WHAT HAPPENS IF M(.) did not exist
    % err_g = tol - 1;

    n_iter = 0;
    if err_g <= tol
        y_next = y_tilde_next;
    else
        while (err_g > tol)
            delta_lambda = get_delta_lambda(jac_g, y_tilde_next, curr_lambda, g);
            curr_lambda = curr_lambda + delta_lambda;
            % jac_value = jac_g(y_tilde_next);
            jac_value = jac_g(y_tilde_next(3 : end - 2));
            
            if size(jac_value, 1) > 1 && size(jac_value, 2) > 1
                % hack to enforce initial and final condition?
                % jac_value(:, 1 : 2) = 0.0;
                % jac_value(:, end - 1 : end) = 0.0;

                % jacobian of m(.) will be a matrix if m is a vector valued function
                projection_val = jac_value' * curr_lambda;
                
                % a way to tell the projection that it shouldn't modify
                % the boundary conditions...
                % projection_val(end-1 : end) = 0.0;


                % projection_val = jac_value * curr_lambda;
                % projection_val(1 : 2)
                % projection_val(end - 1 : end)
                % fprintf("------------------\n")                
                % y_next = y_tilde_next + projection_val;
                y_next = y_tilde_next + [zeros(2, 1); projection_val; zeros(2, 1)]; % dont modify boundary
            else
                % jacobian of m(.) will be a row if m is a scalar valued function
                y_next = y_tilde_next + jac_value' .* curr_lambda;
            end
            % err_g = norm(g(y_next));
            err_g = norm(g(y_next(3 : end - 2)));
            
            n_iter = n_iter + 1;
            % fprintf("n_iter: %d --- g before: %d g after: %d \n", ...
            %     n_iter, norm(g(y_tilde_next(3 : end - 2))), norm(g(y_next(3 : end - 2))));
                % n_iter, norm(g(y_tilde_next)), norm(g(y_next)));
            % aaaa = 3;
        end
    end
    n_value = f(y_next);
end

function delta_lambda = get_delta_lambda(jacobian_g, y_tilde, curr_lambda , g)
    % jac_val = jacobian_g(y_tilde);
    jac_val = jacobian_g(y_tilde(3 : end - 2));

    % jac_val(:, 1 : 2) = 0.0;
    % jac_val(:, end - 1 : end) = 0.0;

    p1 = -pinv(jac_val * jac_val'); % the pseudo-inverse might be the cause of the bug
    extra_val = jac_val' * curr_lambda;
    % if size(extra_val, 1) ~= size(y_tilde, 1)
    %     % the 2 here is hard coded for the single pendulum
    %     extra_val = [zeros(2, 1); extra_val; zeros(2, 1)];
    % end
    % p2 = g(y_tilde + extra_val);
    p2 = g(y_tilde(3 : end - 2) + extra_val);

    % p2 = g(y_tilde + jac_val * curr_lambda);
    delta_lambda = p1 * p2;
end

% ode integration functions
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
    % x_dot(1 : 2)
    % x_dot(end - 1 : end)
    % fprintf("------------------\n")
end

function [m_vec_func, m_mat_func, n_vec_func, n_mat_func, jac_m_vec_func, jac_m_mat_func, ...
          scalar_m_vec_func, scalar_m_mat_func, scalar_m_jac_vec_func, scalar_m_jac_mat_func,...
          old_g_func, jacobian_old_g_func] = ...
    get_functions(M_d_handle, N_d_handle, nx, N_t, h_v, x0_v, xf_v)

    % there might be an issue with how am I computing the jacobians as I am also including 
    % the boundary conditions in the calculations
    x_matrix = sym('x_matrix', [nx, N_t], 'real');
    M_d_vec = M_d_handle(x_matrix, h_v);
    % remove the first two and last two
    M_d_vec = M_d_vec( 3 : end - 2);


    N_d_vec = N_d_handle(x_matrix, h_v);
    scalar_M_d = sum(M_d_vec.^2);

    m_vec_func = matlabFunction(M_d_vec, "Vars", {x_matrix(:)});
    m_mat_func = matlabFunction(M_d_vec, "Vars", {x_matrix});
    n_vec_func = matlabFunction(N_d_vec, "Vars", {x_matrix(:)});
    n_mat_func = matlabFunction(N_d_vec, "Vars", {x_matrix});
    scalar_m_vec_func = matlabFunction(scalar_M_d, "Vars", {x_matrix(:)});
    scalar_m_mat_func = matlabFunction(scalar_M_d, "Vars", {x_matrix});
    
    jac_m_vec = jacobian(M_d_vec, x_matrix(:));
    scalar_m_jacobian = jacobian(scalar_M_d, x_matrix(:));

    jac_m_vec_func = matlabFunction(jac_m_vec, "Vars", {x_matrix(:)});
    jac_m_mat_func = matlabFunction(jac_m_vec, "Vars", {x_matrix});

    scalar_m_jac_vec_func = matlabFunction(scalar_m_jacobian, "Vars", {x_matrix(:)});
    scalar_m_jac_mat_func = matlabFunction(scalar_m_jacobian, "Vars", {x_matrix});
    
    M_d_vec_reduced = subs(M_d_vec, x_matrix(:, 1), x0_v);
    M_d_vec_reduced = subs(M_d_vec_reduced, x_matrix(:, end), xf_v);
    x_aligned_reduced = x_matrix(:, 2 : end - 1);
    x_aligned_reduced = x_aligned_reduced(:);
    old_g_func = matlabFunction(M_d_vec_reduced, "Vars", {x_aligned_reduced(:)});

    jac_m_vec_reduced = jacobian(M_d_vec_reduced, x_aligned_reduced);
    jacobian_old_g_func = matlabFunction(jac_m_vec_reduced, "Vars", {x_matrix(:)});

end

function test_M_N_discrete(M_d_handle, N_d_handle, x_sol, h_sol)
    nx = size(x_sol, 1);
    N_t = size(x_sol , 2);

    M_d_val = M_d_handle(x_sol, h_sol);
    N_d_val = N_d_handle(x_sol, h_sol);

    M_d_val = reshape(M_d_val, [nx, N_t]);
    N_d_val = reshape(N_d_val, [nx, N_t]);

    fprintf("norm(M_d_val(1, :)): %d \n", norm(M_d_val(1, :)));
    fprintf("norm(M_d_val(2, :)): %d \n", norm(M_d_val(2, :)));
    fprintf("norm(N_d_val(1, :)): %d \n", norm(N_d_val(1, :)));
    fprintf("norm(N_d_val(1, 3 : end-2)): %d \n", norm(N_d_val(1, 3 : end-2)));
    fprintf("norm(N_d_val(2, :)): %f \n", norm(N_d_val(2, :)));
    fprintf("norm(N_d_val(2, 3 : end-2)): %d \n", norm(N_d_val(2, 3 : end-2)));
end

function [M_d_func, N_d_func] = construct_M_N_discrete(nx, N_t, M_handle, N_handle, mass_v, l_v)
    % x_matrix: (2*n, N_t): n: number of bodies, N_t number of discrete points
    % M_handle, N_handle return a 2*n vector
    % M_d_func and N_d_func
        % INPUT : {x_matrix, h}
        % OUTPUT: vectors of size N_t * (2*n)
    syms h 'real';
    x_matrix = sym('x_matrix', [nx, N_t], 'real');
    M_d = sym(zeros([nx, N_t]));
    N_d = sym(zeros([nx, N_t]));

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
    
        M_d(:, ii) = simplify(M_handle(mass_v, l_v, x_curr, xd));
        N_d(:, ii) = simplify(N_handle(l_v, x_curr, xd, xdd));        
    end
    M_d = M_d(:);
    N_d = N_d(:);

    M_d_func = matlabFunction(M_d, "Vars", {x_matrix, h});
    N_d_func = matlabFunction(N_d, "Vars", {x_matrix, h});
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

function xt_0 = pde_ic_vec(t, X0, Xf, T)
    
    xt_0 = X0 + t.*(Xf-X0)/T; % straight line connecting initial point to end point
    % xt_0(3, :) = X0(3) + sin(pi*(t/T));
    
end