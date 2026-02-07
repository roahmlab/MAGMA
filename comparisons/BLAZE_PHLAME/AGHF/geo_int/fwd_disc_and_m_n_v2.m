% Use fwd euler discretization with the projection method.
close all;
clear all;
clc;

% pendulum parameters
m_v = 1;
l_v = 1;
g_v = 9.81;

% parameters for aghf
X0 = [-pi/2; 0.0];
Xf = [pi/2; 0.0];
T = 1.0;
N_t = 50;
t_stack = linspace(0, T, N_t);
nx = 2;
k_sym = sym('k_sym', [1, 1], 'real');
x_matrix = sym('x_mat', [nx, N_t], 'real');

%% Construct required functions

% get discrete M and N for the single pendulum
[M_d, N_d] = construct_M_N_discrete(nx, N_t, @get_M_explicit, @get_N_explicit, ...
    m_v, l_v, x_matrix);

% replace the boundary conditions with the numeric values
fprintf("Replacing numeric values \n");
M_d_replaced = subs(M_d, [x_matrix(:, 1), x_matrix(:, end)], [X0, Xf] );
N_d_replaced = subs(N_d, [x_matrix(:, 1), x_matrix(:, end)], [X0, Xf] );
fprintf("Creating M_d_func and N_d_func \n");
M_d_func = matlabFunction(M_d_replaced(:), "Vars", {x_matrix(:)});
N_d_func = matlabFunction(N_d_replaced(:), "Vars", {x_matrix(:)});
fprintf("Computing jacobian and jacobian function \n");
[jac_M, jac_M_func] = get_jacobian_m(M_d_replaced, x_matrix);
fprintf("Finished computing jacobian and jacobian function \n");
%% get the straight line initial trajectory
init_traj = pde_ic_vec(t_stack, X0, Xf, T);

%% Run the projection method
delta_s = 1e-10;
tol = 1e-5;
M_deform = 1e10;
G_mat = [1, 0; 0, m_v^2 * l_v^4];
x_curr = init_traj(:);
int_grids = 1000; % to extract the controls
print_step = 1000;

for ii = 1 : M_deform
    [x_next, x_tilde_next, n_iter, err_g, n_value] = ...
        standard_projection_step(N_d_func, M_d_func, delta_s, @rk4, ...
            tol, x_curr, jac_M_func);
    n_stacked = reshape(n_value, [nx, N_t]);
    n_scalar_full = sum(sum(n_stacked .* (G_mat * n_stacked)));

    if mod(ii, print_step) == 0
        fprintf("Deforming: ii: %d \t n_iter = %d \t N_G_N = %f  norm(M): %f --" + ...
            "norm(x_ini-x_next) = %f \n",...
            ii, n_iter, -n_scalar_full, err_g, norm(init_traj(:)-x_next));    
            % x_curr = x_next;
    end

    if ii == 1e6

        x_next_stacked = reshape(x_next, [2, N_t]);

        U_full = extract_controls(x_next_stacked, int_grids, t_stack, m_v, l_v, g_v);
        u = U_full(2, :);
        ode_func = @(t, x) single_pendulum_dynamics(t, x, u, t_stack, m_v, l_v, g_v);
        [t_sol, x_fwd] = ode45(ode_func, t_stack, X0);
        x_fwd = x_fwd';        
        abc = 1;

        figure();
        subplot(2, 1, 1);
        plot(t_stack, init_traj(1, :)); hold on;
        plot(t_stack, x_next_stacked(1, :)); hold on;
        plot(t_stack, x_fwd(1, :));
        legend("Initial trajectory", "PDE solution", "forward simulated with ..." + ...
            "extracted_controls");
        title("State q");

        subplot(2, 1, 2);
        plot(t_stack, init_traj(2, :)); hold on;
        plot(t_stack, x_next_stacked(2, :)); hold on;
        plot(t_stack, x_fwd(2, :));
        title("State q dot")
        abc = 1;   
    end

    x_curr = x_next;
end

%% Helper functions
function [y_next, y_tilde_next, n_iter, err_M, n_value] = ...
    standard_projection_step(N_func, M_func, delta_s, int_scheme, tol, y_now, jac_M_func)
    % --------------------------------------------------------------%
    % Implementation of Algorithm 4.2 (Standard Projection Method) page 110
    % from the book "Geometric Numerical Integration" by Hairer, ...
    % --------------------------------------------------------------%

    % Solves {y(t) | ydot = f(y) and g(y) = 0 \forall t}
    dim_codomain_M = size( M_func( y_now), 1);
    curr_lambda = zeros(dim_codomain_M, 1);
    y_tilde_next = int_scheme(y_now, N_func, delta_s);
    err_M = norm(M_func(y_tilde_next));

    n_iter = 0;
    if err_M <= tol
        y_next = y_tilde_next;
    else
        while (err_M > tol)
            delta_lambda = get_delta_lambda(jac_M_func, y_tilde_next, curr_lambda, M_func);
            curr_lambda = curr_lambda + delta_lambda;
            jac_value = jac_M_func(y_tilde_next);
            % for now we just handle the case where jac_value is a matrix
            projection_val = jac_value' * curr_lambda;
            y_next = y_tilde_next + projection_val; % check if we modifying the boundary

            err_M = norm(M_func(y_next));
            n_iter = n_iter + 1;

        end
    end
    n_value = N_func(y_next);
end

function delta_lambda = get_delta_lambda(jacobian_M, y_tilde, curr_lambda, M_func)
    jac_val = jacobian_M(y_tilde);
    p1 = - pinv(jac_val * jac_val');
    extra_val = jac_val' * curr_lambda;
    p2 = M_func(y_tilde + extra_val);
    delta_lambda = p1 * p2;
end

function [M_d, N_d] = construct_M_N_discrete(nx, N_t, M_handle, N_handle, mass_v, l_v, ...
    x_matrix)

    M_d = sym(zeros([nx, N_t]));
    N_d = sym(zeros([nx, N_t]));
    h = 1 / N_t;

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

% projection method functions
function [jac_M, jac_M_func] = get_jacobian_m(M_d_matrix, x_matrix)
    % x_matrix_aligned = x_matrix(:, 2 : end - 1);
    x_matrix_aligned = x_matrix(:);
    % x_matrix_aligned = x_matrix_aligned(:);

    M_d_vector = M_d_matrix(:);

    jac_M = jacobian(M_d_vector, x_matrix_aligned);
    jac_M_func = matlabFunction(jac_M, "Vars", {x_matrix(:)});

end

function xt_0 = pde_ic_vec(t, X0, Xf, T)
    
    xt_0 = X0 + t.*(Xf-X0)/T; % straight line connecting initial point to end point
    % xt_0(3, :) = X0(3) + sin(pi*(t/T));
    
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

% Helper functions to extract controls and forward simulate the solution
function [dxdt] = single_pendulum_dynamics(t, x, u, time_u, m_v, l_v, g_v)
    q = x(1);
    qd = x(2);
    u_curr = interp1(time_u, u, t);
    qdd = (-g_v/l_v) * cos(q) + (u_curr / m_v * l_v^2);
    dxdt = [qd; qdd];
end

function [U_full] = extract_controls(sol, int_grids, t_stack, m_v, l_v, g_v)
    % hard coded for single pendulum
    tpoints_new = int_grids;
    T = t_stack(end);
    % budrift = zeros(1, tpoints_new);
    bufull = zeros(2, tpoints_new);
    tnew = linspace(0, T, tpoints_new);
    p = zeros(2, tpoints_new);

    for ii = 1 : 2
        p(ii, :) = spline(t_stack, sol(ii, :), tnew);
    end
    
    t0 = 0;
    x_state_init = p(:, 1);
    q_0 = x_state_init(1);
    qd_0 = x_state_init(2);
    [~, drift0] = get_F_bar_inv_F_d(q_0, qd_0, m_v, l_v, g_v);
    dp = [drift0 diff(p.') .'/ (T / (tpoints_new - 1))];

    for ii = 1 : tpoints_new
        q = p(1, ii);
        qd = p(2, ii);
        [F_bar_inv, drift] = get_F_bar_inv_F_d(q, qd, m_v, l_v, g_v);
        bufull(:, ii) = F_bar_inv * ( dp(:, ii) - drift );
    end
    U_full = interp1(tnew, bufull', t_stack);
    U_full = U_full';
end

function [F_bar_inv, F_d] = get_F_bar_inv_F_d(q, qd, m_v, l_v, g_v)
    F_bar_inv = diag([1, m_v*l_v^2]);
    x2 = qd;
    x1 = q;
    F_d = [x2; (-g_v / l_v) * cos(x1)];
end
