% 1. Solve the single pendulum unaugmented version using pdepe
% 2. Make sure that the forward simulation satifies the desired final and initial condition.
% 3. Plug in the solution from pdepe into M_d and N_d. Make sure N_d is zero since the solution
% is an extremal to the pde and thus, according to the Lemma, \int N * G * N dt = 0 .

% close all;
clear all;
% clc;

%% Solve pdepe

% pendulum parameters
m_v = 1;
l_v = 1;
g_v = 9.81;

% parameters for aghf
% k = 100000000000;
k = 100000;
X0 = [-pi/2; 0.0];
% Xf = [-1.3675; 0.4196];
Xf = [pi/2; 0.0];
T = 1.0;
N_t = 500;
N_s = 500;
% s_max = 10000000;
s_max = 100000;
t_stack = linspace(0, T, N_t);
s_stack = [0 logspace(-4, log10(s_max), N_s - 1)];
nx = 2;

% parameters for pdepe
m_pdepe = 0;
pde_fun = @(t, s, x, DxDt) pdefun_single_pendulum(t, s, x, DxDt, k, m_v, l_v, g_v);
ic_fun = @(t) icfun_single_pendulum(t, X0, Xf, T);
bc_fun = @(tl, xl, tr, xr, s) bcfun_single_pendulum(tl, xl, tr, xr, s, X0, Xf);
opts_pde = odeset('AbsTol', 1e-2);

% sol = pdepe(m_pdepe, pde_fun, ic_fun, bc_fun, t_stack, s_stack, opts_pde);
sol = my_pdepe(m_pdepe, pde_fun, ic_fun, bc_fun, t_stack, s_stack, opts_pde, k);
x1_sol = sol(end, :, 1);
x2_sol = sol(end, :, 2);
% x_sol_pdepe = [x1_sol; x2_sol];
% pause

%% Now we extract the controls and forward simulate
int_grids = 1000;
U_full = extract_controls(sol, int_grids, t_stack, m_v, l_v, g_v);
u = U_full(2, :);
ode_func = @(t, x) single_pendulum_dynamics(t, x, u, t_stack, m_v, l_v, g_v);
[t_sol, x_fwd] = ode45(ode_func, t_stack, X0);
x_fwd = x_fwd';
%% Plot comparison
figure();
subplot(2, 1, 1);
plot(t_stack, x1_sol, t_stack, x_fwd(1, :));
legend('pdepe solution', 'integrated path');

subplot(2, 1, 2);
plot(t_stack, x2_sol, t_stack, x_fwd(2, :));

pause
%% Construct discrete
[M_d_func, N_d_func] = construct_M_N_discrete(nx, N_t, @get_M_explicit, ...
    @get_N_explicit, m_v, l_v, g_v);

% x_matrix = sym('x_matrix', [nx, N_t], 'real');
% (x_matrix, h)
%% Test M and N with an extremal curve
h_t = t_stack(2) - t_stack(1);
% index_s = N_s;
index_s = N_s;
x_sol_pdepe = [sol(index_s, :, 1); sol(index_s, :, 2)];
M_d_val = M_d_func(x_sol_pdepe, h_t);
M_d_val = reshape(M_d_val, [2, N_t]);
N_d_val = N_d_func(x_sol_pdepe, h_t);
N_d_val = reshape(N_d_val, [2, N_t]);

G_mat = [k, 0; 0, m_v^2 * l_v^4];
n_g_n = sum(sum(N_d_val .* (G_mat * N_d_val))) / h_t;
m_g_m = sum(sum(M_d_val .* (G_mat * M_d_val))) / h_t;

n_g_n
m_g_m
% norm(M_d_val(1, :))
% norm(M_d_val(2, :))
% norm(N_d_val)

%% Helper functions for the pde of the single pendulum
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
        p(ii, :) = spline(t_stack, sol(end, :, ii), tnew);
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


function [c, f, a] = pdefun_single_pendulum(t, s, x, DxDt, k, m_v, l_v, g_v)
    % hard coded for single pendulum
    c = [1; 1];
    % f = [k * (DxDt(1) - x(2)); m_v^2 * l_v^4 * (DxDt(2) + (g_v/l_v) * cos(x(1))) ];
    f = [(DxDt(1) - x(2));  (DxDt(2) + (g_v/l_v) * cos(x(1))) ];
    a = [ 
        (g_v/k) * (sin(x(1)) * m_v^2 * l_v^3 * (DxDt(2) + (g_v/l_v) * cos(x(1)) ) );
        (k/(m_v^2 * l_v^4)) * (DxDt(1) - x(2))
    ];
end

function [pl, ql, pr, qr] = bcfun_single_pendulum(tl, xl, tr, xr, s, X0, Xf)
    pl = xl - X0;
    ql = zeros(length(X0), 1);
    
    pr = xr - Xf;
    qr = zeros(length(X0), 1);
end

function xt_0 = icfun_single_pendulum(t, X0, Xf, T)
    
    xt_0 = X0 + t*(Xf-X0)/T; % straight line connecting initial point to end point
    % xt_0(3) = X0(3) + sin(pi*(t/T));
   
    
end

% Functions for the M_N method
function [M_d_func, N_d_func] = construct_M_N_discrete(nx, N_t, M_handle, N_handle, mass_v, l_v, g_v)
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
        N_d(:, ii) = simplify(N_handle(l_v, x_curr, xd, xdd, g_v));        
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

function N = get_N_explicit(l, x, xd, xdd, g_v)
    N = [
        xdd(1) - xd(2);
        xdd(2) - (1/l) * (g_v * sin(x(1)) * xd(1)); % not sure
    ];
end

