% 1. We use the analytical expressions of M and N to form a system of 
% odes that satisfy the (IFF) extremal requirement.
% 2. Extract the controls
% 3. Forward simulate

close all; clc; clear all;

y0 = [-pi/2; 1; 0.0];
T = 10.0;
N_t = 200;
t_span = linspace(0, T, N_t);
g_v = 9.81;
l_v = 1;
m_v = 1;
ode_fun = @(t, y) m_n_dynamics(t, y, g_v, l_v);

[t_sol, y_sol] = ode45(ode_fun, t_span, y0);
 % plot(y_sol(:, 1)); hold on; plot(y_sol(:, 2));%hold on; plot(y_sol(:, 3));

%% extracting states and control
x_sol = [y_sol(:, 1)'; y_sol(:, 2)'];
xd_sol = [y_sol(:, 2)'; y_sol(:, 3)'];
int_grids = 1000;

[U_full] = extract_controls(x_sol, int_grids, t_span, m_v, l_v, g_v);

%% Helper functions
function [dydt] = m_n_dynamics(t, y, g_v, l_v)
    % hard-coded for the single pendulum
    dydt = [
        y(2);
        y(3);
        (g_v / l_v) * sin(y(1)) * y(2);
        ];
end

function [F_bar_inv, F_d] = get_F_bar_inv_F_d(q, qd, m_v, l_v, g_v)
    F_bar_inv = diag([1, m_v*l_v^2]);
    x2 = qd;
    x1 = q;
    F_d = [x2; (-g_v / l_v) * cos(x1)];
end

function [U_full] = extract_controls(x_sol, int_grids, t_stack, m_v, l_v, g_v)
    % hard coded for single pendulum
    tpoints_new = int_grids;
    T = t_stack(end);
    % budrift = zeros(1, tpoints_new);
    bufull = zeros(2, tpoints_new);
    tnew = linspace(0, T, tpoints_new);
    p = zeros(2, tpoints_new);

    for ii = 1 : 2
        p(ii, :) = spline(t_stack, x_sol(ii, :), tnew);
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
