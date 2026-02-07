clc; clear; close all;

urdf_filename = '/home/cesarramos/repos/AGHF/aghf_c/urdf_aghf/urdf/single_pend_v1.urdf';
model = create_model_from_urdf(urdf_filename);

% parameters of the sytem
n = model.NB;
n
m_dim = n; % I assumed this
B = eye(n, m_dim);

q_s = sym('q', [n, 1], 'real');
qd_s = sym('qd', [n, 1], 'real');
[M, C, ~, ~] = differentiate_FDcrb(model, q_s, qd_s);

M
X0 = [pi/2; 0];
T = 5.0;
tspan = 0.0 : 0.01 : T;
[t, x] = ode45(@(t, x) odefun(t, x, n, model, B), tspan, X0);
figure(1);
plot(x(:, 1)); hold on;
% plot(x(:, 2));
legend('q1');

%% helper functions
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
    u = [0];
    [M, C, ~, ~] = differentiate_FDcrb(model, q, qd);
    qdd = (B*u - C) / M;
    dxdt = [qd; qdd];
end
