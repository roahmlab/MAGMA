close all; clear; clc;

urdf_filename = '/home/cesarch/repos/DRD/urdf/iiwa14.urdf';

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

%%
n = model.NB;
m = n; % fully actuated, I assumed this
lambda = 1;
G = eye(2*n+m, 2*n+m);
G(1:2*n-m, 1:2*n-m) = G(1:2*n-m, 1:2*n-m) * lambda;
% L = get_jacobian(z, n, m, model, B, G);
q_s = sym('q', [n, 1]);
qd_s = sym('qd', [n, 1]);
qdd_s = sym('qdd', [n, 1]);
x_s = [q_s; qd_s];
u_s = sym('u', [m, 1]);
ud_s = sym('ud', [m, 1]);
y_s = [x_s; u_s];
ydot = [qd_s; qdd_s; ud_s];
% Arbitrarily chosen B
B = eye(n, m);
[M_s, C_s, ~, ~] = differentiate_FDcrb(model, q_s, qd_s);

%%
F_d_sym = [x_s(n+1 : 2*n); inv(M_s)*(B_s*u_s - C_s); zeros(m, 1)];
L = (ydot - F_d_sym).' * G * (ydot - F_d_sym);
%%
jac_L = jacobian(L, y_s);

%% helper function
function L = get_jacobian(z, n, m, model, B, G)
    % z = [q, qd, qdd, u]
    % y = [q, qd, u], q nx1, qd nx1, u m x 1
    % z = [y; ydot]
    q = z(1 : n);
    qd = z(n+1 : 2*n);
    qdd = z(2*n+1 : 3*n);
    u = z(3*n + 1 : end);
    y = [q; qd; u];

    [M, C, dMdq, dCdx] = differentiate_FDcrb(model, q, qd);
    F_d = [y(n+1 : 2*n); inv(M)*(B*u - C); zeros(m, 1)];
    L = (ydot - F_d).' * G * (ydot - F_d);
end