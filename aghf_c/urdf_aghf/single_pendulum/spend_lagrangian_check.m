% compares the dynamics of the pendulum from an urdf and using Challen's
% values
% also checks dL_dy symbolically

clc; clear; close all;

FP_BASE = "/home/cesarramos/repos/AGHF";

s_aghf = makefuns_aghf();
s_plot = makefuns_plot();

urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/single_pend_v1.urdf";

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

n = model.NB;
m_dim = n; % I assumed this
B = eye(n, m_dim);

% simulate
X0 = [0; 0];
T = 5.0;
tspan = 0.0 : 0.01 : T;
[t, x] = ode45(@(t, x) odefun(t, x, n, model, B), tspan, X0);
figure(1);
plot(x(:, 1)); hold on;
legend('q1');

% visualize
% showmotion(model, t.', x(:, 1).');

%%
X0_c = [0; 0];
[t_c, x_c] = ode45(@(t, x) odefun_c(t, x, B, n), tspan, X0_c);
figure(2);
plot(x_c(:, 1) );
legend('q1');

%% Now we will compare the lagrangian
lambda = 1;
G = eye(2*n+m_dim, 2*n+m_dim);
G(1:2*n, 1:2*n) = G(1:2*n, 1:2*n) * lambda;

q_s = sym('q', [n, 1]);
qd_s = sym('qd', [n, 1]);
qdd_s = sym('qdd', [n, 1]);
x_s = [q_s; qd_s];
u_s = sym('u', [m_dim, 1]);
ud_s = sym('ud', [m_dim, 1]);
y_s = [x_s; u_s];
ydot = [qd_s; qdd_s; ud_s];

B_s = B;
[M_s, C_s, dM_dq_s, dC_dx_s] = differentiate_FDcrb(model, q_s, qd_s);

F_d_sym = [x_s(n+1 : 2*n); inv(M_s)*(B_s*u_s - C_s); zeros(m_dim, 1)];

L = (ydot - F_d_sym).' * G * (ydot - F_d_sym);
jac_L = jacobian(L, y_s);

%% now using my function
y_s_fin = [y_s; qdd_s; u_s; ud_s];
y_values = rand(length(y_s_fin), 1);

M = double(subs(M_s, y_s_fin, y_values));
C = double(subs(C_s, y_s_fin, y_values));

dM_dq = double(subs(dM_dq_s, y_s_fin, y_values));


dC_dx = double(subs(dC_dx_s, y_s_fin, y_values));

qd = double(subs(qd_s, y_s_fin, y_values));

qdd = double(subs(qdd_s, y_s_fin, y_values));
u = double(subs(u_s, y_s_fin, y_values));
ud = double(subs(ud_s, y_s_fin, y_values));


pL_py = s_aghf.get_pL_py(M, C, dM_dq, dC_dx, n, m_dim, B, qd, qdd, u, ud, G);

jac_L_value = double(subs(jac_L, y_s_fin, y_values));
%%
pL_py
jac_L_value'
%% helper functions
function dxdt = odefun_c(t, x, B, n)
    q = x(1 : n);
    qd = x(n + 1 : 2 * n);    
    l = 1;
    m = 1;
    C = 0;
    G = (981 * l * m * cos(q)) / 100;
    D = (l^2 * m) ;
    u = zeros(n, 1);
    qdd = D \ (B*u - C*qd - G);
    dxdt = [qd; qdd];

end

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