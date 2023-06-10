% we want to make sure that the dynamics of the double pendulum obtained
% from the urdf are equal to the ones derived with Challen's code.
% Thus, we will compare inertia and coriolis matrices, compare simulations
% and the lagrangian.

% clc; clear; close all;
clear; close all;

FP_BASE = "/home/cesarramos/repos/AGHF";

s_aghf = makefuns_aghf();
s_plot = makefuns_plot();

urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/dpend_v5.urdf";

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);

n = model.NB;
m_dim = n; % I assumed this
B = eye(n, m_dim);

% used in challens code
mass = 1;
l = 1;


% comparing matrices M, C
q_s = sym('q', [n, 1], 'real');
qd_s = sym('qd', [n, 1], 'real');
[M, C, ~, ~] = differentiate_FDcrb(model, q_s, qd_s);


M_s = D_2link_Ac(mass, l, q_s);
C_s = C_2link_Ac(mass, l, q_s, qd_s);
g_s = G_2link_Ac(mass, l, q_s); %gravity vector

simplify(M)
M_s

%% dynamics v1
X0 = [0.0; 0.0; 0.0; 0.0];
T = 5.0;
tspan = 0.0 : 0.01 : T;
[t, x] = ode45(@(t, x) odefun(t, x, n, model, B), tspan, X0);
figure(1)
subplot(2, 1, 1);
plot(t, x(:, 1));
xlabel('time[s]');
ylabel('q1');
grid on;

subplot(2, 1, 2);
plot(t, x(:, 2));
xlabel('time[s]');
ylabel('q2');
grid on;

%% dynamics v2

[t_c, x_c] = ode45(@(t, x) odefun_c(t, x, n, mass, l), tspan, X0);
figure(2)
subplot(2, 1, 1);
plot(t_c, x_c(:, 1));
xlabel('time[s]');
ylabel('q1');
grid on;

subplot(2, 1, 2);
plot(t_c, x_c(:, 2));
xlabel('time[s]');
ylabel('q2');
grid on;

%% helpers
function dxdt = odefun_c(t, x, n, mass, l)
    q = x(1 : n);
    qd = x(n + 1 : 2 * n);
    M = D_2link_Ac(mass,l,q);
    C = C_2link_Ac(mass,l,q,qd);
    g = G_2link_Ac(mass,l,q); %gravity vector
    qdd = M\(-C*qd-g);
    
    dxdt = [qd;
            qdd];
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