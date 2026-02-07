clc; clear; close all;

FP_BASE = "/home/cesarramos/repos/AGHF";

s_aghf = makefuns_aghf();
s_plot = makefuns_plot();

urdf_filename = FP_BASE + "/aghf_c/urdf_aghf/urdf/single_pend_v1.urdf";

% create the Matlab model in Roy Featherstone format
model = create_model_from_urdf(urdf_filename);
robot = importrobot(urdf_filename);
% show(robot);

n = model.NB;
m_dim = n; % I assumed this
B = eye(n, m_dim);

% simulate
X0 = [0; 0];
T = 5.0;
tspan = 0.0 : 0.01 : T;
[t, x] = ode45(@(t, x) odefun(t, x, n, model, B), tspan, X0);
figure(1);
plot(t, x(:, 1)); hold on;
grid on;
xlabel('time[s]');
ylabel('q1');

legend('q1');

%%
showmotion(model, t.', x(:, 1).');

%%
X0_c = [0.0; 0];
% tspan = 0.0 : 0.01 : 10;
[t_c, x_c] = ode45(@(t, x) odefun_c(t, x, B, n), tspan, X0_c);
figure(2);
% plot(-x_c(:, 1) + pi/2);
plot(t_c,  x_c(:, 1) );
legend('q1');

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