clc; clear; close all;

s_aghf = makefuns_aghf();
s_plot = makefuns_plot();

% urdf_filename = '/home/awdw/geo_roahm/CesarCode/urdf_aghf/urdf/double_pend.urdf';
% urdf_filename = '/home/awdw/geo_roahm/CesarCode/urdf_aghf/urdf/double_pendulum_v2.urdf';
urdf_filename = '/home/awdw/geo_roahm/CesarCode/urdf_aghf/urdf/double_pend_v4.urdf';

% create the Matlab model in Roy Featherstone format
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
simplify(M)
%%


% X0 = [pi/2; zeros(n-1, 1); zeros(n, 1)];
% X0 = [pi/2; pi/2*ones(n-1, 1); zeros(n, 1)];
% X0 = rand(4, 1);
X0 = [0; pi/2; 0 ;0];

T = 5.0;
tspan = 0.0 : 0.01 : T;

[t, x] = ode45(@(t, x) odefun(t, x, n, model, B), tspan, X0);
figure(1);
plot(x(:, 1)); hold on;
plot(x(:, 2));
legend('q1', 'q2');
%%

%%
figure(2);
renderDoublePendulum(x(:, 1), x(:, 2), t);
%% functions
function renderDoublePendulum(theta1, theta2, time)
    % Parameters
    L1 = 1;     % Length of the first pendulum
    L2 = 1;     % Length of the second pendulum
    
    % Preallocate arrays for storing the pendulum positions
    x1 = L1 * sin(theta1);
    y1 = -L1 * cos(theta1);
    x2 = x1 + L2 * sin(theta2);
    y2 = y1 - L2 * cos(theta2);
    

    % Plotting
    figure;
    for i = 1:numel(theta1)
        plot([0, x1(i), x2(i)], [0, y1(i), y2(i)], 'LineWidth', 2);
        hold on;
        plot(x1(i), y1(i), 'ro', 'MarkerSize', 5, 'MarkerFaceColor', 'r');
        plot(x2(i), y2(i), 'ro', 'MarkerSize', 5, 'MarkerFaceColor', 'r');
        hold off;
        axis equal;
        xlim([-L1 - L2, L1 + L2]);
        ylim([-L1 - L2, L1 + L2]);
        title(sprintf('Double Pendulum Movement at t = %.2f', time(i)));
        xlabel('x');
        ylabel('y');
        drawnow;
    end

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
    u = [0; 0];
    [M, C, ~, ~] = differentiate_FDcrb(model, q, qd);
    qdd = M \ (B*u - C);
    dxdt = [qd; qdd];
end
