% We run the AGHF for the double pendulum with a single obstacle
clear; clc; close all;
% c_obs = [-0.5; 0.25];
% r_obs = 0.1;
% R_obs = 0.3;

% N_func = matlabFunction(N, "Vars", {q(1), q(2), qd(1), qd(2),...
%     qdd(1), qdd(2), qddd(1), qddd(2), c_obs(1), c_obs(2), r_obs(1), ...
%     R_obs(1)}, "File", "N_w_obs.m");

x0 = [pi; 0; 0; 0; 0; 0]; % initial angle and velocity at t = -1
xf = [pi/2; 0; 0; 0; 0; 0]; % final angle at t = 1;
g_v = 9.81;
m_v = 1;
l_v = 1;
NB = 3;

s_max = 1.0;
chebnodes = 10;
s_span = [0, s_max];
N = 5;
curr_coeffs = zeros(N*NB, 1); % first N coefficients correspond to q1, last N to q2
c_obs = [-0.5; 0.25];
r_obs = 0.1;
R_obs = 0.3;
options = odeset('RelTol', 1e-4, 'AbsTol', 1e-4);
[sol, coeffs, t, Int_optcoeffs, Int_all, ...
    x_optcoeffs, Int_bccoeffs, x_bccoeffs, t_solve] = ...
    run_triple_pendulum_faster(N, chebnodes, g_v, l_v, NB, x0, xf, ...
    s_span, curr_coeffs, options, @N_w_obs, c_obs, r_obs, R_obs);
t_solve

%% get the solution
dt_soln = 1e-5;
options_soln = odeset('RelTol', 1e-3, 'AbsTol', 1e-3);
[t_sol, x_fwd, x_spe, U_full] = get_solns_spectral(dt_soln, x0, xf, sol, Int_optcoeffs, x_optcoeffs,...
    Int_bccoeffs, x_bccoeffs, Int_all, N, NB, @mass_func, @cor_func, @gravity_func, options_soln);

%% Plot the aghf solution for each joint
figure();
subplot(2, 3, 1);
plot(t_sol, x_fwd(:, 1)); hold on;
plot(t_sol, x_spe(:, 1));
title('q1');
legend('fwd solution', 'pde simulation');

subplot(2, 3, 2);
plot(t_sol, x_fwd(:, 2)); hold on;
plot(t_sol, x_spe(:, 2));
title('q2');
legend('fwd solution', 'pde simulation');

subplot(2, 3, 3);
plot(t_sol, x_fwd(:, 3)); hold on;
plot(t_sol, x_spe(:, 3));
title('q3');
legend('fwd solution', 'pde simulation');

subplot(2, 3, 4);
plot(t_sol, x_fwd(:, 4)); hold on;
plot(t_sol, x_spe(:, 4));
title('q1 dot');
legend('fwd solution', 'pde simulation');

subplot(2, 3, 5);
plot(t_sol, x_fwd(:, 5)); hold on;
plot(t_sol, x_spe(:, 5));
title('q2 dot');
legend('fwd solution', 'pde simulation');

subplot(2, 3, 6);
plot(t_sol, x_fwd(:, 6)); hold on;
plot(t_sol, x_spe(:, 6));
title('q3 dot');
legend('fwd solution', 'pde simulation');

%%
transparency = 0.5;
theta = 0:0.01:2*pi;  % Angle values for the circle
centerX = c_obs(1);     % X-coordinate of the circle's center
centerY = c_obs(2);     % Y-coordinate of the circle's center
r = r_obs(1);      % Radius of the circle
R = R_obs(1);

% final position of the end effector
final_pos_ee = fk_triple_pendulum(xf(1), xf(2), xf(3), l_v); 
% trajectory from aghf with obstacles
x_ee_aghf = fk_triple_pendulum(x_fwd(:, 1), x_fwd(:, 2), x_fwd(:, 3), l_v);
figure();
title('end effector solution vs initial trajectory')
scatter(x_ee_aghf(:, 1), x_ee_aghf(:, 2), 1, t_sol, 'filled', ...
    'DisplayName', "trajectory of end effector aghf"); 
hold on;
% draw the single obstacle
x = centerX + r * cos(theta);
y = centerY + r * sin(theta);
x_b = centerX + R * cos(theta);
y_b = centerY + R * sin(theta);
h = patch(x, y, 'blue');
set(h, 'FaceAlpha', transparency, 'DisplayName', 'obstacle r');

h_2 = patch(x_b, y_b, 'r');
set(h_2, 'FaceAlpha', transparency, 'DisplayName', 'obstacle R');
colormap(jet);
colorbar;
% xlim([-2.1, 0]);
% ylim([-0.5, 1.1]);
xlabel('X position of end effector');
ylabel('Y position of end effector');

plot(final_pos_ee(1), final_pos_ee(2), 'x','MarkerSize',50, ...
    'DisplayName', "final position ee desired");
legend();

grid on;

%% Controls
figure();
plot(U_full');