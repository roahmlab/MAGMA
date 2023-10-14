% For the planar double pendulum we want to find the obstacle 
% (c, r, R) where c is its positionin R^2, r the actual radius 
% of the obstacle, R the radius at which we start penalizing.

% in the spectral method the initial value of the coefficients
% determine the initial trajectory. It is required that the end
% effector of the initial trajectory does not go through the obstacle.

% 0. Making sure the angle convention makes sense
% 1. We use part of the spectral code to obtain the initial trajectory.
% 2. We run FK on the joints and plot it
% 3. We manually choose an obstacle that is not in the trajectory
%    of the end effector.

clear; clc; close all;

% 0
x0 = [pi; 0; 0; 0]; % initial angle and velocity at t = -1
xf = [pi/2; 0; 0; 0]; % final angle at t = 1;
NB = 2;

x0_t = [-pi/2; 0; 0; 0]; % initial angle and velocity at t = -1

g_v = 9.81;
m_v = 1;
l_v = 1;
t0 = 0;
tf = 1;
t = [t0, tf];
options = odeset('RelTol', 1e-6, 'AbsTol', 1e-6);
% we do a simple simulation to verify the coordinates
ode_func = @(tau, x) pendulum_dynamics([], x, [], [], m_v, l_v, @mass_func, @cor_func, @gravity_func);
    [t_sol, x_fwd] = ode45(ode_func, t, x0_t, options);
% figure(1)
% plot(t_sol, x_fwd(:, 1), 'DisplayName', 'q1');
% hold on;
% plot(t_sol, x_fwd(:, 2), 'DisplayName', 'q2');


% 2

% we generate our usual initial trajectory
% ( a line that connect the initial pose to the final pose
dt = 1e-3;
t_span = 0 : dt : tf;
init_traj = x0 + ( (xf - x0) / tf ) * t_span;
init_traj = init_traj.';
figure(2)
plot(t_span, init_traj(:, 1), 'DisplayName', 'q1');
hold on;
plot(t_span, init_traj(:, 2), 'DisplayName', 'q2');
% forward kinematics
q1_vec = init_traj(:, 1);
q2_vec = init_traj(:, 2);
x_ee_mat = fk_double_pendulum(q1_vec, q2_vec, l_v);

size(x_ee_mat)
figure(3);
scatter(x_ee_mat(:, 1), x_ee_mat(:, 2), 'Marker', '.', ...
    'MarkerFaceColor', 'b', 'MarkerEdgeColor', 'b');
xlim([-2.5, 0.5]);
ylim([-0.2, 1]);
xlabel('X position of end effector');
ylabel('Y position of end effector');
grid on;
% generate the aghf problem


s_max = 1.0;
chebnodes = 10;
s_span = [0, s_max];
N = 5;
curr_coeffs = zeros(N*NB, 1); % first N coefficients correspond to q1, last N to q2
%%
options = odeset('RelTol', 1e-2, 'AbsTol', 1e-2);
[sol, coeffs, t, Int_optcoeffs, Int_all, ...
    x_optcoeffs, Int_bccoeffs, x_bccoeffs, t_solve] = ...
    run_double_pendulum_faster(N, chebnodes, g_v, l_v, NB, x0, xf, ...
    s_span, curr_coeffs, options, @N_func_no_barrier, [], [], []);
t_solve

%% solve the aghf with obstacles
c_obs = [-0.5; 0.25];
r_obs = 0.1;
R_obs = 0.3;
options = odeset('RelTol', 1e-2, 'AbsTol', 1e-2);
[sol, coeffs, t, Int_optcoeffs, Int_all, ...
    x_optcoeffs, Int_bccoeffs, x_bccoeffs, t_solve] = ...
    run_double_pendulum_faster(N, chebnodes, g_v, l_v, NB, x0, xf, ...
    s_span, curr_coeffs, options, @N_w_obs, c_obs, r_obs, R_obs);
t_solve
%% plot the aghf solution
dt_soln = 1e-5;
options_soln = odeset('RelTol', 1e-4, 'AbsTol', 1e-4);
[t_sol, x_fwd, x_spe, U_full] = get_solns_spectral(dt_soln, x0, xf, sol, Int_optcoeffs, x_optcoeffs,...
    Int_bccoeffs, x_bccoeffs, Int_all, N, NB, @mass_func, @cor_func, @gravity_func, options_soln);
figure(4);
subplot(2, 2, 1);
plot(t_sol, x_fwd(:, 1)); hold on;
plot(t_sol, x_spe(:, 1));
title('q1');
legend('fwd solution', 'pde simulation');

subplot(2, 2, 2);
plot(t_sol, x_fwd(:, 2)); hold on;
plot(t_sol, x_spe(:, 2));
title('q2');
legend('fwd solution', 'pde simulation');

subplot(2, 2, 3);
plot(t_sol, x_fwd(:, 3)); hold on;
plot(t_sol, x_spe(:, 3));
title('q1 dot');
legend('fwd solution', 'pde simulation');

subplot(2, 2, 4);
plot(t_sol, x_fwd(:, 4)); hold on;
plot(t_sol, x_spe(:, 4));
title('q2 dot');
legend('fwd solution', 'pde simulation');

%% solve the forward kinematics for the aghf solution
q1_vec = init_traj(:, 1);
q2_vec = init_traj(:, 2);
x_ee_aghf = fk_double_pendulum(x_spe(:, 1), x_spe(:, 2), l_v);
figure(5);
title('end effector solution vs initial trajectory')
scatter(x_ee_aghf(:, 1), x_ee_aghf(:, 2), 1, t_sol, 'filled'); hold on;
% scatter(x_ee_mat(:, 1), x_ee_mat(:, 2), 'Marker', '.', ...
%     'MarkerFaceColor', 'g', 'MarkerEdgeColor', 'b');
% , 'Marker', '>', ...
%     'MarkerFaceColor', 'b', 'MarkerEdgeColor', 'b');

centerX = -0.5;     % X-coordinate of the circle's center
centerY = 0.25;     % Y-coordinate of the circle's center
r = 0.1;      % Radius of the circle
R = 0.3;
transparency = 0.5; 

theta = 0:0.01:2*pi;  % Angle values for the circle
x = centerX + r * cos(theta);
y = centerY + r * sin(theta);

x_b = centerX + R * cos(theta);
y_b = centerY + R * sin(theta);

% Draw the circle with transparency
h = patch(x, y, 'blue');
set(h, 'FaceAlpha', transparency);

h_2 = patch(x_b, y_b, 'blue');
set(h_2, 'FaceAlpha', transparency);

colormap(jet);
colorbar;
xlim([-2.1, 0]);
ylim([-0.5, 1.1]);
xlabel('X position of end effector');
ylabel('Y position of end effector');
grid on;

%%
figure()
plot(U_full')

















































































