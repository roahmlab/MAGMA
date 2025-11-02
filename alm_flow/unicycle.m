% Phase 1 Phase 2 using pseudospectral
% The RHS is the whole NMT!
% Modified for Unicycle Dynamics

close all;
clear all;
clc;

%% Add paths
addpath("folder_sym/");
addpath("cheb_helper_functions/");

%% folders and stuff
folder_sym = "folder_sym";

%% Parameters
use_out_fcn = false;
NB = 3;  % State dimension: [x, y, θ], NOT NUMBER OF BODIES, IT USED TO BE NUMBER OF BODIES< BUT NOT HERE

% Obstacle definition: [x_obs, y_obs, radius]
obstacles = [];
% obstacles = [0.5, 0.5, 0.2];  % Single obstacle example
% obstacles = [0.3, 0.3, 0.15; 
%              0.7, 0.7, 0.15];  % Multiple obstacles

if isempty(obstacles)
    n_obstacles = 0;
else
    n_obstacles = size(obstacles, 1);
end

%% Penalty parameters
k_alm = 1e5;  % Dynamic Feasibility term

% Constraint penalties
k_cons_state = 0;   % State constraint penalty
k_cons_obs = 0;     % Obstacle avoidance penalty
k_cons_input = 0;   % Control input constraint penalty

c_cons_alm = 1e3;   % Smoothing parameter
s_max_alm = 10;  % Integration parameter range
scaling_alm = 1.0;    % Scaling factor

abs_tol = 1e-8;
rel_tol = 1e-8;

%% Initial and Final Conditions
x0 = [0; 0; -pi/2];    % Initial: [x, y, θ] at t = -1
xf = [1; 1; pi/2];     % Final: [x, y, θ] at t = 1
s_span_alm = [0 s_max_alm];

p = 7; % degree of the polynomial
cons_flag = [1, 1, 1];  % [obstacles, inputs, states]

%% Control and State Limits
% Control limits (angular velocity)
u_cmin = -2.0;   % Minimum angular velocity
u_cmax = 2.0;    % Maximum angular velocity

% State limits [x, y, θ]
x_cmin = [-2; -2; -2*pi];  % [x_min, y_min, θ_min]
x_cmax = [2; 2; 2*pi];     % [x_max, y_max, θ_max]

%% Define constraint functions
% Obstacle avoidance: g = r^2 - ||pos - obs_pos||^2 <= 0
g_alm = @(obs_pos, fk_val, obs_rad) obs_rad^2 - norm(obs_pos - fk_val)^2;

% Smooth activation function
act_fn_alm = @(g_val, c_cons) 0.5 + 0.5 .* tanh(c_cons * g_val);

% Barrier function (not used in Augmented Lagrangian)
barr_fn_alm = @(g_val, S_val, k_cons) k_cons .* exp(g_val) * S_val;

%% Total constraints
% Count: obstacles + state bounds (2*NB) + control bounds (2)
total_constraints = 0;  % Set to 0 to disable all constraints initially
% total_constraints = n_obstacles + 2*NB + 2;  % Enable when needed

%% Generate symbolic Lagrangian terms
tic;
[rhs_aghf_alm, dL_dx_name_alm, dL_dxd_name_alm, L_alm, b_alm, g_max_alm_fn, ...
    db_dx_fn, u_c_recovery_fn, u_c_effort_fn, fn_L_dynamics_out, fn_aug_constraints_out, ...
    rhs_aghf_P_alm, fn_u_ci, fn_u_ci_cost] = ...
    sym_lagr_unicycle(p, NB, ...
        folder_sym, obstacles, g_alm, act_fn_alm, barr_fn_alm, "ph1", ...
        u_cmin, u_cmax, x_cmin, x_cmax, total_constraints);
disp("Done with RHS Symbolic Generation")
t_rhs = toc;

%% Compute Chebyshev stuff
chebnodes = (cos(pi * (0:p) / p))';  % Chebyshev nodes from 1 to -1
D = chebdiff(chebnodes, p);          % First derivative matrix
D2 = D^2;                             % Second derivative matrix

%% Generate initial guess (straight line in state space)
init_x = linspace(xf(1), x0(1), numel(chebnodes)).';
init_y = linspace(xf(2), x0(2), numel(chebnodes)).';
init_theta = linspace(xf(3), x0(3), numel(chebnodes)).';
init_ps = [init_x, init_y, init_theta];  % [p+1 × 3]

% For unicycle, we only need the interior nodes of the state

init_aps = init_ps(2:end-1, :);  % Remove boundary conditions only
init_aps = init_aps(:);  % Flatten to column vector

% Initialize dual variables
n_dual_cheby = (p-1) * total_constraints;
init_u_cheby = zeros(p-1, total_constraints);
init_combined = [init_aps(:); init_u_cheby(:)];

%% Helper functions for plotting and evaluating in Chebyshev basis
syms r  % time variable
dt = 1e-2;
t = (-1 : dt : 1)';

% Chebyshev polynomials for interpolation
q = matlabFunction(chebyshevT([0 : p], r));
q_mat = apply_func_to_vector(q, t);

%% Function Handles
rhs_fun_alm = str2func(rhs_aghf_alm);
rhs_fun_P_alm = 0;
L_fun_alm = str2func(L_alm);
g_max_lam_alm = str2func(g_max_alm_fn);
u_c_recovery_handle = str2func(u_c_recovery_fn);
u_c_effort_handle = str2func(u_c_effort_fn);
u_ci_handle = str2func(fn_u_ci);
u_ci_effort_handle = str2func(fn_u_ci_cost);
L_dynamics_fun = str2func(fn_L_dynamics_out);
if total_constraints > 0
    aug_constraints_fun = str2func(fn_aug_constraints_out);
else
    aug_constraints_fun = @(varargin) 0;
end

%% Setup integration options
if use_out_fcn
    options = odeset('AbsTol', 1e-6, 'RelTol', 1e-6, 'OutputFcn', ...
        @(s, aps, flag) outputaghfMINE(s, aps, flag, q, D, D2, k_alm, x0, xf, p, NB, ...
                                 chebnodes, k_cons_alm, c_cons_alm, ...
                                 rhs_fun_alm, L_fun_alm, scaling_alm, ...
                                 g_max_lam_alm, u_c_recovery_handle, u_c_effort_handle, ...
                                 total_constraints, u_cmin, u_cmax, L_dynamics_fun, aug_constraints_fun));
else
    options = odeset('AbsTol', 1e-8, 'RelTol', 1e-8);
end

%% Do the actual integration
tic;
[tau, sol] = ode15s(@(s, aps_and_u) aghf_unicycle(s, total_constraints, aps_and_u, ...
    D, D2, k_alm, k_cons_input, k_cons_state, k_cons_obs, c_cons_alm, ...
    x0, xf, p, NB, rhs_fun_alm, rhs_fun_P_alm, scaling_alm, ...
    x_cmin, x_cmax, s_max_alm), ...
    s_span_alm, init_combined, options);
t_solve = toc

%% Plot initial guess
figure('Name', 'Initial Guess Trajectory');
plot(init_ps(:,1), init_ps(:,2), 'b-o', 'LineWidth', 2);
hold on;
% Plot obstacles
for ii = 1:n_obstacles
    viscircles([obstacles(ii,1), obstacles(ii,2)], obstacles(ii,3), 'Color', 'r');
end
xlabel('x');
ylabel('y');
title('Initial Guess - Unicycle Trajectory');
grid on;
axis equal;

%% Extract and plot solution
full_solution = sol(end,:)';
n_state = (p-1) * NB;
n_dual = (p-1) * total_constraints;
aps = full_solution(1:n_state);  % state coefficients
u_final = full_solution(n_state + 1:n_state + n_dual);  % multipliers

% Reshape state: aps_helper = [x, y, θ, ẋ, ẏ, θ̇] without boundary conditions
aps_helper = reshape(aps, p-1, NB);

% Add boundary conditions
x = [xf'; aps_helper; x0'];  % [(p+1) × 3]

% Compute derivatives
dx = D * x;
ddx = D2 * x;

xr = dx(:,1);
yr = dx(:,2);
thetar = dx(:,3);
sr = sqrt(xr.^2 + yr.^2) + 1e-12;    % eps to avoid div-by-zero
vt = sqrt( (xr./sr).^2 + (yr./sr).^2 );
fprintf('Mean unit-speed check: %.3f\n', mean(vt));

%% Plot final solution
% figure('Name', 'Final Solution Trajectory');
% plot(x(:,1), x(:,2), 'g-o', 'LineWidth', 2, 'MarkerSize', 6);
% hold on;
% % Plot obstacles
% for ii = 1:n_obstacles
%     viscircles([obstacles(ii,1), obstacles(ii,2)], obstacles(ii,3), 'Color', 'r', 'LineWidth', 2);
% end
% % Plot start and end
% plot(x0(1), x0(2), 'bs', 'MarkerSize', 12, 'LineWidth', 3);
% plot(xf(1), xf(2), 'rs', 'MarkerSize', 12, 'LineWidth', 3);
% % Plot orientation arrows
% quiver(x(:,1), x(:,2), 0.1*cos(x(:,3)), 0.1*sin(x(:,3)), 'k', 'LineWidth', 1.5);
% xlabel('x [m]');
% ylabel('y [m]');
% title('Final Solution - Unicycle Trajectory');
% legend('Trajectory', 'Start', 'End', 'Orientation');
% grid on;
% axis equal;

%% Invalid Control Evolution Along Integration
n_integration_steps = size(sol, 1);
u_ci_evolution = zeros(n_integration_steps, p+1, 2);  % [timesteps × nodes × 2 components]
u_ci_cost_evolution = zeros(n_integration_steps, p+1);

for step = 1:n_integration_steps
    full_solution_step = sol(step, :)';
    aps_step = full_solution_step(1:n_state);
    aps_helper_step = reshape(aps_step, p-1, NB);
    x_step = [xf'; aps_helper_step; x0'];
    dx_step = D * x_step;
    ddx_step = D2 * x_step;
    
    for i = 1:p+1
        u_ci_step = u_ci_handle(x_step(i,:)', dx_step(i,:)', ddx_step(i,:)', scaling_alm);
        u_ci_evolution(step, i, :) = u_ci_step;
        u_ci_cost_evolution(step, i) = u_ci_effort_handle(x_step(i,:)', dx_step(i,:)', ddx_step(i,:)', scaling_alm);
    end
end

%% Plot u_ci_cost evolution
fig1 = figure('Name', 'Invalid Control Cost Evolution');
imagesc(1:p+1, 1:n_integration_steps, u_ci_cost_evolution);
colorbar;
xlabel('Chebyshev Node');
ylabel('Integration Step');
title('Evolution of ||u_{ci}||^2 During Integration');
set(gca, 'YDir', 'normal');
savefig(fig1, sprintf('unicycle_u_ci_cost_heatmap_k%.0e.fig', k_alm));
saveas(fig1, sprintf('unicycle_u_ci_cost_heatmap_k%.0e.png', k_alm));

%% Plot average u_ci_cost
fig2 = figure('Name', 'Average Invalid Control Cost');
avg_u_ci_cost = mean(u_ci_cost_evolution, 2);
semilogy(1:n_integration_steps, avg_u_ci_cost, 'b-', 'LineWidth', 2);
xlabel('Integration Step');
ylabel('Average ||u_{ci}||^2');
title('Average Invalid Control Cost vs Integration Progress');
grid on;
fprintf('Initial avg u_ci_cost: %.6e\n', avg_u_ci_cost(1));
fprintf('Final avg u_ci_cost: %.6e\n', avg_u_ci_cost(end));
savefig(fig2, sprintf('unicycle_u_ci_cost_avg_k%.0e.fig', k_alm));
saveas(fig2, sprintf('unicycle_u_ci_cost_avg_k%.0e.png', k_alm));

%% Plot max u_ci_cost
fig3 = figure('Name', 'Maximum Invalid Control Cost');
max_u_ci_cost = max(u_ci_cost_evolution, [], 2);
semilogy(1:n_integration_steps, max_u_ci_cost, 'r-', 'LineWidth', 2);
xlabel('Integration Step');
ylabel('Max ||u_{ci}||^2');
title('Maximum Invalid Control Cost vs Integration Progress');
grid on;
fprintf('Initial max u_ci_cost: %.6e\n', max_u_ci_cost(1));
fprintf('Final max u_ci_cost: %.6e\n', max_u_ci_cost(end));
savefig(fig3, sprintf('unicycle_u_ci_cost_max_k%.0e.fig', k_alm));
saveas(fig3, sprintf('unicycle_u_ci_cost_max_k%.0e.png', k_alm));

%% Plot u_ci components (x and y violations)
fig4 = figure('Name', 'Invalid Control x-component Evolution');
u_ci_x_evolution = squeeze(u_ci_evolution(:, :, 1));
imagesc(1:p+1, 1:n_integration_steps, u_ci_x_evolution);
colorbar;
xlabel('Chebyshev Node');
ylabel('Integration Step');
title('Evolution of u_{ci,x} During Integration');
set(gca, 'YDir', 'normal');
savefig(fig4, sprintf('unicycle_u_ci_x_heatmap_k%.0e.fig', k_alm));
saveas(fig4, sprintf('unicycle_u_ci_x_heatmap_k%.0e.png', k_alm));

fig5 = figure('Name', 'Invalid Control y-component Evolution');
u_ci_y_evolution = squeeze(u_ci_evolution(:, :, 2));
imagesc(1:p+1, 1:n_integration_steps, u_ci_y_evolution);
colorbar;
xlabel('Chebyshev Node');
ylabel('Integration Step');
title('Evolution of u_{ci,y} During Integration');
set(gca, 'YDir', 'normal');
savefig(fig5, sprintf('unicycle_u_ci_y_heatmap_k%.0e.fig', k_alm));
saveas(fig5, sprintf('unicycle_u_ci_y_heatmap_k%.0e.png', k_alm));

%% Control plots
u_c_traj = zeros(p+1, 1);  % [p+1 × 1] - angular velocity at each node
u_c_effort_traj = zeros(p+1, 1);

for i = 1:p+1
    u_c_traj(i) = u_c_recovery_handle(x(i,:)', dx(i,:)', ddx(i,:)', scaling_alm);
    u_c_effort_traj(i) = u_c_effort_handle(x(i,:)', dx(i,:)', ddx(i,:)', scaling_alm);
end

%% Plot control
figure('Name', 'Control Input');
subplot(2,1,1);
plot(chebnodes, u_c_traj, 'b-o', 'LineWidth', 2);
hold on;
yline(u_cmin, 'r--', 'LineWidth', 1.5);
yline(u_cmax, 'r--', 'LineWidth', 1.5);
title('Optimal Angular Velocity Control');
xlabel('Time (Chebyshev nodes)');
ylabel('ω [rad/s]');
legend('Control', 'Lower bound', 'Upper bound');
grid on;

subplot(2,1,2);
plot(chebnodes, u_c_effort_traj, 'r-o', 'LineWidth', 2);
title('Control Effort ||u_c||^2');
xlabel('Time (Chebyshev nodes)');
ylabel('Control effort [(rad/s)^2]');
grid on;

fprintf('Peak control effort: %.4f\n', max(u_c_effort_traj));
fprintf('Peak angular velocity: %.4f rad/s\n', max(abs(u_c_traj)));

%% Dense interpolation for smooth plots
syms r
dt = 1e-3;
t = (-1 : dt : 1)';
q = matlabFunction(chebyshevT([0 : p], r));
q_mat = apply_func_to_vector(q, t);

% Interpolate state components
x_dense = zeros(length(t), 3);
x_dense(:,1) = q_mat * chebinterp(x(:,1));  % x
x_dense(:,2) = q_mat * chebinterp(x(:,2));  % y
x_dense(:,3) = q_mat * chebinterp(x(:,3));  % θ

% Interpolate derivatives
dx_dense = zeros(length(t), 3);
dx_dense(:,1) = q_mat * chebinterp(dx(:,1));
dx_dense(:,2) = q_mat * chebinterp(dx(:,2));
dx_dense(:,3) = q_mat * chebinterp(dx(:,3));

ddx_dense = zeros(length(t), 3);
ddx_dense(:,1) = q_mat * chebinterp(ddx(:,1));
ddx_dense(:,2) = q_mat * chebinterp(ddx(:,2));
ddx_dense(:,3) = q_mat * chebinterp(ddx(:,3));

% Compute control at dense points
n_dense = length(t);
u_c_dense = zeros(n_dense, 1);
u_c_effort_dense = zeros(n_dense, 1);

for i = 1:n_dense
    x_i = x_dense(i, :)';
    dx_i = dx_dense(i, :)';
    ddx_i = ddx_dense(i, :)';
    
    u_c_i = u_c_recovery_handle(x_i, dx_i, ddx_i, scaling_alm);
    u_c_effort_i = u_c_effort_handle(x_i, dx_i, ddx_i, scaling_alm);
    
    u_c_dense(i) = u_c_i;
    u_c_effort_dense(i) = u_c_effort_i;
end

%% Plot dense control trajectories
figure('Name', 'Dense Control Trajectory');

subplot(2,1,1);
plot(t, u_c_dense, 'b-', 'LineWidth', 2); hold on;
plot(chebnodes, u_c_traj, 'ro', 'MarkerSize', 8);
yline(u_cmin, 'r--', 'LineWidth', 1.5);
yline(u_cmax, 'r--', 'LineWidth', 1.5);
xlabel('Time t');
ylabel('Angular Velocity ω [rad/s]');
title('Dense Control Trajectory');
legend('Dense', 'Sparse nodes', 'Lower bound', 'Upper bound');
grid on;

subplot(2,1,2);
plot(t, u_c_effort_dense, 'g-', 'LineWidth', 2); hold on;
plot(chebnodes, u_c_effort_traj, 'ro', 'MarkerSize', 8);
xlabel('Time t');
ylabel('Control Effort ||u_c||² [(rad/s)²]');
title('Dense Control Effort');
legend('Dense', 'Sparse nodes');
grid on;

%% Plot state trajectories
figure('Name', 'State Trajectories');

subplot(3,1,1);
hold on;
x_t = q_mat * chebinterp(x(:,1));
plot(t, x_t, 'b-', 'LineWidth', 2);
plot(chebnodes, x(:,1), 'ro', 'MarkerSize', 6);
yline(x_cmin(1), 'k--', 'LineWidth', 1.5);
yline(x_cmax(1), 'k--', 'LineWidth', 1.5);
title('x position');
ylabel('x [m]');
legend('Trajectory', 'Nodes', 'Bounds');
grid on;

subplot(3,1,2);
hold on;
y_t = q_mat * chebinterp(x(:,2));
plot(t, y_t, 'b-', 'LineWidth', 2);
plot(chebnodes, x(:,2), 'ro', 'MarkerSize', 6);
yline(x_cmin(2), 'k--', 'LineWidth', 1.5);
yline(x_cmax(2), 'k--', 'LineWidth', 1.5);
title('y position');
ylabel('y [m]');
legend('Trajectory', 'Nodes', 'Bounds');
grid on;

subplot(3,1,3);
hold on;
theta_t = q_mat * chebinterp(x(:,3));
plot(t, theta_t, 'b-', 'LineWidth', 2);
plot(chebnodes, x(:,3), 'ro', 'MarkerSize', 6);
yline(x_cmin(3), 'k--', 'LineWidth', 1.5);
yline(x_cmax(3), 'k--', 'LineWidth', 1.5);
title('θ orientation');
ylabel('θ [rad]');
xlabel('Time t');
legend('Trajectory', 'Nodes', 'Bounds');
grid on;

%% Forward Simulate with ODE

% xr_dense = dx_dense(:,1);
% yr_dense = dx_dense(:,2);
% thetar_dense = dx_dense(:,3);
% 
% sr_dense = sqrt(xr_dense.^2 + yr_dense.^2) + 1e-12;

% overwrite u_c_dense: map θ_r  ->  θ_t
%u_c_dense = thetar_dense ./ sr_dense; 
t_start = 0;
t_end = 2;
time_u = linspace(t_start, t_end, size(u_c_dense, 1));

% Reference trajectory
x_ref_dense = [x_dense(:,1), x_dense(:,2), x_dense(:,3)];

% PD gains (for tracking)
kp = [5, 5, 10]*10;    % Position and angle gains
kd = [5, 5, 5]*10;     % Velocity gains

% ODE function for unicycle
ode_func = @(t, x) unicycle_ode(t, x, u_c_dense, time_u, kp, kd, x_ref_dense);

[t_out, x_out] = ode45(ode_func, [t_start t_end], x0);
t_out = t_out - 1;  % Adjust time to match [-1, 1]

% Extract results
x_sim = x_out(:, 1);
y_sim = x_out(:, 2);
theta_sim = x_out(:, 3);

%% Plot comparison: Collocation vs Simulation
figure('Name', 'Collocation vs Simulation');

% Subplot 1: x(t)
subplot(3,1,1);
hold on;
h1 = plot(t, x_t, 'k-', 'LineWidth', 1.5);
h2 = plot(t_out, x_sim, 'b--', 'LineWidth', 2);
title('x position');
ylabel('x [m]');
legend([h1, h2], {'AGHF', 'Fwd. Simulation'});
grid on;

% Subplot 2: y(t)
subplot(3,1,2);
hold on;
h1 = plot(t, y_t, 'k-', 'LineWidth', 1.5);
h2 = plot(t_out, y_sim, 'r--', 'LineWidth', 2);
title('y position');
ylabel('y [m]');
legend([h1, h2], {'AGHF', 'Fwd. Simulation'});
grid on;

% Subplot 3: θ(t)
subplot(3,1,3);
hold on;
h1 = plot(t, theta_t, 'k-', 'LineWidth', 1.5);
h2 = plot(t_out, theta_sim, 'g--', 'LineWidth', 2);
title('θ orientation');
ylabel('θ [rad]');
xlabel('Time [s]');
legend([h1, h2], {'AGHF', 'Fwd. Simulation'});
grid on;

%% Plot 2D trajectory comparison
figure('Name', '2D Trajectory Comparison');
hold on;
plot(x_dense(:,1), x_dense(:,2), 'k-', 'LineWidth', 2);
plot(x_sim, y_sim, 'b--', 'LineWidth', 2);
plot(x0(1), x0(2), 'gs', 'MarkerSize', 12, 'LineWidth', 2);
plot(xf(1), xf(2), 'rs', 'MarkerSize', 12, 'LineWidth', 2);

% Plot obstacles
for ii = 1:n_obstacles
    viscircles([obstacles(ii,1), obstacles(ii,2)], obstacles(ii,3), 'Color', 'r', 'LineWidth', 2);
end

% Plot orientation arrows for simulation


xlabel('x [m]');
ylabel('y [m]');
title('2D Trajectory: Collocation vs Simulation');
legend('AGHF', 'Fwd. Simulation', 'Start', 'End');
grid on;
axis equal;

%% Compute tracking errors
% Interpolate collocation solution at simulation times
x_col_interp = interp1(t, x_t, t_out, 'linear', 'extrap');
y_col_interp = interp1(t, y_t, t_out, 'linear', 'extrap');
theta_col_interp = interp1(t, theta_t, t_out, 'linear', 'extrap');

% Compute errors
error_x = x_sim - x_col_interp;
error_y = y_sim - y_col_interp;
error_theta = wrapToPi(theta_sim - theta_col_interp);
error_pos = sqrt(error_x.^2 + error_y.^2);

%% Plot tracking errors
figure('Name', 'Tracking Errors');

subplot(4,1,1);
plot(t_out, error_x, 'b-', 'LineWidth', 2);
ylabel('x error [m]');
title('Tracking Errors');
grid on;

subplot(4,1,2);
plot(t_out, error_y, 'r-', 'LineWidth', 2);
ylabel('y error [m]');
grid on;

subplot(4,1,3);
plot(t_out, error_theta, 'g-', 'LineWidth', 2);
ylabel('θ error [rad]');
grid on;

subplot(4,1,4);
plot(t_out, error_pos, 'k-', 'LineWidth', 2);
ylabel('Position error [m]');
xlabel('Time [s]');
grid on;

fprintf('\n=== Tracking Error Statistics ===\n');
fprintf('RMS position error: %.6f m\n', rms(error_pos));
fprintf('Max position error: %.6f m\n', max(error_pos));
fprintf('RMS angle error: %.6f rad\n', rms(error_theta));
fprintf('Max angle error: %.6f rad\n', max(abs(error_theta)));

%% Save data
fp_data = "../ps_aghf/tests/matlab_files/data_unicycle.mat";

init_ps_values = init_aps(:);

save(fp_data, "NB", "x0", "xf", "s_span_alm", "k_alm", "c_cons_alm", "p", ...
    "chebnodes", "D", "D2", "k_cons_input", "k_cons_obs", "k_cons_state", ...
    "obstacles", "aps", "x_t", "y_t", "theta_t", ...
    "dt", "t", "abs_tol", "rel_tol", "init_ps_values", "x_cmax", "x_cmin", ...
    "u_cmin", "u_cmax");

disp('Data saved successfully!');

%% Helper function: Unicycle ODE
function dxdt = unicycle_ode(t, x, u_c_dense, time_u, kp, kd, x_ref_dense)
    % Unicycle dynamics: ẋ = [cos(θ), sin(θ), 0]' + [0, 0, 1]'*u
    % With PD feedback for tracking
    
    theta = x(3);
    
    % Interpolate feedforward control
    u_ff = interp1(time_u, u_c_dense, t, 'linear', 'extrap');
    
    % Interpolate reference
    x_ref = interp1(time_u, x_ref_dense, t, 'linear', 'extrap')';
    
    % Tracking errors
    x_error = x - x_ref;
    
    % For unicycle, we can only control angular velocity directly
    % Position feedback is limited by the nonholonomic constraint
    u_fb = -kp(3) * x_error(3);  % Only feedback on angle
    
    % Total control
    u = u_ff ;%+ u_fb;
    
    % Unicycle dynamics
    dxdt = [cos(theta);
            sin(theta);
            u];
end