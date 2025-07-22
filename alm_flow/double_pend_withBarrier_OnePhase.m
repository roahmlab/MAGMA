% Phase 2 using pseudospectral with BARRIER METHODS
% The RHS is the whole NMT!

close all;
clear all;
clc;

%% Add paths
addpath("folder_sym/");
addpath("cheb_helper_functions/");
addpath("double_pendulum_dynamics/");

%% folders and stuff
folder_sym = "folder_sym";

%% Parameters
use_out_fcn = false;
NB = 2;
obstacles = [-0.98, 0, 0.14, 0.3];% Original 
n_obstacles = size(obstacles, 1);

%% Control limits (added for barrier method, needs looser constraints)
u_cmin = 0.1*[-300;-300];
u_cmax = 0.1*[300;300];

k_ph2 = 1e5;  % Include dynamics penalty
k_cons_ph2 = 1e4;
c_cons_ph2 = 1e2;
s_max_ph2 = 1e1;
scaling_ph2 = 1.0;

abs_tol = 1e-4;
rel_tol = 1e-4;

x0 = [-pi/2; 0; 0; 0]; % initial angle and velocity at t = -1
xf = [pi/2; 0; 0; 0];
s_span_ph2 = [0 s_max_ph2];
p = 11; % degree of the polynomial

%% Generate the symbolic RHS
mass_fn = "D_" + string(NB) + "link_Ac_cm";
cor_fn = "C_" + string(NB) + "link_Ac_cm";
gravity_fn = "G_" + string(NB) + "link_Ac_cm";

g_ph2 = @(obs_pos, fk_val, obs_rad) obs_rad^2 - (norm(obs_pos-fk_val))^2;
act_fn_ph2 = @(g_val, c_cons) 0.5 + 0.5 .* tanh( c_cons * g_val );
barr_fn_ph2 = @(g_val, S_val, k_cons) k_cons .* exp(g_val) * S_val;

fk_fn = @(x) [ -cos(x(1, :));
                0; 
                sin(x(1, :))];

%% PHASE 2 SYMBOLIC FUNCTION GENERATION
fprintf('=== GENERATING PHASE 2 SYMBOLIC FUNCTIONS ===\n');
phase = 2;
syms k real
G_diag_ph2 = blkdiag(diag( k *ones(NB, 1) ), diag( ones( NB, 1 ) ) );

% Generate the symbolic ph2 lagrangian terms with barriers
[rhs_aghf_ph2, dL_dx_name_ph2, dL_dxd_name_ph2, L_ph2, b_ph2, g_max_ph2_fn, ...
    db_dx_fn, fn_u_c_ph2, fn_u_c_effort_ph2, fn_L_dynamics_ph2, fn_aug_constraints_ph2] = ...
    sym_lagr_ph1(NB, ...
    folder_sym, mass_fn, cor_fn, gravity_fn, fk_fn,...
        obstacles, g_ph2, act_fn_ph2, barr_fn_ph2, "ph2", G_diag_ph2, u_cmin, u_cmax);

%% Compute Chebyshev stuff
chebnodes = (cos( pi * (0:p) / p))'; %% note this is how our state vector is organized so the time 1 is the first point and time -1 is the last point
D = chebdiff(chebnodes, p); %% this is used to compute the first derivative
D2 = D^2; %% use this to compute the second derivative

% Generate initial guess which is a line
init_x1 = linspace(xf(1), x0(1), numel(chebnodes) ).';
init_x2 = linspace(xf(2), x0(2), numel(chebnodes)).';
init_ps = [init_x1, init_x2];

init_dps = D * init_ps; % derivative of the initial guess
init_aps = [ init_ps(2:end-1, :) init_dps(2:end-1, :) ]; 
init_aps = init_aps(:);

%% helper functions for plotting and evaluating actional functional in
%  chebyshev basis
syms r % time
syms c [p, 1] %
dt = 1e-2;
t = (-1 : dt : 1)';
% these are all the integrals, note we are including the integration
% constant as well to make the mat function easy to use
q = matlabFunction(chebyshevT([0 : p], r));
q_mat = apply_func_to_vector(q, t);

%% Function handles for Phase 2
rhs_fun_ph2 = str2func(rhs_aghf_ph2);
L_fun_ph2 = str2func(L_ph2);
g_max_lam_ph2 = str2func(g_max_ph2_fn);
u_c_recovery_handle_ph2 = str2func(fn_u_c_ph2);
u_c_effort_handle_ph2 = str2func(fn_u_c_effort_ph2);
L_dynamics_fun_ph2 = str2func(fn_L_dynamics_ph2);
barrier_constraints_fun_ph2 = str2func(fn_aug_constraints_ph2);

%% setup output and integration properties for Phase 2
if(use_out_fcn)
    options = odeset('AbsTol', abs_tol, 'RelTol', rel_tol, 'OutputFcn', ...
        @(s,aps,flag) outputaghf(s, aps, flag, q, D, D2, k_ph2, x0, xf, p, NB, ...
                                 chebnodes, k_cons_ph2, c_cons_ph2, ...
                                 rhs_fun_ph2, L_fun_ph2, scaling_ph2, ...
                                 g_max_lam_ph2) );
else
    options = odeset('AbsTol', abs_tol, 'RelTol', rel_tol );
end

%% Do the actual integration - PHASE 2
fprintf('=== STARTING PHASE 2 OPTIMIZATION ===\n');
tic;
[ tau, sol ] = ode15s(@(s, aps) aghf(s, aps, D, D2, k_ph2, k_cons_ph2, ...
    c_cons_ph2, x0, xf, p, NB, rhs_fun_ph2, scaling_ph2), ...
    s_span_ph2, init_aps, options );
t_solve_ph2 = toc;
fprintf('Phase 2 solve time: %.4f seconds\n', t_solve_ph2);

%% Analyze Phase 2 solution
if use_out_fcn && exist('action_s_list', 'var')
    fprintf('Phase 2 - Final action value: %.4e\n', action_Act_list(end));
    
    figure('Name', 'Phase 2 - Barrier Method Convergence');
    
    semilogx(action_s_list, action_Act_list, 'g-o', 'LineWidth', 2);
    xlabel('Integration Parameter s');
    ylabel('Action Functional');
    title('Phase 2 - Action Evolution (Barrier Method)');
    grid on;
end

%% Compute the FK of the initial guess
fk_ini = get_fk_traj(p+1, init_ps.', fk_fn);
make_fk_plot(fk_ini, obstacles, "Phase 2 - Initial guess (Barrier Method)");

%% Compute the FK of Phase 2 solution
aps_ph2 = sol(end,:)';
aps_helper_ph2 = reshape( aps_ph2, p-1, NB * 2 );
x_ph2 = [ xf'; aps_helper_ph2; x0' ];

fk_end_ph2 = get_fk_traj(p+1, x_ph2.', fk_fn);
make_fk_plot(fk_end_ph2, obstacles, "Phase 2 - Final solution (Barrier Method)");

%% Dense end effector trajectory for Phase 2
dt_dense = 1e-2;  % Dense time vector for smooth visualization
t_dense = (-1 : dt_dense : 1)';
q_dense = matlabFunction(chebyshevT([0 : p], r));
q_mat_dense = apply_func_to_vector(q_dense, t_dense);  % [length(t) × (p+1)]

% Interpolate joint angles densely
q1_dense_ph2 = q_mat_dense * chebinterp(x_ph2(:,1));  % [length(t)×1] - Joint 1 angles
q2_dense_ph2 = q_mat_dense * chebinterp(x_ph2(:,2));  % [length(t)×1] - Joint 2 angles

q_dense_mat_ph2 = [q1_dense_ph2'; q2_dense_ph2']; 
% Compute dense forward kinematics
n_dense = length(t_dense);
fk_end_dense_ph2 = get_fk_traj(n_dense, q_dense_mat_ph2, fk_fn);
make_fk_plot(fk_end_dense_ph2, obstacles, "Phase 2 - Dense Solution (Barrier Method)");

%% Phase 2 trajectory plots
figure('Name', 'Phase 2 - State Trajectories (Barrier Method)'); 
subplot(2,2,1); 
q1_t_ph2 = q_mat * chebinterp(x_ph2(:,1)); 
plot( t, q1_t_ph2, 'b-', 'LineWidth', 2 ); 
title('Phase 2 - q_1(t)');
xlabel('Time');
ylabel('q_1 (rad)');
grid on;

subplot(2,2,2); 
q2_t_ph2 = q_mat * chebinterp(x_ph2(:,2));
plot( t, q2_t_ph2, 'r-', 'LineWidth', 2);
title('Phase 2 - q_2(t)');
xlabel('Time');
ylabel('q_2 (rad)');
for ii = 1 : length(chebnodes)
    chebnode = chebnodes(ii);
    xline(chebnode, 'r--', 'Alpha', 0.3);
end
grid on;

subplot(2,2,3);
q1d_t_ph2 = q_mat * chebinterp(x_ph2(:,3));
plot( t, q1d_t_ph2, 'b--', 'LineWidth', 2 ); 
title('Phase 2 - dq_1/dt');
xlabel('Time');
ylabel('dq_1 (rad/s)');
for ii = 1 : length(chebnodes)
    chebnode = chebnodes(ii);
    xline(chebnode, 'r--', 'Alpha', 0.3);
end
grid on;

subplot(2,2,4);
q2d_t_ph2 = q_mat * chebinterp(x_ph2(:,4));
plot( t, q2d_t_ph2, 'r--', 'LineWidth', 2 );
title('Phase 2 - dq_2/dt');
xlabel('Time');
ylabel('dq_2 (rad/s)');
for ii = 1 : length(chebnodes)
    chebnode = chebnodes(ii);
    xline(chebnode, 'r--', 'Alpha', 0.3);
end
grid on;

%% Phase 2 Control Analysis
dx_ph2 = D*x_ph2;
ddx_ph2 = D2*x_ph2;

u_c_traj_ph2 = zeros(p+1, NB);
u_c_effort_traj_ph2 = zeros(p+1, 1);

for i = 1:p+1
    u_c_traj_ph2(i, :) = u_c_recovery_handle_ph2(x_ph2(i,:)', dx_ph2(i,:)', ddx_ph2(i,:)', scaling_ph2)';
    u_c_effort_traj_ph2(i) = u_c_effort_handle_ph2(x_ph2(i,:)', dx_ph2(i,:)', ddx_ph2(i,:)', scaling_ph2);
end

figure('Name', 'Phase 2 - Control Analysis (Barrier Method)');
subplot(2,1,1);
plot(chebnodes, u_c_traj_ph2, 'LineWidth', 2);
hold on;
yline(u_cmin(1), '--r', 'Lower Limit', 'LineWidth', 1.5);
yline(u_cmax(1), '--r', 'Upper Limit', 'LineWidth', 1.5);
title('Phase 2 - Control Inputs (Barrier Method)');
xlabel('Time (Chebyshev nodes)');
ylabel('Control torques [Nm]');
legend('Joint 1', 'Joint 2', 'Limits');
grid on;

subplot(2,1,2);
plot(chebnodes, u_c_effort_traj_ph2, 'g-', 'LineWidth', 2);
title('Phase 2 - Control Effort ||u_c||^2 (Barrier Method)');
xlabel('Time (Chebyshev nodes)');
ylabel('Control effort [Nm^2]');
grid on;

fprintf('Phase 2 - Peak control effort: %.4f Nm²\n', max(u_c_effort_traj_ph2));

%% Constraint Analysis for Barrier Method
fprintf('\n=== BARRIER METHOD CONSTRAINT ANALYSIS ===\n');
fprintf('Phase 2 Final Constraints:\n');
max_obs_violation_ph2 = -inf;
max_ctrl_violation_ph2 = -inf;

for i = 1:p+1
    u_c_i = u_c_recovery_handle_ph2(x_ph2(i,:)', dx_ph2(i,:)', ddx_ph2(i,:)', scaling_ph2);
    
    % Obstacle constraint
    fk_val = fk_fn(x_ph2(i,1:NB)');
    obs_pos = obstacles(1,1:3)';
    obs_rad = obstacles(1,4);
    g_obs = g_ph2(obs_pos, fk_val, obs_rad);
    max_obs_violation_ph2 = max(max_obs_violation_ph2, g_obs);
    
    % Control constraints
    g_ctrl = [u_cmin(1) - u_c_i(1); u_c_i(1) - u_cmax(1); 
              u_cmin(2) - u_c_i(2); u_c_i(2) - u_cmax(2)];
    max_ctrl_violation_ph2 = max(max_ctrl_violation_ph2, max(g_ctrl));
    
    if any([g_obs; g_ctrl] > 1e-3)
        fprintf('Node %d: g_obs=%.3f, g_ctrl=[%.3f,%.3f,%.3f,%.3f], u_c=[%.2f,%.2f]\n', ...
            i, g_obs, g_ctrl, u_c_i);
    end
end

%% Forward Simulation (using Phase 2 solution)
fprintf('\n=== FORWARD SIMULATION (Barrier Method) ===\n');
mass_func = str2func(string(mass_fn));
cor_func = str2func(string(cor_fn));
gravity_func = str2func(string(gravity_fn));

% Dense interpolation for forward simulation
x_dense_ph2 = zeros(length(t_dense), 4);
x_dense_ph2(:,1) = q_mat_dense * chebinterp(x_ph2(:,1));
x_dense_ph2(:,2) = q_mat_dense * chebinterp(x_ph2(:,2)); 
x_dense_ph2(:,3) = q_mat_dense * chebinterp(x_ph2(:,3));
x_dense_ph2(:,4) = q_mat_dense * chebinterp(x_ph2(:,4));

dx_dense_ph2 = zeros(length(t_dense), 4);
dx_dense_ph2(:,1) = q_mat_dense * chebinterp(dx_ph2(:,1));
dx_dense_ph2(:,2) = q_mat_dense * chebinterp(dx_ph2(:,2));
dx_dense_ph2(:,3) = q_mat_dense * chebinterp(dx_ph2(:,3));
dx_dense_ph2(:,4) = q_mat_dense * chebinterp(dx_ph2(:,4));

ddx_dense_ph2 = zeros(length(t_dense), 4);
ddx_dense_ph2(:,1) = q_mat_dense * chebinterp(ddx_ph2(:,1));
ddx_dense_ph2(:,2) = q_mat_dense * chebinterp(ddx_ph2(:,2));
ddx_dense_ph2(:,3) = q_mat_dense * chebinterp(ddx_ph2(:,3));
ddx_dense_ph2(:,4) = q_mat_dense * chebinterp(ddx_ph2(:,4));

% Compute dense controls
u_c_dense_ph2 = zeros(length(t_dense), NB);
for i = 1:length(t_dense)
    u_c_dense_ph2(i, :) = u_c_recovery_handle_ph2(x_dense_ph2(i,:)', dx_dense_ph2(i,:)', ddx_dense_ph2(i,:)', scaling_ph2)';
end

% Forward simulation
t_start = 0;
t_end = 2;
time_u = linspace(t_start, t_end, size(u_c_dense_ph2, 1));
kp = [10,10];
kd = [10, 10];

ode_func = @(t, x) double_pendulum_ode(t, x, u_c_dense_ph2, time_u, mass_func, cor_func, gravity_func, kp, kd, x_dense_ph2);
[t_out, x_out] = ode45(ode_func, [t_start t_end], x0);
t_out = t_out - 1;

% Plot forward simulation results
figure('Name', 'Forward Simulation vs Collocation (Barrier Method)');
subplot(2,2,1);
plot(t_dense, x_dense_ph2(:,1), 'k-', 'LineWidth', 1.2);
hold on;
plot(t_out, x_out(:,1), 'b--', 'LineWidth', 1.5);
title('q_1(t) - Simulation vs Collocation');
xlabel('Time (s)');
ylabel('q_1 (rad)');
legend('Collocated', 'Simulated');
grid on;

subplot(2,2,2);
plot(t_dense, x_dense_ph2(:,2), 'k-', 'LineWidth', 1.2);
hold on;
plot(t_out, x_out(:,2), 'r--', 'LineWidth', 1.5);
title('q_2(t) - Simulation vs Collocation');
xlabel('Time (s)');
ylabel('q_2 (rad)');
legend('Collocated', 'Simulated');
grid on;

subplot(2,2,3);
plot(t_dense, x_dense_ph2(:,3), 'k-', 'LineWidth', 1.2);
hold on;
plot(t_out, x_out(:,3), 'b--', 'LineWidth', 1.5);
title('dq_1/dt - Simulation vs Collocation');
xlabel('Time (s)');
ylabel('dq_1 (rad/s)');
legend('Collocated', 'Simulated');
grid on;

subplot(2,2,4);
plot(t_dense, x_dense_ph2(:,4), 'k-', 'LineWidth', 1.2);
hold on;
plot(t_out, x_out(:,4), 'r--', 'LineWidth', 1.5);
title('dq_2/dt - Simulation vs Collocation');
xlabel('Time (s)');
ylabel('dq_2 (rad/s)');
legend('Collocated', 'Simulated');
grid on;

%% Dense Control Trajectory Plot
figure('Name', 'Dense Control Trajectories - Phase 2 (Barrier Method)');
subplot(2,1,1);
plot(t_dense, u_c_dense_ph2(:,1), 'b-', 'LineWidth', 2);
hold on;
plot(t_dense, u_c_dense_ph2(:,2), 'r-', 'LineWidth', 2);
plot(chebnodes, u_c_traj_ph2(:,1), 'bo', 'MarkerSize', 6);
plot(chebnodes, u_c_traj_ph2(:,2), 'ro', 'MarkerSize', 6);
yline(u_cmin(1), '--k', 'Lower Limit', 'LineWidth', 1);
yline(u_cmax(1), '--k', 'Upper Limit', 'LineWidth', 1);
title('Dense Control Trajectories - Phase 2 (Barrier Method)');
xlabel('Time');
ylabel('Control Torques [Nm]');
legend('Joint 1 (dense)', 'Joint 2 (dense)', 'Joint 1 (nodes)', 'Joint 2 (nodes)', 'Limits');
grid on;

subplot(2,1,2);
u_c_effort_dense_ph2 = sum(u_c_dense_ph2.^2, 2);
plot(t_dense, u_c_effort_dense_ph2, 'g-', 'LineWidth', 2);
hold on;
plot(chebnodes, u_c_effort_traj_ph2, 'go', 'MarkerSize', 6);
title('Dense Control Effort - Phase 2 (Barrier Method)');
xlabel('Time');
ylabel('Control Effort ||u_c||² [Nm²]');
legend('Dense', 'Sparse nodes');
grid on;

%% Performance Summary
fprintf('\n=== BARRIER METHOD PERFORMANCE SUMMARY ===\n');
fprintf('Phase 2 solve time: %.4f seconds\n', t_solve_ph2);
fprintf('Phase 2 peak control effort: %.4f Nm²\n', max(u_c_effort_traj_ph2));

% Compute trajectory smoothness metrics
q1_smoothness_ph2 = std(diff(q1_t_ph2));
q2_smoothness_ph2 = std(diff(q2_t_ph2));

fprintf('Trajectory smoothness (std of velocity):\n');
fprintf('  Phase 2: q1=%.4f, q2=%.4f\n', q1_smoothness_ph2, q2_smoothness_ph2);

fprintf('Maximum constraint violations:\n');
fprintf('  Phase 2: obs=%.4f, ctrl=%.4f\n', max_obs_violation_ph2, max_ctrl_violation_ph2);

%% Store the parameters
fp_data = "../ps_aghf/tests/matlab_files/data_double_pendulum_barrier_phase2_only.mat";

% Store Phase 2 data only
init_ps_values = init_aps(:);
x_final = x_ph2;
q1_t_final = q1_t_ph2;
q2_t_final = q2_t_ph2;
q1d_t_final = q1d_t_ph2;
q2d_t_final = q2d_t_ph2;

save(fp_data, "NB", "x0", "xf", "s_span_ph2", "k_ph2", "c_cons_ph2", "p", ...
   "chebnodes", "D", "D2", "k_cons_ph2", "obstacles", "u_cmin", "u_cmax", ...
   "aps_ph2", "x_ph2", "x_final", ...
   "q1_t_final", "q2_t_final", "q1d_t_final", "q2d_t_final", ...
   "u_c_traj_ph2", "u_c_effort_traj_ph2", ...
   "dt", "t", "abs_tol", "rel_tol", "init_ps_values", ...
   "t_solve_ph2", "max_obs_violation_ph2", "max_ctrl_violation_ph2");

fprintf('Phase 2 only barrier method data saved to: %s\n', fp_data);

%% Helper function for forward simulation
function dxdt = double_pendulum_ode(t, x, u_c_dense, time_u, mass_func, cor_func, gravity_func, kp, kd, x_ref_dense)
   NB = 2;
   q = x(1:NB);
   dq = x(NB+1:2*NB);

   % Interpolate control input
   u_ff = interp1(time_u, u_c_dense, t, 'linear')';

   % Dynamics
   D = mass_func(1,1,q);
   Ce = cor_func(1,1,q,dq);
   G = gravity_func(1,1,q);

   % Interpolate reference trajectory  
   x_ref = interp1(time_u, x_ref_dense, t, 'linear')';
   q_ref = x_ref(1:NB);
   dq_ref = x_ref(NB+1:2*NB);
   
   q_error = -q + q_ref;
   dq_error = -dq + dq_ref;
  
   u_fb = kp * q_error + kd * dq_error;  
   u = u_ff + u_fb;

   % C term
   C_term = Ce * dq + G;

   % Solve for ddq 
   ddq = D \ (u - C_term);

   % Pack dx/dt
   dxdt = [dq; ddq];
end