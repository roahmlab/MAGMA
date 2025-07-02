% Phase 1 Phase 2 using pseudospectral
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
use_out_fcn = true;
NB = 2;
%obstacles = [-1.6, 0.574, 0, 0.4];
%obstacles = [-1.9, 0.6, 0, 0.4];
obstacles = [-0.98, 0, 0.14, 0.3];%og
% obstacles = [-1.51, 1.309, 0, 0.3; ...
%            -1.819, -0.83, 0, 0.3;
%            -1.98, 0.28, 0, 0.3];
%obstacles = [-0.98, 0, 0.14, 0.3];%inside constraint at the end
% obstacles = [-0.98, 0, 0.14, 0.3; ...
%              -1, 0, -0.2, 0.3];
% obstacles = [-0.98, 0, 0.14, 0.3; 
%              -1, 0, -0.2, 0.3;
%              -1, 0, 0.45, 0.3];
% obstacles = [-0.98, 0, 0.14, 0.3; 
%              -0.5, 0, -0.2, 0.3;
%              -1, 0, -0.6, 0.3];
% obstacles = [-0.98, 0, 0.14, 0.3;
%     -0.98, 0, 0.14, 0.3];
n_obstacles = size(obstacles, 1);


k_alm = 1e4;%Dynamic Feasibility term, og 1e4, 1e4 might be too stiff for >1 obstacles
%Da Penalty Term aka rho 
%k_cons_alm=ww
k_cons_alm = 1e1; %  og 1e1
%k_cons_alm= 1e1; %Not Monotonic
%k_cons_alm = 0; 
c_cons_alm = 1e3; %og 1e3
s_max_alm = 1e2; %og 1e2
scaling_alm = 1.0;

% k_cons_alm = 1e1;
% s_max_alm = 1e-1;

abs_tol = 1e-4;
rel_tol = 1e-4;

x0 = [-pi/2; 0; 0; 0]; % initial angle and velocity at t = -1
xf = [pi/2; 0; 0; 0];
s_span_alm = [0 s_max_alm];
p = 11; % degree of the polynomial

%% Control limits, 2 for 2 joints
u_cmin = [-30;-30];
u_cmax = [30,30];
% u_cmin = [-40;-40];
% u_cmax = [40;40];
% u_cmin = [-25;-25];
% u_cmax = [25;25];
% u_cmin = [-15;-15];
% u_cmax = [15;15];
%% Generate the symbolic RHS
mass_fn = "D_" + string(NB) + "link_Ac_cm";
cor_fn = "C_" + string(NB) + "link_Ac_cm";
gravity_fn = "G_" + string(NB) + "link_Ac_cm";


g_alm = @(obs_pos, fk_val, obs_rad) obs_rad^2 - (norm(obs_pos-fk_val))^2;
act_fn_alm = @(g_val, c_cons) 0.5 + 0.5 .* tanh( c_cons * g_val );
barr_fn_alm = @(g_val, S_val, k_cons) k_cons .* exp(g_val) * S_val;

fk_fn = @(x) [ -cos(x(1, :));
                0; 
                sin(x(1, :))];
% fk_fn = @(x) [ sin(x(1, :))+sin(x(1,:)+x(2,:));
%                 0; 
%                 -cos(x(1,:))-cos(x(1,:)+x(2,:))];
% Generate the symbolic ph1 lagrangian terms
% [rhs_aghf_alm, dL_dx_name_alm, dL_dxd_name_alm, L_alm, b_alm, g_max_alm_fn, ...
%     db_dx_fn] = ...
%     sym_lagr_alm_MINE(p,NB, ...
%     folder_sym, mass_fn, cor_fn, gravity_fn, fk_fn,...
%         obstacles, g_alm, act_fn_alm, barr_fn_alm, "ph1");
% [rhs_aghf_alm, dL_dx_name_alm, dL_dxd_name_alm, L_alm, b_alm, g_max_alm_fn, ...
%     db_dx_fn,u_c_recovery_fn,u_c_effort_fn] = ...
%     sym_lagr_multi_obs(p,NB, ...
%     folder_sym, mass_fn, cor_fn, gravity_fn, fk_fn,...
%         obstacles, g_alm, act_fn_alm, barr_fn_alm, "ph1");
[rhs_aghf_alm, dL_dx_name_alm, dL_dxd_name_alm, L_alm, b_alm, g_max_alm_fn, ...
    db_dx_fn,u_c_recovery_fn,u_c_effort_fn,fn_L_dynamics_out,fn_aug_constraints_out] = ...
    sym_lagr_multi_obs_with_control_ctr(p,NB, ...
    folder_sym, mass_fn, cor_fn, gravity_fn, fk_fn,...
        obstacles, g_alm, act_fn_alm, barr_fn_alm, "ph1",u_cmin,u_cmax);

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


% In main script, need to initialize dual variables
total_constraints = n_obstacles + 2*NB;
init_u = zeros(p+1, total_constraints);  % All dual variables start at zero
%init_u = 0.1 * load('u_finalmx.mat').u_final_matrix;
init_combined = [init_aps(:); init_u(:)];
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
%% Handles

rhs_fun_alm = str2func(rhs_aghf_alm);
L_fun_alm = str2func(L_alm);
g_max_lam_alm = str2func(g_max_alm_fn);
u_c_recovery_handle = str2func(u_c_recovery_fn);
u_c_effort_handle = str2func(u_c_effort_fn);

L_dynamics_fun = str2func(fn_L_dynamics_out);
aug_constraints_fun = str2func(fn_aug_constraints_out);
%% setup output and integration properties
if(use_out_fcn)
    options = odeset('AbsTol', 1e-6, 'RelTol', 1e-6, 'OutputFcn', ...
        @(s,aps,flag) outputaghfMINE(s, aps, flag, q, D, D2, k_alm, x0, xf, p, NB, ...
                                 chebnodes, k_cons_alm, c_cons_alm, ...
                                 rhs_fun_alm, L_fun_alm, scaling_alm, ...
                                 g_max_lam_alm,u_c_recovery_handle, u_c_effort_handle,total_constraints,u_cmin,u_cmax,L_dynamics_fun,aug_constraints_fun) );
else
    options = odeset('AbsTol', 1e-6, 'RelTol', 1e-6 );
end

%% Do the actual integration
% s, aps, D, D2, k, k_cons, c_cons, x, xf, p, NB, rhs_fun

%profile on
tic;
[ tau, sol ] = ode15s(@(s, aps_and_u) aghfMINE(s,total_constraints, aps_and_u, D, D2, k_alm, k_cons_alm, ...
    c_cons_alm, x0, xf, p, NB, rhs_fun_alm, scaling_alm), ...
    s_span_alm, init_combined, options );
t_solve = toc

%profile viewer

if use_out_fcn
    % Access the persistent data from outputaghfMINE
    % You'll need to make the data accessible - see options below
    
    
    
    % Option B: Or save to base workspace in outputaghfMINE and access here:
    if exist('action_s_list', 'var') && exist('action_Act_list', 'var')
        fprintf('Final value of dynamic feasibility term(RMS): %.4e\n', action_dyn_feas_list(end));
        figure(15);
        semilogx(action_s_list, action_Act_list, 'b-o', 'LineWidth', 2);
        xlabel('Integration Parameter s');
        ylabel('Action Functional');
        title('Action Evolution During AGHF Optimization');
        grid on;
        figure(20);
        semilogx(action_s_list, action_Act_list_dynamics, 'b-o', 'LineWidth', 2);
        xlabel('Integration Parameter s');
        ylabel('Action Functional');
        title('Dynamics Action Functional During AGHF Optimization');
        grid on;

        figure(30);
semilogx(action_s_list, action_max_du_ds_list, 'b-o', 'LineWidth', 2);
xlabel('Integration Parameter s');
ylabel('max(d(\mu)/ds)');
title('Multiplier Gradient During AGHF Optimization');
grid on;
fprintf('Final value of action_max_du_ds_list: %.4e\n', action_max_du_ds_list(end));

figure(31);
semilogx(action_s_list, action_max_ds_list, 'b-o', 'LineWidth', 2);
xlabel('Integration Parameter s');
ylabel('max(dx/ds)');
title('State Gradient During AGHF Optimization');
grid on;
fprintf('Final value of action_max_dx_ds_list:     %.4e\n', action_max_ds_list(end));

figure(32);
semilogx(action_s_list, action_g_list, 'b-o', 'LineWidth', 2);
xlabel('Integration Parameter s');
ylabel('max(g)');
title('Maximum Constraint Violation During AGHF Optimization');
grid on;
fprintf('Final value of max constraint violation:          %.4e\n', action_g_list(end));

        figure(33);

subplot(5,1,1);
semilogx(action_s_list, max_g_obstacle_list, 'b');
yline(0, '--k');
title('Obstacle Constraint');
ylabel('g_{obs}');
grid on;
fprintf('Final value of max_g_obstacle_list:       %.4f\n', max_g_obstacle_list(end));

subplot(5,1,2);
semilogx(action_s_list, max_g_ctrl_j1_lower_list, 'r');
yline(0, '--k');
title('Joint 1 Lower Bound Constraint');
ylabel('g_{j1}^{low}');
grid on;
fprintf('Final value of max_g_ctrl_j1_lower_list:  %.4f\n', max_g_ctrl_j1_lower_list(end));

subplot(5,1,3);
semilogx(action_s_list, max_g_ctrl_j1_upper_list, 'g');
yline(0, '--k');
title('Joint 1 Upper Bound Constraint');
ylabel('g_{j1}^{up}');
grid on;
fprintf('Final value of max_g_ctrl_j1_upper_list:  %.4f\n', max_g_ctrl_j1_upper_list(end));

subplot(5,1,4);
semilogx(action_s_list, max_g_ctrl_j2_lower_list, 'm');
yline(0, '--k');
title('Joint 2 Lower Bound Constraint');
ylabel('g_{j2}^{low}');
grid on;
fprintf('Final value of max_g_ctrl_j2_lower_list:  %.4f\n', max_g_ctrl_j2_lower_list(end));

subplot(5,1,5);
semilogx(action_s_list, max_g_ctrl_j2_upper_list, 'k');
yline(0, '--k');
title('Joint 2 Upper Bound Constraint');
ylabel('g_{j2}^{up}');
xlabel('action\_s');
grid on;
fprintf('Final value of max_g_ctrl_j2_upper_list:  %.4f\n', max_g_ctrl_j2_upper_list(end));

    end
end
%% Compute the FK of the initial guess
% init_ps
fk_ini = get_fk_traj(p+1, init_ps.', fk_fn);
make_fk_plot(fk_ini, obstacles, "Initial guess");


%% Compute the FK of the solution
full_solution = sol(end,:)';
n_state = (p-1)*NB*2;
n_dual = (p+1)*total_constraints;
aps = full_solution(1:n_state); %state coefficients
u_final = full_solution(n_state + 1:n_state + n_dual); %multipliers
% aps is a column vector whose elements are q1, q2, q1dot, q2dot
aps_helper = reshape( aps, p-1, NB * 2 );
% note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and final conditions
x = [ xf'; aps_helper; x0' ];

fk_end = get_fk_traj(p+1, x.', fk_fn);
make_fk_plot(fk_end, obstacles, "End soln");
dx = D*x;
ddx = D2*x;

% %% Dense end effectro
% 
% dt = 1e-2;  % Dense time vector for smooth visualization
% t = (-1 : dt : 1)';
% q = matlabFunction(chebyshevT([0 : p], r));
% q_mat = apply_func_to_vector(q, t);  % [length(t) × (p+1)]
% 
% % Interpolate joint angles densely
% q1_dense = q_mat * chebinterp(x(:,1));  % [length(t)×1] - Joint 1 angles
% q2_dense = q_mat * chebinterp(x(:,2));  % [length(t)×1] - Joint 2 angles
% q3_dense = q_mat * chebinterp(x(:,3));
% q4_dense = q_mat * chebinterp(x(:,4));
% q_dense_mat = [q1_dense'; q2_dense'; q3_dense'; q4_dense']; 
% % Compute dense forward kinematics
% n_dense = length(t);
% fk_end_dense = get_fk_traj(n_dense, q_dense_mat, fk_fn);
% make_fk_plot(fk_end_dense, obstacles, "Dense End Solution");
% %% Enhanced visualization
% figure('Name', 'Dense End-Effector Trajectory');
% hold on;
% 
% % Plot dense smooth trajectory
% plot(fk_end_dense(1, :), fk_end_dense(3, :), 'b-', 'LineWidth', 2);
%% Control plots, do it go down? kinda


u_c_traj = zeros(p+1, NB); % [12×2] - controls at each node
u_c_effort_traj = zeros(p+1, 1); % [12×1] - effort at each node

for i = 1:p+1 %Loop over the Cheby nodes
    u_c_traj(i, :) = u_c_recovery_handle(x(i,:)', dx(i,:)', ddx(i,:)', scaling_alm)'; %torque
%     u_c_middleman(i,:) = u_c_traj'; 
%     u_c_nodes(i, :) = u_c_middleman'; 
    u_c_effort_traj(i) = u_c_effort_handle(x(i,:)', dx(i,:)', ddx(i,:)', scaling_alm); %cost
end

% Plot control effort vs trajectory 
figure;
subplot(2,1,1);
plot(chebnodes, u_c_traj);
title('Optimal Control Inputs Along Trajectory');
xlabel('Time (Chebyshev nodes)');
ylabel('Control torques [Nm]');
legend('Joint 1', 'Joint 2');
grid on;

subplot(2,1,2);
plot(chebnodes, u_c_effort_traj, 'r-', 'LineWidth', 2);
title('Optimal Control Effort ||u_c||^2 Along Trajectory');
xlabel('Time (Chebyshev nodes)');
ylabel('Control effort [Nm^2]');
grid on;

fprintf('Peak control effort: %.4f \n', max(u_c_effort_traj));
%% Control Interpolation for smoove plots
%WRONG!
% syms r
% dt = 1e-3;
% t = (-1 : dt : 1)';
% u_c_nodes = u_c_traj;
% q = matlabFunction(chebyshevT([0 : p], r));  % Chebyshev basis functions
% q_mat = apply_func_to_vector(q, t);  % [length(t) × (p+1)] basis matrix
% 
% 
% u_c1_t = q_mat * chebinterp(u_c_nodes(:,1));  % Joint 1 torque vs time
% u_c2_t = q_mat * chebinterp(u_c_nodes(:,2));  % Joint 2 torque vs time
% figure('Name', 'Smooth Control Trajectories');
% 
% 
% plot(t, u_c1_t, 'b-', 'LineWidth', 2); hold on;
% plot(t, u_c2_t, 'r-', 'LineWidth', 2);
% % Overlay the actual Chebyshev nodes for reference
% plot(chebnodes, u_c_nodes(:,1), 'bo', 'MarkerSize', 8, 'MarkerFaceColor', 'b');
% plot(chebnodes, u_c_nodes(:,2), 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
% xlabel('Time t');
% ylabel('Control Torques [Nm]');
% title('Chebyshev Interpolated Control Trajectories');
% legend('Joint 1 (interpolated)', 'Joint 2 (interpolated)', ...
%        'Joint 1 (nodes)', 'Joint 2 (nodes)', 'Location', 'best');
% grid on;


%% Dense interpolation setup
syms r
dt = 1e-3;  % Dense time vector  
t = (-1 : dt : 1)';
q = matlabFunction(chebyshevT([0 : p], r));
q_mat = apply_func_to_vector(q, t);  % [length(t) × (p+1)]

%Interpolate every X component densely
% State components
x_dense = zeros(length(t), 4);
x_dense(:,1) = q_mat * chebinterp(x(:,1));   % q1
x_dense(:,2) = q_mat * chebinterp(x(:,2));   % q2  
x_dense(:,3) = q_mat * chebinterp(x(:,3));   % q1dot
x_dense(:,4) = q_mat * chebinterp(x(:,4));   

%First derivative components  
dx_dense = zeros(length(t), 4);
dx_dense(:,1) = q_mat * chebinterp(dx(:,1)); 
dx_dense(:,2) = q_mat * chebinterp(dx(:,2)); 
dx_dense(:,3) = q_mat * chebinterp(dx(:,3)); 
dx_dense(:,4) = q_mat * chebinterp(dx(:,4)); 

%Second derivative components
ddx_dense = zeros(length(t), 4);
ddx_dense(:,1) = q_mat * chebinterp(ddx(:,1)); 
ddx_dense(:,2) = q_mat * chebinterp(ddx(:,2));  
ddx_dense(:,3) = q_mat * chebinterp(ddx(:,3)); 
ddx_dense(:,4) = q_mat * chebinterp(ddx(:,4)); 
%Compute control at dense points
n_dense = length(t);
u_c_dense = zeros(n_dense, NB);      
u_c_effort_dense = zeros(n_dense, 1); 

for i = 1:n_dense
    %Extract state vectors at dense time point i
    x_i = x_dense(i, :)';      
    dx_i = dx_dense(i, :)';   
    ddx_i = ddx_dense(i, :)'; 
    
    %Compute control (same signature as your sparse version)
    u_c_i = u_c_recovery_handle(x_i, dx_i, ddx_i, scaling_alm);
    u_c_effort_i = u_c_effort_handle(x_i, dx_i, ddx_i, scaling_alm);
    
    u_c_dense(i, :) = u_c_i';
    u_c_effort_dense(i) = u_c_effort_i;
end

% Plot dense, smooth control trajectories
figure('Name', 'Dense Control Trajectories');

subplot(2,1,1);
plot(t, u_c_dense(:,1), 'b-', 'LineWidth', 2); hold on;
plot(t, u_c_dense(:,2), 'r-', 'LineWidth', 2);
%Spare overla
plot(chebnodes, u_c_traj(:,1), 'bo', 'MarkerSize', 6);
plot(chebnodes, u_c_traj(:,2), 'ro', 'MarkerSize', 6);
xlabel('Time t');
ylabel('Control Torques [Nm]');
title('Dense Control Trajectories');
legend('Joint 1 (dense)', 'Joint 2 (dense)', 'Joint 1 (nodes)', 'Joint 2 (nodes)');
grid on;

subplot(2,1,2);
plot(t, u_c_effort_dense, 'g-', 'LineWidth', 2); hold on;
plot(chebnodes, u_c_effort_traj, 'go', 'MarkerSize', 6);
xlabel('Time t');
ylabel('Control Effort ||u_c||² [Nm²]');
title('Dense Control Effort');
legend('Dense', 'Sparse nodes');
grid on;

%% Get solution of each joint position and velocity


figure(10); 

subplot(2,2,1); 
hold on
q1_t = q_mat * chebinterp(x(:,1)); 
plot(t, q1_t); 
title('q_1(t)');
for ii = 1 : length(chebnodes)
    chebnode = chebnodes(ii);
    xline(chebnode, 'r--');
end% Position variable q1 over time

grid on;

subplot(2,2,2); 
hold on
q2_t = q_mat * chebinterp(x(:,2));
plot(t, q2_t);
title('q_2(t)');  % Position variable q2 over time
for ii = 1 : length(chebnodes)
    chebnode = chebnodes(ii);
    xline(chebnode, 'r--');
end

grid on;

subplot(2,2,3);
hold on
q1d_t = q_mat * chebinterp(x(:,3));
plot(t, q1d_t); 
title('dq_1/dt');  % Time derivative of q1 (velocity)
for ii = 1 : length(chebnodes)
    chebnode = chebnodes(ii);
    xline(chebnode, 'r--');
end

grid on;

subplot(2,2,4);
hold on
q2d_t = q_mat * chebinterp(x(:,4));
plot(t, q2d_t);
title('dq_2/dt');  % Time derivative of q2 (velocity)
for ii = 1 : length(chebnodes)
    chebnode = chebnodes(ii);
    xline(chebnode, 'r--');
end

grid on;

fig_final = figure(10);
% Check if dual variables are reasonable
u_final_matrix = reshape(u_final, p+1, total_constraints);
fprintf('Dual variable stats: Min=%.6f, Max=%.6f, Mean=%.6f\n', ...
    min(u_final), max(u_final), mean(u_final));

% Plot dual variables
figure;
plot(chebnodes, u_final_matrix);
title('Final Dual Variables (Lagrange Multipliers)');
xlabel('Time (Chebyshev nodes)');
ylabel('Dual variable value');
% fprintf('=== CONSTRAINT VALUES ===\n');
% for i = 1:p+1
%     u_c_i = u_c_recovery_handle(x(i,:)', dx(i,:)', ddx(i,:)', scaling_alm);
%     
%     % Control constraint values
%     g1_j1 = u_c_i(1) - u_cmin(1);  % Joint 1 lower bound violation
%     g2_j1 = u_cmax(1) - u_c_i(1);  % Joint 1 upper bound violation  
%     g1_j2 = u_c_i(2) - u_cmin(2);  % Joint 2 lower bound violation
%     g2_j2 = u_cmax(2) - u_c_i(2);  % Joint 2 upper bound violation
%     
%     fprintf('Node %d: u_c=[%.2f, %.2f], g_vals=[%.3f, %.3f, %.3f, %.3f], u_duals=[%.3f, %.3f, %.3f, %.3f]\n', ...
%         i, u_c_i(1), u_c_i(2), g1_j1, g2_j1, g1_j2, g2_j2, ...
%         u_final_matrix(i,2), u_final_matrix(i,3), u_final_matrix(i,4), u_final_matrix(i,5));
% end
%% Forward Simulate( asdajkskdahskdlasldjaskdasdadassdas)
mass_fn = "D_" + string(NB) + "link_Ac_cm";
cor_fn = "C_" + string(NB) + "link_Ac_cm";
gravity_fn = "G_" + string(NB) + "link_Ac_cm";
mass_func    = str2func(string(mass_fn));
cor_func     = str2func(string(cor_fn));
gravity_func = str2func(string(gravity_fn));
t_start = 0;
t_end = 2;  % example end time
time_u = linspace(t_start, t_end, size(u_c_dense, 1));
ode_func = @(t, x) double_pendulum_ode(t, x, u_c_dense, time_u, mass_func, cor_func, gravity_func);

[t_out, x_out] = ode45(ode_func, [t_start t_end], x0);
t_out = t_out -1;
% Extract results
q1 = x_out(:, 1);
q2 = x_out(:, 2);
% q1 = wrapToPi(x_out(:, 1));
% q2 = wrapToPi(x_out(:, 2));
dq1 = x_out(:, 3);
dq2 = x_out(:, 4);
figure;

% Subplot 1: q1(t)
subplot(2,2,1); 
hold on;
q1_t = q_mat * chebinterp(x(:,1)); 
h1 = plot(t, q1_t, 'k-', 'LineWidth', 1.2);       % Collocated
h2 = plot(t_out, q1, 'b--', 'LineWidth', 1.5);    % Simulated
title('q_1(t)');
for ii = 1 : length(chebnodes)
    xline(chebnodes(ii), 'r--');
end
legend([h1, h2], {'Collocated', 'Simulated'});
xlabel('Time (s)');
ylabel('q_1 (rad)');
grid on;

% Subplot 2: q2(t)
subplot(2,2,2); 
hold on;
q2_t = q_mat * chebinterp(x(:,2));
h1 = plot(t, q2_t, 'k-', 'LineWidth', 1.2);
h2 = plot(t_out, q2, 'r--', 'LineWidth', 1.5);
title('q_2(t)');
for ii = 1 : length(chebnodes)
    xline(chebnodes(ii), 'r--');
end
legend([h1, h2], {'Collocated', 'Simulated'});
xlabel('Time (s)');
ylabel('q_2 (rad)');
grid on;

% Subplot 3: dq1/dt
subplot(2,2,3);
hold on;
q1d_t = q_mat * chebinterp(x(:,3));
h1 = plot(t, q1d_t, 'k-', 'LineWidth', 1.2);
h2 = plot(t_out, dq1, 'b--', 'LineWidth', 1.5);
title('dq_1/dt');
for ii = 1 : length(chebnodes)
    xline(chebnodes(ii), 'r--');
end
legend([h1, h2], {'Collocated', 'Simulated'});
xlabel('Time (s)');
ylabel('dq_1 (rad/s)');
grid on;

% Subplot 4: dq2/dt
subplot(2,2,4);
hold on;
q2d_t = q_mat * chebinterp(x(:,4));
h1 = plot(t, q2d_t, 'k-', 'LineWidth', 1.2);
h2 = plot(t_out, dq2, 'r--', 'LineWidth', 1.5);
title('dq_2/dt');
for ii = 1 : length(chebnodes)
    xline(chebnodes(ii), 'r--');
end
legend([h1, h2], {'Collocated', 'Simulated'});
xlabel('Time (s)');
ylabel('dq_2 (rad/s)');
grid on;
%% Store the parameters required to solve the same AGHF problem in python/cpp and
% compare the solutions

fp_data = "../ps_aghf/tests/matlab_files/data_double_pendulum_obs_fullsolve_phase1.mat";
% 
% 
init_ps_values = init_aps(:);
% p is the degree of the polynomial
save(fp_data, "NB", "x0", "xf", "s_span_alm", "k_alm", "c_cons_alm", "p", ...
    "chebnodes", "D", "D2", "k_cons_alm", "obstacles", "aps", "q1_t", "q2_t", "q1d_t", "q2d_t", ...
    "dt", "t", "abs_tol", "rel_tol", "init_ps_values");


function dxdt = double_pendulum_ode(t, x, u_c_dense, time_u, mass_func, cor_func, gravity_func)

    NB = 2;
    q  = x(1:NB);
    %q  = wrapToPi(x(1:NB));
    dq = x(NB+1:2*NB);

    % Interpolate control input
    u = interp1(time_u, u_c_dense, t, 'linear')';  % 2x1

    % Dynamics
    D   = mass_func(1,1,q);
    Ce  = cor_func(1,1,q,dq);
    G   = gravity_func(1,1,q);

    % C term
    C_term = Ce * dq + G;

    % Solve for ddq
    ddq = D \ (u - C_term);

    % Pack dx/dt
    dxdt = [dq;
            ddq];
end