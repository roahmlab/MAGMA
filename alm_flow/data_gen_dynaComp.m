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
use_out_fcn = false;
NB = 2;
obstacles = [];

if isempty(obstacles)
    n_obstacles = 0;
else
    n_obstacles = size(obstacles, 1);
end

k_cons_state=0;
k_cons_obs=0;
k_cons_input=0;

c_cons_alm = 1e3;
s_max_alm = 1e2;

scaling_alm = 1.0;

abs_tol = 1e-8;
rel_tol = 1e-8;

x0 = [-pi/2; 0; 0; 0];
xf = [pi/2; 0; 0; 0];
s_span_alm = [0 s_max_alm];
p = 7;
cons_flag = [1, 1, 1];

%% Control limits
u_cmin = [-20,-15]*100;
u_cmax =[20,15]*100;
x_cmin = [-2*pi; -2*pi; -1; -0.5];  
x_cmax = [2*pi; 2*pi; 1.5; 2];

%% Generate the symbolic RHS
mass_fn = "D_" + string(NB) + "link_Ac_cm";
cor_fn = "C_" + string(NB) + "link_Ac_cm";
gravity_fn = "G_" + string(NB) + "link_Ac_cm";

g_alm = @(obs_pos, fk_val, obs_rad) obs_rad^2 - (norm(obs_pos-fk_val))^2;
act_fn_alm = @(g_val, c_cons) 0.5 + 0.5 .* tanh( c_cons * g_val );
barr_fn_alm = @(g_val, S_val, k_cons_state) k_cons .* exp(g_val) * S_val;

fk_fn = @(x) [ -cos(x(1, :));
                0; 
                sin(x(1, :))];

total_constraints = 2;

k_list = [1e2, 1e3, 1e4, 1e5, 1e6];
colors = ['b', 'r', 'g', 'm', 'c'];

%% Initialize storage for all k results
all_k_results = struct();

%% Initialize figures outside the loop
fig_avg_cost = figure('Name', 'Average Invalid Control Cost - All k');
hold on;
fig_max_cost = figure('Name', 'Maximum Invalid Control Cost - All k');
hold on;
fig_combined_joint = figure('Name', 'Combined Invalid Control by Joint - All k');
hold on;
fig_fwd_sim = figure('Name', 'Forward Simulation Error - All k');
hold on;

for k_idx = 1:length(k_list)
    k_alm = k_list(k_idx);
    color = colors(k_idx);
    
    fprintf('\n=== Running optimization with k_alm = %.0e ===\n', k_alm);

    tic;
    [rhs_aghf_alm, dL_dx_name_alm, dL_dxd_name_alm, L_alm, b_alm, g_max_alm_fn, ...
        db_dx_fn, u_c_recovery_fn, u_c_effort_fn, fn_L_dynamics_out, fn_aug_constraints_out, ...
        rhs_aghf_P_alm,fn_u_ci, fn_u_ci_cost] = ...
        sym_lagr_fresh(p, NB, ...
            folder_sym, mass_fn, cor_fn, gravity_fn, fk_fn, ...
            obstacles, g_alm, act_fn_alm, barr_fn_alm, "ph1", ...
            u_cmin, u_cmax, x_cmin, x_cmax, total_constraints);
    disp("Done with RHS Symbolic Generation")
    t_rhs = toc;
    
    %% Compute Chebyshev stuff
    chebnodes = (cos( pi * (0:p) / p))';
    D = chebdiff(chebnodes, p);
    D2 = D^2;

    % Generate initial guess which is a line
    init_x1 = linspace(xf(1), x0(1), numel(chebnodes) ).';
    init_x2 = linspace(xf(2), x0(2), numel(chebnodes)).';
    init_ps = [init_x1, init_x2];

    init_dps = D * init_ps;
    init_aps = [ init_ps(2:end-1, :) init_dps(2:end-1, :) ]; 
    init_aps = init_aps(:);

    n_dual_cheby = (p-1) * total_constraints;
    init_u_cheby = zeros(p-1, total_constraints);
    init_combined = [init_aps(:); init_u_cheby(:)];
    
    %% helper functions for plotting and evaluating
    syms r
    dt = 1e-2;
    t = (-1 : dt : 1)';
    q = matlabFunction(chebyshevT([0 : p], r));
    q_mat = apply_func_to_vector(q, t);
    
    %% Handles
    rhs_fun_alm = str2func(rhs_aghf_alm);
    rhs_fun_P_alm = 0;
    L_fun_alm = str2func(L_alm);
    g_max_lam_alm = str2func(g_max_alm_fn);
    u_c_recovery_handle = str2func(u_c_recovery_fn);
    u_c_effort_handle = str2func(u_c_effort_fn);
    u_ci_handle =  str2func(fn_u_ci);
    u_ci_effort_handle = str2func(fn_u_ci_cost);
    L_dynamics_fun = str2func(fn_L_dynamics_out);
    
    %% setup output and integration properties
    options = odeset('AbsTol', 1e-8, 'RelTol', 1e-8 );

    %% Do the actual integration
    tic;
    [tau, sol] = ode15s(@(s, aps_and_u) aghf_freeOfInterp(s, total_constraints, aps_and_u, ...
        D, D2, k_alm, k_cons_input, k_cons_state, k_cons_obs, c_cons_alm, ...
        x0, xf, p, NB, rhs_fun_alm, rhs_fun_P_alm, scaling_alm, ...
        x_cmin, x_cmax,s_max_alm), ...
        s_span_alm, init_combined, options);
    t_solve = toc;
    fprintf('Solve time for k=%.0e: %.2f seconds\n', k_alm, t_solve);

    %% Extract solution
    full_solution = sol(end,:)';
    n_state = (p-1)*NB*2;
    n_dual = (p-1)*total_constraints;
    aps = full_solution(1:n_state);
    u_final = full_solution(n_state + 1:n_state + n_dual);
    aps_helper = reshape( aps, p-1, NB * 2 );
    x = [ xf'; aps_helper; x0' ];
    dx = D*x;
    ddx = D2*x;
    
    %% Invalid Control Evolution Along Integration
    n_integration_steps = size(sol, 1);
    u_ci_evolution = zeros(n_integration_steps, p+1, NB);
    u_ci_cost_evolution = zeros(n_integration_steps, p+1);

    for step = 1:n_integration_steps
        full_solution_step = sol(step, :)';
        aps_step = full_solution_step(1:n_state);
        aps_helper_step = reshape(aps_step, p-1, NB * 2);
        x_step = [xf'; aps_helper_step; x0'];
        dx_step = D * x_step;
        ddx_step = D2 * x_step;
        
        for i = 1:p+1
            u_ci_step = u_ci_handle(x_step(i,:)', dx_step(i,:)', ddx_step(i,:)', scaling_alm);
            u_ci_evolution(step, i, :) = u_ci_step;
            u_ci_cost_evolution(step, i) = u_ci_effort_handle(x_step(i,:)', dx_step(i,:)', ddx_step(i,:)', scaling_alm);
        end
    end

    % Compute metrics
    avg_u_ci_cost = mean(u_ci_cost_evolution, 2);
    max_u_ci_cost = max(u_ci_cost_evolution, [], 2);
    
    u_ci1_evolution = squeeze(u_ci_evolution(:, :, 1));
    u_ci2_evolution = squeeze(u_ci_evolution(:, :, 2));
    avg_u_ci_combined = mean(abs(u_ci1_evolution) + abs(u_ci2_evolution), 2);
    
    % Plot on shared figures
    % Plot on shared figures
figure(fig_avg_cost);
if total_constraints == 0
    label_str = sprintf('k=%.0e (No ALM)', k_alm);
elseif total_constraints == 2
    label_str = sprintf('k=%.0e (ALM)', k_alm);
else
    label_str = sprintf('k=%.0e', k_alm);
end

loglog(tau, avg_u_ci_cost, [color '-'], 'LineWidth', 2, 'DisplayName', label_str);

figure(fig_max_cost);
loglog(tau, max_u_ci_cost, [color '-'], 'LineWidth', 2, 'DisplayName', label_str);

figure(fig_combined_joint);
loglog(tau, avg_u_ci_combined, [color '-'], 'LineWidth', 2, 'DisplayName', label_str);
    
    %% Control Interpolation
    syms r
    dt = 1e-3;
    t = (-1 : dt : 1)';
    q = matlabFunction(chebyshevT([0 : p], r));
    q_mat = apply_func_to_vector(q, t);

    % Interpolate state components
    x_dense = zeros(length(t), 4);
    x_dense(:,1) = q_mat * chebinterp(x(:,1));
    x_dense(:,2) = q_mat * chebinterp(x(:,2));
    x_dense(:,3) = q_mat * chebinterp(x(:,3));
    x_dense(:,4) = q_mat * chebinterp(x(:,4));

    dx_dense = zeros(length(t), 4);
    dx_dense(:,1) = q_mat * chebinterp(dx(:,1)); 
    dx_dense(:,2) = q_mat * chebinterp(dx(:,2)); 
    dx_dense(:,3) = q_mat * chebinterp(dx(:,3)); 
    dx_dense(:,4) = q_mat * chebinterp(dx(:,4)); 

    ddx_dense = zeros(length(t), 4);
    ddx_dense(:,1) = q_mat * chebinterp(ddx(:,1)); 
    ddx_dense(:,2) = q_mat * chebinterp(ddx(:,2));  
    ddx_dense(:,3) = q_mat * chebinterp(ddx(:,3)); 
    ddx_dense(:,4) = q_mat * chebinterp(ddx(:,4)); 

    % Compute control at dense points
    n_dense = length(t);
    u_c_dense = zeros(n_dense, NB);      
    u_c_effort_dense = zeros(n_dense, 1); 

    for i = 1:n_dense
        x_i = x_dense(i, :)';      
        dx_i = dx_dense(i, :)';   
        ddx_i = ddx_dense(i, :)'; 
        
        u_c_i = u_c_recovery_handle(x_i, dx_i, ddx_i, scaling_alm);
        u_c_effort_i = u_c_effort_handle(x_i, dx_i, ddx_i, scaling_alm);
        
        u_c_dense(i, :) = u_c_i';
        u_c_effort_dense(i) = u_c_effort_i;
    end

    %% Get interpolated trajectories
    q1_t = q_mat * chebinterp(x(:,1)); 
    q2_t = q_mat * chebinterp(x(:,2));
    q1d_t = q_mat * chebinterp(x(:,3));
    q2d_t = q_mat * chebinterp(x(:,4));

    %% Forward Simulate
    % CRITICAL: Clear the persistent variable before forward simulation
    clear double_pendulum_ode
    
    mass_func    = str2func(string(mass_fn));
    cor_func     = str2func(string(cor_fn));
    gravity_func = str2func(string(gravity_fn));
    t_start = 0;
    t_end = 2;
    time_u = linspace(t_start, t_end, size(u_c_dense, 1));
    x_ref_dense = [q1_t, q2_t, q1d_t, q2d_t];
    kp = 0*[10, 10];
    kd = 0*[10, 10];
    ode_func = @(t, x) double_pendulum_ode(t, x, u_c_dense, time_u, mass_func, cor_func, gravity_func, kp, kd, x_ref_dense);
    ode_func(NaN, x0);  % This resets the persistent variable
    [t_out, x_out] = ode45(ode_func, [t_start t_end], x0);
    t_out_shifted = t_out - 1;

    % Get error array from workspace
    if evalin('base', 'exist(''err_scalar_array'', ''var'')')
        err_scalar_array = evalin('base', 'err_scalar_array');
    else
        warning('err_scalar_array not found for k=%.0e', k_alm);
        err_scalar_array = [];
    end
    
    % Store results for this k value
   all_k_results(k_idx).k = k_alm;
all_k_results(k_idx).tau = tau;
all_k_results(k_idx).t_out = t_out_shifted;
all_k_results(k_idx).x_out = x_out;
all_k_results(k_idx).errors = err_scalar_array;
all_k_results(k_idx).avg_u_ci_cost = avg_u_ci_cost;
all_k_results(k_idx).max_u_ci_cost = max_u_ci_cost;
all_k_results(k_idx).avg_u_ci_combined = avg_u_ci_combined;  
all_k_results(k_idx).solve_time = t_solve;
    
    % Plot forward simulation error
    if ~isempty(err_scalar_array)
        figure(fig_fwd_sim);
        plot(err_scalar_array, [color '-'], 'LineWidth', 2, 'DisplayName', sprintf('k=%.0e', k_alm));
    end
    
    fprintf('k=%.0e - Initial avg u_ci_cost: %.6e, Final: %.6e\n', k_alm, avg_u_ci_cost(1), avg_u_ci_cost(end));
    fprintf('k=%.0e - Initial max u_ci_cost: %.6e, Final: %.6e\n', k_alm, max_u_ci_cost(1), max_u_ci_cost(end));
    if ~isempty(err_scalar_array)
        fprintf('k=%.0e - Final tracking error: %.6e\n', k_alm, err_scalar_array(end));
    end
    
    % Clear the workspace error array for next iteration
    evalin('base', 'clear err_scalar_array');
    
end  % End of k_list loop

%% Finalize shared figures
%% Finalize shared figures
figure(fig_avg_cost);
xlabel('τ (pseudo-time)');
ylabel('Average ||u_{ci}||^2');
title('Average Invalid Control Cost vs Integration Progress');
legend('Location', 'best');
grid on;
savefig(fig_avg_cost, 'u_ci_cost_avg_all_k.fig');
saveas(fig_avg_cost, 'u_ci_cost_avg_all_k.png');

figure(fig_max_cost);
xlabel('τ (pseudo-time)');
ylabel('Max ||u_{ci}||^2');
title('Maximum Invalid Control Cost vs Integration Progress');
legend('Location', 'best');
grid on;
savefig(fig_max_cost, 'u_ci_cost_max_all_k.fig');
saveas(fig_max_cost, 'u_ci_cost_max_all_k.png');

figure(fig_combined_joint);
xlabel('τ (pseudo-time)');
ylabel('Average |u_{ci,1}| + |u_{ci,2}|');
title('Combined Invalid Control vs Integration Progress');
legend('Location', 'best');
grid on;
savefig(fig_combined_joint, 'u_ci_combined_all_k.fig');
saveas(fig_combined_joint, 'u_ci_combined_all_k.png');
%% Print summary statistics
fprintf('\n=== SUMMARY STATISTICS ===\n');
for k_idx = 1:length(all_k_results)
    fprintf('k=%.0e: Solve time=%.2fs, Final avg u_ci=%.6e, Final tracking error=%.6e\n', ...
        all_k_results(k_idx).k, ...
        all_k_results(k_idx).solve_time, ...
        all_k_results(k_idx).avg_u_ci_cost(end), ...
        all_k_results(k_idx).errors(end));
end
%% Save results for later comparison
if total_constraints == 0
    save('results_no_alm.mat', 'all_k_results', 'k_list');
elseif total_constraints == 2
    save('results_with_alm.mat', 'all_k_results', 'k_list');
end
function dxdt = double_pendulum_ode(t, x, u_c_dense, time_u, mass_func, cor_func, gravity_func, kp, kd, x_ref_dense)
    persistent err_scalar_array
    
    % Special reset mode: if t is NaN, clear and return
    if isnan(t)
        err_scalar_array = [];
        dxdt = [];
        return;
    end
    
    % Initialize on first call
    if isempty(err_scalar_array)
        err_scalar_array = [];
    end
    
    NB = 2;
    q  = x(1:NB);
    dq = x(NB+1:2*NB);

    % Interpolate control input
    u_ff = interp1(time_u, u_c_dense, t, 'linear')';

    % Dynamics
    D   = mass_func(1,1,q);
    Ce  = cor_func(1,1,q,dq);
    G   = gravity_func(1,1,q);

    % Interpolate reference trajectory  
    x_ref = interp1(time_u, x_ref_dense, t, 'linear')';
    q_ref = x_ref(1:NB);
    dq_ref = x_ref(NB+1:2*NB);
    
    q_error = -q + q_ref;
    dq_error = -dq + dq_ref;
    err_scalar = norm([q_error; dq_error]);

    err_scalar_array = [err_scalar_array; err_scalar];
    assignin('base', 'err_scalar_array', err_scalar_array);
    
    u_fb = kp * q_error + kd * dq_error;  
    u = u_ff + u_fb;
    C_term = Ce * dq + G;
    ddq = D \ (u - C_term);

    dxdt = [dq; ddq];
end