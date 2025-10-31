function [rhs_fn, fn_p1, fn_p2, fn_L, fn_B, fn_g_max, fn_db_dx, fn_u_c, fn_u_c_effort, fn_L_dynamics, fn_aug_constraints, rhs_fn_P, fn_u_ci, fn_u_ci_cost] = ...
    sym_lagr_unicycle(p, NB, ...
        folder_sym, obstacles, g_fn, ...
        act_fn, barr_fn, fn_pre, u_cmin_vals, u_cmax_vals, x_cmin_vals, x_cmax_vals, total_constraints)

% Note: NB should be 3 for unicycle (x, y, theta)
% Removed mass_fn, cor_fn, gravity_fn, fk_fn as they're not needed for unicycle

% Define symbolic state variables
x_s = sym('x', [NB, 1], 'real');      % State: [x, y, θ]
xd_s = sym('x_d', [NB, 1], 'real');   % State derivative: [ẋ, ẏ, θ̇]
xdd_s = sym('x_dd', [NB, 1], 'real'); % Second derivative

% Parameters
syms k real 
syms k_cons_input real
syms k_cons_obs real
syms k_cons_state real
syms scaling real
syms c_cons real

n_obstacles = size(obstacles, 1);
u_s = sym('u', [total_constraints, 1], 'real'); % Dual variables (Lagrange multipliers)

obstacle_matrix = obstacles;

%% Unicycle Dynamics: ẋ = F_a(x) + F(x)u
% where x = [x, y, θ]'
%       F_a = [cos(θ), sin(θ), 0]'
%       F = [0, 0, 1]'
%       u is the angular velocity control

theta = x_s(3);  % Extract θ from state

% Drift dynamics
F_a = [cos(theta); 
       sin(theta); 
       0];

% Control input matrix
F_control = [0; 
             0; 
             1];

% Scaled drift dynamics for AGHF
Fd = scaling .* F_a;

% Control mapping (scaled)
F_bar_inv = (1/scaling) .* F_control;

%% Metric Tensor G
% Define a metric on the state space
% Weight the angular state differently
G_diag = diag([k, k, k]);  % HOW

% For unicycle, use a simple diagonal metric, F_bar is identity
G = G_diag;

%% Lagrangian (cost functional)
L = (xd_s - Fd).' * G * (xd_s - Fd);

%% Control Recovery
% For unicycle: u = (ẋ - F_a) · [0, 0, 1]' 
% This extracts the angular velocity from the state derivative

% Control extraction: u_c should be the valid control (angular velocity)
control_extract = [0, 0, 1];  % Extracts θ̇ component
u_c = control_extract * (xd_s - Fd);  % Scalar control

% Invalid control: should be zero for dynamically feasible trajectories
% These are the x and y components of (ẋ - F_a) which should match [cos(θ), sin(θ)]
invalid_control_extract = [1, 0, 0; 
                          0, 1, 0];
u_ci = invalid_control_extract * (xd_s - Fd);  % [2×1] vector
u_ci_cost = u_ci.' * u_ci; 
u_c_cost = u_c.' * u_c;  % Scalar

%% Forward Kinematics for Obstacle Avoidance
% For unicycle, position is simply [x, y]
q_s = x_s(1:2);  % [x, y] position
fk_val = q_s;    % Position is directly available

% Smooth approximation of max(0, g_val)
smooth_relu_fn = @(g_val, c_cons) g_val .* act_fn(g_val, c_cons);

aug_lagr_val = 0;
constraint_idx = 1;
g_vec = sym(zeros(total_constraints, 1));

%% Dynamic Feasibility Constraint
% Induced metric in control space
Gc_mu = (F_control.' * G * F_control);  % Scalar for single control input

if isempty(u_s)
    L_dyn = 0;
else
    % Penalize deviation from dynamic feasibility
    L_dyn = 2 * 1e2 * (u_s.' * (control_extract * (xd_s - Fd)));
end

% %% Obstacle Avoidance (if obstacles are defined)
% for ii = 1:n_obstacles
%     obs_pos = obstacle_matrix(ii, 1:2).';  % [x_obs, y_obs]
%     obs_rad = obstacle_matrix(ii, 3);      % radius
%     
%     % Constraint: obstacle_radius^2 - ||position - obs_pos||^2 <= 0
%     g_val = g_fn(obs_pos, fk_val, obs_rad);
%     
%     smooth_violation = smooth_relu_fn(g_val, c_cons);
%     
%     curr_aug_lagr_val = u_s(constraint_idx) * smooth_violation + k_cons_obs * smooth_violation^2;
%     aug_lagr_val = aug_lagr_val + curr_aug_lagr_val;
%     g_vec(constraint_idx) = g_val;
%     constraint_idx = constraint_idx + 1;
% end
% 
% %% State Constraints (x, y, θ bounds)
% for state_idx = 1:NB
%     % Lower Bound: x_min - x <= 0
%     g1_val = x_cmin_vals(state_idx) - x_s(state_idx);
%     smooth_violation1 = smooth_relu_fn(g1_val, c_cons);
%     curr_aug_lagr_val1 = u_s(constraint_idx) * smooth_violation1 + k_cons_state * smooth_violation1^2;
%     aug_lagr_val = aug_lagr_val + curr_aug_lagr_val1;
%     g_vec(constraint_idx) = g1_val;
%     constraint_idx = constraint_idx + 1;
%     
%     % Upper Bound: x - x_max <= 0
%     g2_val = x_s(state_idx) - x_cmax_vals(state_idx);
%     smooth_violation2 = smooth_relu_fn(g2_val, c_cons);
%     curr_aug_lagr_val2 = u_s(constraint_idx) * smooth_violation2 + k_cons_state * smooth_violation2^2;
%     aug_lagr_val = aug_lagr_val + curr_aug_lagr_val2;
%     g_vec(constraint_idx) = g2_val;
%     constraint_idx = constraint_idx + 1;
% end
% 
% %% Control Input Constraints (angular velocity bounds)
% % Lower Bound: u_min - u_c <= 0
% g1_val = u_cmin_vals - u_c;
% smooth_violation1 = smooth_relu_fn(g1_val, c_cons);
% curr_aug_lagr_val1 = u_s(constraint_idx) * smooth_violation1 + k_cons_input * smooth_violation1^2;
% aug_lagr_val = aug_lagr_val + curr_aug_lagr_val1;
% g_vec(constraint_idx) = g1_val;
% constraint_idx = constraint_idx + 1;
% 
% % Upper Bound: u_c - u_max <= 0
% g2_val = u_c - u_cmax_vals;
% smooth_violation2 = smooth_relu_fn(g2_val, c_cons);
% curr_aug_lagr_val2 = u_s(constraint_idx) * smooth_violation2 + k_cons_input * smooth_violation2^2;
% aug_lagr_val = aug_lagr_val + curr_aug_lagr_val2;
% g_vec(constraint_idx) = g2_val;
% constraint_idx = constraint_idx + 1;

%% Compute constraint maximum
g_max = g_vec;

%% Total Lagrangian
L_prime = L + L_dyn;

%% Compute Partials
pLprime_px = jacobian(L_prime, x_s).';
pLprime_pxd = jacobian(L_prime, xd_s).';

% Multiplier update
if isempty(u_s)
    pLprime_pu = jacobian(L_prime, u_s).';
else
    pLprime_pu = (inv(Gc_mu) * jacobian(L_prime, u_s).');
end

%% Time derivative computation for AGHF RHS
syms t 'real';
X_t = sym(zeros(NB, 1));
Xd_t = sym(zeros(NB, 1));
Xdd_t = sym(zeros(NB, 1));

% Make the symbols functions of time
for ii = 1:NB
    X_t(ii) = str2sym(['x', num2str(ii), '(t)']);
    Xd_t(ii) = str2sym(['xd', num2str(ii), '(t)']);
    Xdd_t(ii) = str2sym(['xdd', num2str(ii), '(t)']);
end
assumeAlso(X_t, 'real')
assumeAlso(Xd_t, 'real')
assumeAlso(Xdd_t, 'real')

% Differentiation variables
diff_vars = [];
for ii = 1:NB
    diff_vars = [diff_vars; diff(X_t(ii), t)];
end
for ii = 1:NB
    diff_vars = [diff_vars; diff(Xd_t(ii), t)];
end
diff_vars = [diff_vars; X_t; Xd_t; Xdd_t];
new_vars = [xd_s; xdd_s; x_s; xd_s; xdd_s];

disp("Entering the computation of RHS of dx/ds")

% Replace vars in pLprime_pxd for time derivative
pLprime_pxd_f = subs(pLprime_pxd, [x_s; xd_s], [X_t; Xd_t]);
dt_pLprime_pxd_f = diff(pLprime_pxd_f, t);
dt_pLprime_pxd = subs(dt_pLprime_pxd_f, diff_vars, new_vars);

disp("Computation of RHS of dx/ds DONE")

%% Compute the RHS of AGHF
rhs_aghf = inv(G) * (dt_pLprime_pxd - pLprime_px);
rhs_combined = [rhs_aghf; pLprime_pu];

%% File Generation
disp("Entering File Generation")

%% Dynamics Lagrangian
fn_L_dynamics = fn_pre + "_" + "L_dynamics_ph1_unicycle";
fp_L_dynamics = string(folder_sym) + "/" + fn_L_dynamics;
disp("About to produce file fp_L_dynamics")
matlabFunction(L, 'File', fp_L_dynamics, 'Vars', {x_s, xd_s, k, scaling});
disp("Finished producing file: " + fp_L_dynamics)

% %% Augmented Constraints
% fn_aug_constraints = fn_pre + "_" + "aug_constraints_ph1_unicycle";
% fp_aug_constraints = string(folder_sym) + "/" + fn_aug_constraints;
% matlabFunction(aug_lagr_val, 'File', fp_aug_constraints, 'Vars', ...
%     {x_s, xd_s, u_s, k_cons_input, k_cons_state, k_cons_obs, c_cons, scaling});
% disp("Finished producing file: " + fp_aug_constraints)

%% Invalid Control (u_ci)
fn_u_ci = fn_pre + "_" + "u_ci_unicycle";
fp_u_ci = string(folder_sym) + "/" + fn_u_ci;
disp("About to produce file: " + fp_u_ci)
matlabFunction(u_ci, 'File', fp_u_ci, 'Vars', {x_s, xd_s, xdd_s, scaling});
disp("Finished producing file: " + fp_u_ci)

%% Invalid Control Cost (u_ci_cost)
fn_u_ci_cost = fn_pre + "_" + "u_ci_cost_unicycle";
fp_u_ci_cost = string(folder_sym) + "/" + fn_u_ci_cost;
disp("About to produce file: " + fp_u_ci_cost)
matlabFunction(u_ci_cost, 'File', fp_u_ci_cost, 'Vars', {x_s, xd_s, xdd_s, scaling});
disp("Finished producing file: " + fp_u_ci_cost)

%% Control Recovery
fn_u_c = fn_pre + "_" + "control_recovery_unicycle";
fp_u_c = string(folder_sym) + "/" + fn_u_c;
disp("About to produce file: " + fp_u_c)
matlabFunction(u_c, 'File', fp_u_c, 'Vars', {x_s, xd_s, xdd_s, scaling});
disp("Finished producing file: " + fp_u_c)

%% Control Effort
fn_u_c_effort = fn_pre + "_" + "control_effort_unicycle";
fp_u_c_effort = string(folder_sym) + "/" + fn_u_c_effort;
disp("About to produce file: " + fp_u_c_effort)
matlabFunction(u_c_cost, 'File', fp_u_c_effort, 'Vars', {x_s, xd_s, xdd_s, scaling});
disp("Finished producing file: " + fp_u_c_effort)

%% RHS Combined
rhs_fn = fn_pre + "_" + "aghf_rhs_ph1_unicycle";
fp_rhs = string(folder_sym) + "/" + rhs_fn;
disp("About to produce file: " + fp_rhs)
matlabFunction(rhs_combined, 'File', fp_rhs, 'Vars', ...
    {x_s, xd_s, xdd_s, u_s, k, scaling, ...
     k_cons_input, k_cons_state, k_cons_obs, c_cons})
disp("Finished producing file: " + fp_rhs)

%% dL/dx
fn_p1 = fn_pre + "_" + "dL_dx_ph1_unicycle";
fp_1 = string(folder_sym) + "/" + fn_p1;
disp("About to produce file: " + fp_1)
matlabFunction(pLprime_px, 'File', fp_1, 'Vars', ...
    {x_s, xd_s, u_s, k, scaling, k_cons_input, k_cons_state, k_cons_obs, c_cons});
disp("Finished producing file: " + fp_1)

%% dL/dxd
fn_p2 = fn_pre + "_" + "dL_dxd_ph1_unicycle";
fp_2 = string(folder_sym) + "/" + fn_p2;
disp("About to produce file: " + fp_2)
matlabFunction(pLprime_pxd, 'File', fp_2, 'Vars', ...
    {x_s, xd_s, u_s, k, scaling, k_cons_input, k_cons_state, k_cons_obs, c_cons});
disp("Finished producing file: " + fp_2)

%% Total Lagrangian
fn_L = fn_pre + "_" + "L_prime_ph1_unicycle";
fp_L = string(folder_sym) + "/" + fn_L;
disp("About to produce file: " + fp_L)
matlabFunction(L_prime, 'File', fp_L, 'Vars', ...
    {x_s, xd_s, u_s, k, scaling, ...
     k_cons_input, k_cons_state, k_cons_obs, c_cons});
disp("Finished producing file: " + fp_L)

%% Barrier value
fn_B = fn_pre + "_" + "b_val_ph1_unicycle";
fp_B = string(folder_sym) + "/" + fn_B;

%% g_max
fn_g_max = fn_pre + "_" + "g_max_ph1_unicycle";
fp_g_max = string(folder_sym) + "/" + fn_g_max;
disp("About to produce file: " + fp_g_max)
matlabFunction(g_max, 'File', fp_g_max, 'Vars', ...
    {x_s, xd_s, u_s, k, scaling, k_cons_input, k_cons_state, k_cons_obs, c_cons});
disp("Finished producing file: " + fp_g_max)

%% db/dx
fn_db_dx = fn_pre + "_" + "db_dx_ph1_unicycle";
fp_db_dx = string(folder_sym) + "/" + fn_db_dx;

% Set empty output for removed rhs_fn_P
rhs_fn_P = "";
fn_aug_constraints = "";

end