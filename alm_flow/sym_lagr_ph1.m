function [rhs_fn, fn_p1, fn_p2, fn_L, fn_B, fn_g_max, fn_db_dx, fn_u_c, fn_u_c_effort, fn_L_dynamics, fn_aug_constraints] = ...
    sym_lagr_ph1(NB, ...
        folder_sym, mass_fn, cor_fn, gravity_fn, fk_fn, obstacles, g_fn, ...
        act_fn, barr_fn, fn_pre, G_diag, u_cmin_vals, u_cmax_vals)

% phase 1: focus on collision avoidance + control constraints using barrier methods
% fk_fn: lambda, R^N -> R^3
% act_fn: is a lambda : R -> R
% G_diag: user-defined diagonal matrix for metric tensor
% u_cmin_vals, u_cmax_vals: control limits

mass_func = str2func(string(mass_fn));
cor_func = str2func(string(cor_fn));
gravity_func = str2func(string(gravity_fn));

x_s = sym('x', [2*NB, 1], 'real');
xd_s = sym('x_d', [2*NB, 1], 'real');
xdd_s = sym('x_dd', [2*NB, 1], 'real');

syms k real 
syms k_cons real
syms scaling real
syms c_cons real

n_obstacles = size(obstacles, 1);
obstacle_matrix = obstacles;

% Use the passed G_diag instead of hardcoded one
G_diag = G_diag;

D_s = mass_func(1, 1, x_s(1 : NB));
Ce_s = cor_func(1, 1, x_s(1 : NB), x_s(NB + 1 : 2 * NB));
g_s = gravity_func(1, 1, x_s(1 : NB));
C_s = Ce_s * x_s(NB + 1 : 2 * NB) + g_s;

Fd = scaling .* simplify([x_s((NB+1):end); D_s\(-C_s)]);
F_bar_inv = blkdiag(eye(NB), (1/scaling) .* D_s);
G = F_bar_inv' * G_diag * F_bar_inv;

L = (xd_s - Fd) .' * G * ( xd_s - Fd);

%% Control Recovery (added from augmented Lagrangian version)
control_extract = [zeros(NB,NB),eye(NB)]; % based on [0_{N×N}  I_{N×N}]
u_c = control_extract*F_bar_inv*(xd_s - Fd);
u_c_cost = u_c.'*u_c;

% Now we compute the lagrangian portion that corresponds to the 
% barrier/penalty on being inside obstacles and violating control limits
q_s = x_s(1 : NB, 1);

% Note: we will extend this to handle multiple fks, i.e, different frames
fk_val = fk_fn( q_s );
barr_val = 0;
total_constraints = n_obstacles + 2*NB;  % obstacles + control constraints
g_vec = sym( zeros( total_constraints, 1 ) );
constraint_idx = 1;

%% Obstacle Barriers
for ii = 1 : n_obstacles
    obs_pos = obstacle_matrix(ii, 1 : 3).';
    obs_rad = obstacle_matrix(ii, 4);
    g_val = g_fn(obs_pos, fk_val, obs_rad);
    S_val = act_fn(g_val, c_cons);
    curr_barr_val = barr_fn(g_val, S_val, k_cons);
    barr_val = barr_val + curr_barr_val;
    g_vec(constraint_idx) = g_val;
    constraint_idx = constraint_idx + 1;
end
% 
% %% Control Constraint Barriers (added)
% for joint = 1:NB
%     % Lower bound barrier: u_cmin - u_c <= 0, so barrier when u_c approaches u_cmin
%     g1_val = u_cmin_vals(joint) - u_c(joint);  % Violation when positive
%     S1_val = act_fn(g1_val, c_cons);
%     curr_barr_val1 = barr_fn(g1_val, S1_val, k_cons);
%     barr_val = barr_val + curr_barr_val1;
%     g_vec(constraint_idx) = g1_val;
%     constraint_idx = constraint_idx + 1;
%     
%     % Upper bound barrier: u_c - u_cmax <= 0, so barrier when u_c approaches u_cmax  
%     g2_val = u_c(joint) - u_cmax_vals(joint);  % Violation when positive
%     S2_val = act_fn(g2_val, c_cons);
%     curr_barr_val2 = barr_fn(g2_val, S2_val, k_cons);
%     barr_val = barr_val +curr_barr_val2;
%     g_vec(constraint_idx) = g2_val;
%     constraint_idx = constraint_idx + 1;
% end

% Obtain the maximum violation
g_max = g_vec;  % Return vector  do max if want singular value later on  

db_dx = jacobian(barr_val, x_s);

% Sum up the two lagrangians to get the total lagrangian
L_prime = L + k_cons * barr_val;

% Compute the partials for phase 1
pLprime_px = jacobian(L_prime, x_s).';
pLprime_pxd = jacobian(L_prime, xd_s).';

% Compute the RHS of the AGHF
syms t 'real';
X_t = sym(zeros(2 * NB, 1));
Xd_t = sym(zeros(2 * NB, 1));
Xdd_t = sym(zeros(2 * NB, 1));

% Make the symbols functions of time
for ii = 1 : 2 * NB
    X_t(ii) = str2sym(['x', num2str(ii), '(t)']);
    Xd_t(ii) = str2sym(['xd', num2str(ii), '(t)']);
    Xdd_t(ii) = str2sym(['xdd', num2str(ii), '(t)']);
end
assumeAlso(X_t, 'real')
assumeAlso(Xd_t, 'real')
assumeAlso(Xdd_t, 'real')

% diff_vars contains symbolic variables that will be
% produced when we differentiate pL_pxd by time
diff_vars = [];
for ii = 1 : 2 * NB
    diff_vars = [diff_vars; diff(X_t(ii), t)];
end
for ii = 1 : 2 * NB
    diff_vars = [diff_vars; diff(Xd_t(ii), t)];
end
diff_vars = [diff_vars; X_t; Xd_t; Xdd_t];
new_vars = [xd_s; xdd_s; x_s; xd_s; xdd_s];

% replace the vars in pLprime_pxd since we will be taking d/dt of it
pLprime_pxd_f = subs(pLprime_pxd, [x_s; xd_s], [X_t; Xd_t]);
% derivative with respect to time
dt_pLprime_pxd_f = (diff(pLprime_pxd_f, t));
% replace back with the symbols that correspond to the derivatives
dt_pLprime_pxd = subs(dt_pLprime_pxd_f, diff_vars, new_vars);

%% Compute the RHS
if rank(G) == 4
    rhs_aghf = inv(G)*(dt_pLprime_pxd - pLprime_px);
else
    rhs_aghf = (dt_pLprime_pxd - pLprime_px);
end


%% Generate MATLAB Functions

% Main RHS function
rhs_fn = fn_pre + "_" + "aghf_rhs_" + string(NB) + "link_arm_cm";
fp_rhs = string(folder_sym) + "/" + rhs_fn;
matlabFunction(rhs_aghf, 'File', fp_rhs, 'Vars', ...
    {x_s, xd_s, xdd_s, k, scaling, k_cons, c_cons} );

% Partial derivatives
fn_p1 = fn_pre + "_" + "dL_dx_" + string(NB) + "link_arm_cm";
fp_1 = string(folder_sym) + "/" + fn_p1;
matlabFunction(pLprime_px, 'File', fp_1, 'Vars', ...
    {x_s, xd_s, k, scaling, k_cons, c_cons});

fn_p2 = fn_pre + "_" + "dL_dxd_" + string(NB) + "link_arm_cm";
fp_2 = string(folder_sym) + "/" + fn_p2;
matlabFunction(pLprime_pxd, 'File', fp_2, 'Vars', ...
    {x_s, xd_s, k, scaling, k_cons, c_cons});

% Lagrangian
fn_L = fn_pre + "_" + "L_prime_" + string(NB) + "link_arm_cm";
fp_L = string(folder_sym) + "/" + fn_L;
matlabFunction(L_prime, 'File', fp_L, 'Vars', ...
    {x_s, xd_s, k, scaling, k_cons, c_cons});

% Barrier function
fn_B = fn_pre + "_" + "b_val_" + string(NB) + "link_arm_cm";
fp_B = string(folder_sym) + "/" + fn_B;
matlabFunction(barr_val, 'File', fp_B, 'Vars', ...
    {x_s, xd_s, k, scaling, k_cons, c_cons});

% Constraint violations
fn_g_max = fn_pre + "_" + "g_max_" + string(NB) + "link_arm_cm";
fp_g_max = string(folder_sym) + "/" + fn_g_max;
matlabFunction( g_max, 'File', fp_g_max, 'Vars', ...
    {x_s, xd_s, k, scaling, k_cons, c_cons});

fn_db_dx = fn_pre + "_" + "db_dx_" + string(NB) + "link_arm_cm";
fp_db_dx = string(folder_sym) + "/" + fn_db_dx;
matlabFunction(db_dx, 'File', fp_db_dx, 'Vars', ...
    {x_s, xd_s, xdd_s, k, scaling, k_cons, c_cons});

%% Additional Functions (from augmented Lagrangian version)

% Control recovery function
fn_u_c = fn_pre + "_" + "control_recovery_" + string(NB) + "link_arm_cm";
fp_u_c = string(folder_sym) + "/" + fn_u_c;
matlabFunction(u_c, 'File', fp_u_c, 'Vars', {x_s, xd_s, xdd_s, scaling});

% Control effort function  
fn_u_c_effort = fn_pre + "_" + "control_effort_" + string(NB) + "link_arm_cm";
fp_u_c_effort = string(folder_sym) + "/" + fn_u_c_effort;
matlabFunction(u_c_cost, 'File', fp_u_c_effort, 'Vars', {x_s, xd_s, xdd_s, scaling});

% Split Lagrangian functions (dynamics only)
fn_L_dynamics = fn_pre + "_" + "L_dynamics_" + string(NB) + "link_arm_cm";
fp_L_dynamics = string(folder_sym) + "/" + fn_L_dynamics;
matlabFunction(L, 'File', fp_L_dynamics, 'Vars', {x_s, xd_s, k, scaling});

% Constraint terms only (barrier part)
fn_aug_constraints = fn_pre + "_" + "barrier_constraints_" + string(NB) + "link_arm_cm";
fp_aug_constraints = string(folder_sym) + "/" + fn_aug_constraints;
matlabFunction(k_cons * barr_val, 'File', fp_aug_constraints, 'Vars', ...
    {x_s, xd_s, k_cons, c_cons, scaling});

end