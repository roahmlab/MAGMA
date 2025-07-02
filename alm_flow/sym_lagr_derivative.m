function [rhs_fn, fn_p1, fn_p2, fn_L, fn_B, fn_g_max, fn_db_dx,fn_u_c,fn_u_c_effort,fn_L_dynamics,fn_aug_constraints] = ...
    sym_lagr_derivative(p,NB, ...
        folder_sym, mass_fn, cor_fn, gravity_fn, fk_fn, obstacles, g_fn, ...
        act_fn, barr_fn, fn_pre,u_cmin_vals,u_cmax_vals)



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
total_constraints = n_obstacles + 2*NB;

u_s = sym('u', [total_constraints , 1], 'real'); % Dual variables at each time point

obstacle_matrix = obstacles;


% First change, we set the component of G that corresponds to u^2 to 0
%G_diag = blkdiag( diag( k *ones(NB, 1) ), diag( zeros( NB, 1 ) ) );
G_diag = blkdiag( diag( k *ones(NB, 1) ), diag( ones( NB, 1 ) ) );

D_s = mass_func(1, 1, x_s(1 : NB));
Ce_s = cor_func(1, 1, x_s(1 : NB), x_s(NB + 1 : 2 * NB));
g_s = gravity_func(1, 1, x_s(1 : NB));
C_s = Ce_s * x_s(NB + 1 : 2 * NB) + g_s;

Fd = scaling .* simplify([x_s((NB+1):end); D_s\(-C_s)]);
F_bar_inv = blkdiag(eye(NB), (1/scaling) .* D_s);
G = F_bar_inv' * G_diag * F_bar_inv;

L = (xd_s - Fd) .' * G * ( xd_s - Fd);

%% Control Recovery**************
control_extract = [zeros(NB,NB),eye(NB)]; % based on [0_{N×N}  I_{N×N}]
u_c = control_extract*F_bar_inv*(xd_s - Fd);
u_c_cost = u_c.'*u_c;
%%
% Now we compute the lagrangian portion that corresponds to the 
% barrier/penalty on being
% inside an obstacles.
q_s = x_s(1 : NB, 1);

% Note: we will extend this to handle multiple fks, i.e, different frames
fk_val = fk_fn( q_s );
barr_val = 0;


% Smooth approximation of max(0, g_val)
smooth_relu_fn = @(g_val, c_cons) g_val .* act_fn(g_val, c_cons);

aug_lagr_val = 0;
constraint_idx = 1;
g_vec = sym( zeros( total_constraints, 1 ) );
g_dot_vec = sym(zeros(total_constraints, 1));
%% Obstacle Avoidance
for ii=1:n_obstacles
    obs_pos=obstacle_matrix(ii,1:3).';
    obs_rad = obstacle_matrix(ii,4);
    g_val=g_fn(obs_pos,fk_val,obs_rad);

    smooth_violation = smooth_relu_fn(g_val,c_cons);

    % Augmented Lagrangian terms
    
    curr_aug_lagr_val = u_s(ii) * smooth_violation + k_cons * smooth_violation^2;
    %curr_aug_lagr_val = 0;
    aug_lagr_val = aug_lagr_val + curr_aug_lagr_val;
    %g_vec(ii) = smooth_violation;
    g_vec(ii) = g_val;
    
    
    
    
    g_dot_val = jacobian(g_val, x_s) * xd_s;
    
    g_dot_vec(ii) = g_dot_val;
    constraint_idx = constraint_idx + 1;
end
%% Joint Torque Constraints
for joint = 1:NB
    u_c_dot_joint = jacobian(u_c(joint), x_s) * xd_s + jacobian(u_c(joint), xd_s) * xdd_s;

    %Lower Bound
    g1_val = u_cmin_vals(joint) - u_c(joint);
    smooth_violation1 = smooth_relu_fn(g1_val, c_cons);
    %smooth_violation1 = max(0,g1_val);
    curr_aug_lagr_val1 = u_s(constraint_idx) * smooth_violation1 + k_cons * smooth_violation1^2;
    aug_lagr_val = aug_lagr_val + curr_aug_lagr_val1;
    %g_vec(constraint_idx) = smooth_violation1;
    g_vec(constraint_idx) = g1_val;
    g_dot_vec(constraint_idx) = -u_c_dot_joint;
    constraint_idx = constraint_idx + 1;
    
    %Upper Bound
    g2_val = u_c(joint) - u_cmax_vals(joint);
    smooth_violation2 = smooth_relu_fn(g2_val, c_cons);
    %smooth_violation2 = max(0,g2_val);
    curr_aug_lagr_val2 = u_s(constraint_idx) * smooth_violation2 + k_cons * smooth_violation2^2;
    aug_lagr_val = aug_lagr_val + curr_aug_lagr_val2;
    %g_vec(constraint_idx) = smooth_violation2; 
    g_vec(constraint_idx) = g2_val;
     g_dot_vec(constraint_idx) = u_c_dot_joint;
    constraint_idx = constraint_idx + 1;

end

%% Partial Computation
%g_max=max(g_vec);
g_max = g_vec;

L_prime=L + aug_lagr_val;
lambda=1;
% Compute the partials for phase 1 ()
pLprime_px = jacobian(L_prime, x_s).';
% Ginv_pL_px = G_inv * pL_px;
pLprime_pxd = jacobian(L_prime, xd_s).';
%Multiplier update
pLprime_pu =(1/lambda)*jacobian(L_prime,u_s).'+0.05 * g_dot_vec;
%pLprime_pu =(1/lambda)*jacobian(L_prime,u_s).';
% %% oh yea this is big brain time
% g_dot_s = jacobian(g_vec, x_s) * dx_ds + jacobian(g_vec, xd_s) * d(xd_s)/ds;
% pLprime_pu = (1/lambda) * jacobian(L_prime, u_s).' + 0.1 * g_dot_s;

% Compute the RHS of the AGHF
% x_s = sym('x', [2*NB, 1], 'real');
% xd_s = sym('x_d', [2*NB, 1], 'real');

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

% replace the vars in pLprime_pxd since we will be traking d/dt of it
pLprime_pxd_f = subs(pLprime_pxd, [x_s; xd_s], [X_t; Xd_t]);
% derivative with respect to time
%dt_pLprime_pxd_f = simplify(diff(pLprime_pxd_f, t));
dt_pLprime_pxd_f = (diff(pLprime_pxd_f, t));
% replace back with the symbols that correspond to the derivatives
dt_pLprime_pxd = subs(dt_pLprime_pxd_f, diff_vars, new_vars);



%% Compute the RHS
rhs_aghf = dt_pLprime_pxd - pLprime_px;
rhs_combined = [rhs_aghf; pLprime_pu];
%rhs_combined=[rhs_aghf;zeros()];
% store the phase one derivatives.
% rhs_fn = fn_pre + "_" + "aghf_rhs_ph1_" + string(NB) + "link_arm_cm";
% fp_rhs = string(folder_sym) + "/" + rhs_fn;
% matlabFunction(rhs_aghf, 'File', fp_rhs, 'Vars', ...
%     {x_s, xd_s, xdd_s,u_s, k, scaling, k_cons, c_cons} );
%% Inidividual aug lagr terms

fn_aug_obs = fn_pre + "_" + "aug_obs_terms_ph1_" + string(NB) + "link_arm_cm";
fp_aug_obs = string(folder_sym) + "/" + fn_aug_obs;
%% NEW: Split Lagrangian Funcs
fn_L_dynamics = fn_pre + "_" + "L_dynamics_ph1_" + string(NB) + "link_arm_cm";
fp_L_dynamics = string(folder_sym) + "/" + fn_L_dynamics;
matlabFunction(L, 'File', fp_L_dynamics, 'Vars', {x_s, xd_s, k, scaling});

fn_aug_constraints = fn_pre + "_" + "aug_constraints_ph1_" + string(NB) + "link_arm_cm";
fp_aug_constraints = string(folder_sym) + "/" + fn_aug_constraints;
matlabFunction(aug_lagr_val, 'File', fp_aug_constraints, 'Vars', ...
    {x_s, xd_s, u_s, k_cons, c_cons,scaling});


%% Not new
fn_u_c = fn_pre + "_" + "control_recovery_" + string(NB) + "link_arm_cm";
fp_u_c = string(folder_sym) + "/" + fn_u_c;
matlabFunction(u_c, 'File', fp_u_c, 'Vars', {x_s, xd_s,xdd_s,scaling});

% Control effort function  
fn_u_c_effort = fn_pre + "_" + "control_effort_" + string(NB) + "link_arm_cm";
fp_u_c_effort = string(folder_sym) + "/" + fn_u_c_effort;
matlabFunction(u_c_cost, 'File', fp_u_c_effort, 'Vars', {x_s, xd_s,xdd_s,scaling});

rhs_fn = fn_pre + "_" + "aghf_rhs_ph1_" + string(NB) + "link_arm_cm";
fp_rhs = string(folder_sym) + "/" + rhs_fn;
matlabFunction(rhs_combined, 'File', fp_rhs, 'Vars', ...
    {x_s, xd_s, xdd_s, u_s, k, scaling, k_cons, c_cons});

fn_p1 = fn_pre + "_" + "dL_dx_ph1_" + string(NB) + "link_arm_cm";
fp_1 = string(folder_sym) + "/" + fn_p1;
matlabFunction(pLprime_px, 'File', fp_1, 'Vars', ...
    {x_s, xd_s,u_s, k, scaling, k_cons, c_cons});

fn_p2 = fn_pre + "_" + "dL_dxd_ph1_" + string(NB) + "link_arm_cm";
fp_2 = string(folder_sym) + "/" + fn_p2;
matlabFunction(pLprime_pxd, 'File', fp_2, 'Vars', ...
    {x_s, xd_s,u_s, k, scaling, k_cons, c_cons});

fn_L = fn_pre + "_" + "L_prime_ph1_" + string(NB) + "link_arm_cm";
fp_L = string(folder_sym) + "/" + fn_L;
matlabFunction(L_prime, 'File', fp_L, 'Vars', ...
    {x_s, xd_s,u_s, k, scaling, k_cons, c_cons});

fn_B = fn_pre + "_" + "b_val_ph1_" + string(NB) + "link_arm_cm";
fp_B = string(folder_sym) + "/" + fn_B;
% matlabFunction(barr_val, 'File', fp_B, 'Vars', ...
%     {x_s, xd_s,u_s, k, scaling, k_cons, c_cons});

fn_g_max = fn_pre + "_" + "g_max_ph1_" + string(NB) + "link_arm_cm";
fp_g_max = string(folder_sym) + "/" + fn_g_max;
matlabFunction( g_max, 'File', fp_g_max, 'Vars', ...
    {x_s, xd_s,u_s, k, scaling, k_cons, c_cons});

fn_db_dx = fn_pre + "_" + "db_dx_ph1_" + string(NB) + "link_arm_cm";
fp_db_dx = string(folder_sym) + "/" + fn_db_dx;
% matlabFunction(db_dx, 'File', fp_db_dx, 'Vars', ...
%     {x_s(1:2), c_cons, k_cons});

end