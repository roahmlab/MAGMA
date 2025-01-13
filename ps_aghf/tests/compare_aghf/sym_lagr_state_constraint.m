function [rhs_fn, fn_p1, fn_p2, fn_L, fn_B, fn_g_max, fn_db_dx] = ...
    sym_lagr_state_constraint(NB, ...
        folder_sym, mass_fn, cor_fn, gravity_fn, fk_fn, x_max, upper_g_fn, lower_g_fn, ...
        act_fn, barr_fn, fn_pre)

% phase 1: just focus on collision avoidance
% fk_fn: lambda, R^N -> R^3
% act_fn: is a lambda : R -> R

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

n_states = size(x_max, 1);
% obstacle_matrix = obstacles;

% First change, we set the component of G that corresponds to u^2 to 0
G_diag = blkdiag( diag( k *ones(NB, 1) ), diag( zeros( NB, 1 ) ) );
% G_diag = blkdiag( diag( k *ones(NB, 1) ), diag( ones( NB, 1 ) ) );

D_s = mass_func(1, 1, x_s(1 : NB));
Ce_s = cor_func(1, 1, x_s(1 : NB), x_s(NB + 1 : 2 * NB));
g_s = gravity_func(1, 1, x_s(1 : NB));
C_s = Ce_s * x_s(NB + 1 : 2 * NB) + g_s;

Fd = scaling .* simplify([x_s((NB+1):end); D_s\(-C_s)]);
F_bar_inv = blkdiag(eye(NB), (1/scaling) .* D_s);
G = F_bar_inv' * G_diag * F_bar_inv;

L = (xd_s - Fd) .' * G * ( xd_s - Fd);

% Now we compute the lagrangian portion that corresponds to the 
% barrier/penalty on being
% inside an obstacles.
q_s = x_s(1 : NB, 1);

% Note: we will extend this to handle multiple fks, i.e, different frames
fk_val = fk_fn( q_s );
barr_val = 0;
g_vec = sym( zeros( 2 * n_states, 1 ) );

% first calculate upper g value and barrier
for ii = 1 : n_states
    g_val = upper_g_fn(x_s(ii, 1), x_max(ii, 1));
    S_val = act_fn(g_val, c_cons);
    curr_barr_val = barr_fn(g_val, S_val, k_cons);
    barr_val = barr_val + curr_barr_val;
    g_vec(ii) = g_val;
end

% then calculate lower g value and barrier
for ii = 1 : n_states
    g_val = lower_g_fn(x_s(ii, 1), -x_max(ii, 1));
    S_val = act_fn(g_val, c_cons);
    curr_barr_val = barr_fn(g_val, S_val, k_cons);
    barr_val = barr_val + curr_barr_val;
    g_vec(n_states + ii) = g_val;
end

% Obtain the maximum violation
g_max = max( g_vec );

db_dx = jacobian(barr_val, x_s);

% Sum up the two lagrangians to get the total lagrangian
L_prime = L + barr_val; % here k_cons was computed twice
% L_prime = L;

% Compute the partials for phase 1 ()
pLprime_px = jacobian(L_prime, x_s).';
% Ginv_pL_px = G_inv * pL_px;
pLprime_pxd = jacobian(L_prime, xd_s).';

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
dt_pLprime_pxd_f = simplify(diff(pLprime_pxd_f, t));
% replace back with the symbols that correspond to the derivatives
dt_pLprime_pxd = subs(dt_pLprime_pxd_f, diff_vars, new_vars);

symvar(dt_pLprime_pxd)

symvar(pLprime_px)

%% Compute the RHS
rhs_aghf = dt_pLprime_pxd - pLprime_px;


% store the phase one derivatives.
rhs_fn = fn_pre + "_" + "aghf_rhs_ph1_" + string(NB) + "link_arm_cm";
fp_rhs = string(folder_sym) + "/" + rhs_fn;
matlabFunction(rhs_aghf, 'File', fp_rhs, 'Vars', ...
    {x_s, xd_s, xdd_s, k, scaling, k_cons, c_cons} );

fn_p1 = fn_pre + "_" + "dL_dx_ph1_" + string(NB) + "link_arm_cm";
fp_1 = string(folder_sym) + "/" + fn_p1;
matlabFunction(pLprime_px, 'File', fp_1, 'Vars', ...
    {x_s, xd_s, k, scaling, k_cons, c_cons});

fn_p2 = fn_pre + "_" + "dL_dxd_ph1_" + string(NB) + "link_arm_cm";
fp_2 = string(folder_sym) + "/" + fn_p2;
matlabFunction(pLprime_pxd, 'File', fp_2, 'Vars', ...
    {x_s, xd_s, k, scaling, k_cons, c_cons});

fn_L = fn_pre + "_" + "L_prime_ph1_" + string(NB) + "link_arm_cm";
fp_L = string(folder_sym) + "/" + fn_L;
matlabFunction(L_prime, 'File', fp_L, 'Vars', ...
    {x_s, xd_s, k, scaling, k_cons, c_cons});

fn_B = fn_pre + "_" + "b_val_ph1_" + string(NB) + "link_arm_cm";
fp_B = string(folder_sym) + "/" + fn_B;
matlabFunction(barr_val, 'File', fp_B, 'Vars', ...
    {x_s, scaling, k_cons, c_cons});

fn_g_max = fn_pre + "_" + "g_max_ph1_" + string(NB) + "link_arm_cm";
fp_g_max = string(folder_sym) + "/" + fn_g_max;
matlabFunction( g_max, 'File', fp_g_max, 'Vars', ...
    {x_s, xd_s, k, scaling, k_cons, c_cons});

fn_db_dx = fn_pre + "_" + "db_dx_ph1_" + string(NB) + "link_arm_cm";
fp_db_dx = string(folder_sym) + "/" + fn_db_dx;
matlabFunction(db_dx, 'File', fp_db_dx, 'Vars', ...
    {x_s, c_cons, k_cons});

end