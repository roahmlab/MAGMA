% generate the AGHF dynamics for the double pendulum
% with constraints on all the input
% constraints formulation b(x) = k_cons * (g(u)^2) * S(g(u))
% NOTE: this is mostly a copy of
% /AGHF/symbolic_math_AGHF/symbolic_verify_NM_cons.mlx
% ("NM" in the name is a misnomer, it is actually NMT)

%% This script only verifies input constraints.
close all;
clear all;

%%
addpath('folder_sym/');

addpath('tests/');

%% Parameters of the dynamical system
NB = 2;
Nact = 2;
m_v = 1;
l_v = 1;

%% Symbolic variables
q_s = sym('q_s', [NB, 1], 'real');
qd_s = sym('qd_s', [NB, 1], 'real');
qdd_s = sym('qdd_s', [NB, 1], 'real');
qddd_s = sym('qddd_s', [NB, 1], 'real');

x_s = sym('x', [2*NB, 1], 'real');
xd_s = sym('x_d', [2*NB, 1], 'real');
xdd_s = sym('x_dd', [2*NB, 1], 'real');

umax_s = sym('u_max', [NB, 1], 'real');

% now we want to compute d/dt of pL_pxd
% for that we will create symbols that are functions of time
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

% new_vars containts variables that will be used
% to replace diff_vars. For example, diff(x1(t), t)
% will be replaced by xd(1)
new_vars = [xd_s; xdd_s; x_s; xd_s; xdd_s];


%% Generate symbolic componenets of the AGHF equation ( G, Lagrangian, etc )
syms k real
G_diag = blkdiag(diag(k*ones(NB,1)),diag(ones(NB,1)));

H_func = @(q) D_2link_Ac_cm(m_v, l_v, q);
Ce_func = @(q, qd) C_2link_Ac_cm(m_v, l_v, q, qd);
g_func = @(q) G_2link_Ac_cm(m_v, l_v, q);

H_s = H_func(x_s(1:NB));
Ce_s = Ce_func(x_s(1:NB), x_s(NB+1:2*NB));
g_s = g_func(x_s(1:NB));
C_s = Ce_s * x_s(NB+1:2*NB) + g_s;

Fd = simplify([x_s((NB+1):end); H_s\(-C_s)]);

F_bar_inv = blkdiag(eye(NB), H_s);
G = F_bar_inv' * G_diag * F_bar_inv;

%% Compute D_dot and C_dot symbolically, get dD_dq and dC_dq along the way
dH_dq = sym(zeros([NB,NB,NB]));
H_dot = sym(zeros([NB,NB]));

for i = 1:length(x_s(1:NB))
    dH_dq(:,:,i) = diff(H_s, x_s(i));
    H_dot = H_dot + dH_dq(:,:,i)*xd_s(i);
end

dC_dxp1 = jacobian(C_s, x_s(1:NB));
dC_dxp2 = jacobian(C_s, x_s(NB+1:2*NB));

C_dot = dC_dxp1*xd_s(1:NB) + dC_dxp2*xd_s(NB+1:2*NB);

%% Smooth ReLU implementation

syms k_cons
syms step_fun_s
syms tt_diff_s

k_step = 1e3; % called "c" in my math notes, shows how closely to the unit step function the function should act k_step

% symbolic and regular step_fun func
step_fun = @(tt,tt1) 0.5 + 0.5*tanh(k_step*(tt-tt1));
step_fun_s = 0.5 + 0.5*tanh(k_step*(tt_diff_s));

S_func = @(g) 0.5 + 0.5 * tanh(k_step * g);
smooth_relu = @(g) g .* S_func(g);

% %constraint for lower bound of input constraints
% b_low = @(u,umin) k_cons*(umin - u).^2*step_fun(umin,u);
% 
% %constraint for upper bound of input constraints
% b_up = @(u,umax) k_cons*(u - umax).^2*step_fun(u,umax);

% calculate dynamics (u):
u_s = H_s * xd_s(NB+1:2*NB) + C_s;

%% Constraint Setup for Aug Langrangian Meth

% Total constraints: 1 obstacle + 2*NB control bounds  
n_obstacles = 1;  
total_constraints = 2*NB;  % 1 

% Multiplier variables
mu_s = sym('mu', [total_constraints, 1], 'real');


% Control limits
u_min = -umax_s;  % Using existing umax_s
u_max = umax_s;
%% Constraint Functions



% Control constraints
g_ctrl1 = u_min(1) - u_s(1);  % Joint 1 lower bound
g_ctrl2 = u_s(1) - u_max(1);  % Joint 1 upper bound  
g_ctrl3 = u_min(2) - u_s(2);  % Joint 2 lower bound
g_ctrl4 = u_s(2) - u_max(2);  % Joint 2 upper bound

% Constraint vector
g_vec = [g_ctrl1; g_ctrl2; g_ctrl3; g_ctrl4];
%smooth_relu_vec = arrayfun(smooth_relu, g_vec);
%% Augmented Lagrangian Construction

smooth_relu_ctrl1 = g_ctrl1 * S_func(g_ctrl1);
smooth_relu_ctrl2 = g_ctrl2 * S_func(g_ctrl2);
smooth_relu_ctrl3 = g_ctrl3 * S_func(g_ctrl3);
smooth_relu_ctrl4 = g_ctrl4 * S_func(g_ctrl4);

smooth_relu_vec = [smooth_relu_ctrl1; smooth_relu_ctrl2; smooth_relu_ctrl3; smooth_relu_ctrl4];
% Augmented Lagrangian: L_aug = L_orig + μᵀ·smooth_relu(g) + k_cons·smooth_relu(g)²
 L = (xd_s-Fd).'*G*(xd_s-Fd);
L_aug = L + mu_s.' * smooth_relu_vec + k_cons * (smooth_relu_vec.' * smooth_relu_vec);
L_cons = L_aug;

%% Constraint Derivative Setup- MATLAB SYMBOLIC

% Symbolic derivatives (MATLAB)
dL_aug_dx_sym = jacobian(L_aug, x_s).';
dL_aug_dxd_sym = jacobian(L_aug, xd_s).';

% Time derivative  (symbolic)
dL_aug_dxd_f_sym = subs(dL_aug_dxd_sym, [x_s; xd_s], [X_t; Xd_t]);
dt_dL_aug_dxd_f_sym = diff(dL_aug_dxd_f_sym, t);
dt_dL_aug_dxd_sym = subs(dt_dL_aug_dxd_f_sym, diff_vars, new_vars);

%% Analytical ∂L_aug/∂x (Force Conjugate) - Hand derived expressions/ Analytical
% Original Lagrangian derivative
dL_orig_dx = jacobian(L, x_s).';

% Constraint gradient components

du_dx = jacobian(u_s, x_s);    % Control Jacobian 

% Activation function derivatives
dS_dg = @(g) 0.5 * k_step * sech(k_step * g).^2;
d2S_dg2 = @(g) 0.5 * k_step^2 * (-2 * sech(k_step * g).^2 .* tanh(k_step * g));
dsmooth_relu_dg = @(g) S_func(g) + g .* dS_dg(g);

% Constraint gradients w.r.t. x

dg_ctrl1_dx = -du_dx(1, :);  % Lower bound constraint gradient
dg_ctrl2_dx = +du_dx(1, :);  % Upper bound constraint gradient  
dg_ctrl3_dx = -du_dx(2, :);
dg_ctrl4_dx = +du_dx(2, :);


% Analytical ∂L_aug/∂x
dL_aug_dx_ana = dL_orig_dx + ...
    mu_s(1) * dsmooth_relu_dg(g_ctrl1) * dg_ctrl1_dx.' + ...
    mu_s(2) * dsmooth_relu_dg(g_ctrl2) * dg_ctrl2_dx.' + ...
    mu_s(3) * dsmooth_relu_dg(g_ctrl3) * dg_ctrl3_dx.' + ...
    mu_s(4) * dsmooth_relu_dg(g_ctrl4) * dg_ctrl4_dx.' + ...
    2*k_cons * smooth_relu_ctrl1 * dsmooth_relu_dg(g_ctrl1) * dg_ctrl1_dx.' + ...
    2*k_cons * smooth_relu_ctrl2 * dsmooth_relu_dg(g_ctrl2) * dg_ctrl2_dx.' + ...
    2*k_cons * smooth_relu_ctrl3 * dsmooth_relu_dg(g_ctrl3) * dg_ctrl3_dx.' + ...
    2*k_cons * smooth_relu_ctrl4 * dsmooth_relu_dg(g_ctrl4) * dg_ctrl4_dx.';

%% Analytical ∂L_aug/∂ẋ (Momentum Conjugate)
% Original Lagrangian derivative  
dL_orig_dxd = jacobian(L, xd_s).';


% Control constraint gradients w.r.t.x dot (velocity)
du_dxd = [zeros(NB,NB); H_s]; 
dg_ctrl1_dxd = -du_dxd(:, 1);
dg_ctrl2_dxd = +du_dxd(:, 1);
dg_ctrl3_dxd = -du_dxd(:, 2);
dg_ctrl4_dxd = +du_dxd(:, 2);

% Analytical ∂L_aug/∂ẋ
dL_aug_dxd_ana = dL_orig_dxd + ...
    mu_s(1) * dsmooth_relu_dg(g_ctrl1) * dg_ctrl1_dxd + ...
    mu_s(2) * dsmooth_relu_dg(g_ctrl2) * dg_ctrl2_dxd + ...
    mu_s(3) * dsmooth_relu_dg(g_ctrl3) * dg_ctrl3_dxd + ...
    mu_s(4) * dsmooth_relu_dg(g_ctrl4) * dg_ctrl4_dxd + ...
    2*k_cons * smooth_relu_ctrl1 * dsmooth_relu_dg(g_ctrl1) * dg_ctrl1_dxd + ...
    2*k_cons * smooth_relu_ctrl2 * dsmooth_relu_dg(g_ctrl2) * dg_ctrl2_dxd + ...
    2*k_cons * smooth_relu_ctrl3 * dsmooth_relu_dg(g_ctrl3) * dg_ctrl3_dxd + ...
    2*k_cons * smooth_relu_ctrl4 * dsmooth_relu_dg(g_ctrl4) * dg_ctrl4_dxd;
%% Analytical d/dt[∂L_aug/∂ẋ] 
% Original Lagrangian time derivative
dL_orig_dxd_f = subs(dL_orig_dxd, [x_s; xd_s], [X_t; Xd_t]);
dt_dL_orig_dxd_f = diff(dL_orig_dxd_f, t);
dt_dL_orig_dxd = subs(dt_dL_orig_dxd_f, diff_vars, new_vars);

% Constraint rates (ġ terms)
% du_dt is linked to control constraint rates
du_dt = H_dot * xd_s(NB+1:2*NB) + H_s * xdd_s(NB+1:2*NB) + C_dot;

% Constraint rate calculations
g_dot_ctrl1 = -du_dt(1);  % -(control rate)
g_dot_ctrl2 = +du_dt(1);  % +(control rate)  
g_dot_ctrl3 = -du_dt(2);
g_dot_ctrl4 = +du_dt(2);
% Second derivative of activation function
d2smooth_relu_dg_dt = @(g, g_dot) g_dot * (2 * dS_dg(g) + g * d2S_dg2(g));

% Mass matrix rate for control constraints  
dt_du_dxd = [zeros(NB,NB); H_dot]; 

% Time derivative components
dt_dg_ctrl1_dxd = -dt_du_dxd(:, 1);
dt_dg_ctrl2_dxd = +dt_du_dxd(:, 1);
dt_dg_ctrl3_dxd = -dt_du_dxd(:, 2);
dt_dg_ctrl4_dxd = +dt_du_dxd(:, 2);

% The analytical time derivative (3 terms from product rule for each constraint)
dt_dL_aug_dxd_ana = dt_dL_orig_dxd + ...
    mu_s(1) * d2smooth_relu_dg_dt(g_ctrl1, g_dot_ctrl1) * dg_ctrl1_dxd + ...
    mu_s(2) * d2smooth_relu_dg_dt(g_ctrl2, g_dot_ctrl2) * dg_ctrl2_dxd + ...
    mu_s(3) * d2smooth_relu_dg_dt(g_ctrl3, g_dot_ctrl3) * dg_ctrl3_dxd + ...
    mu_s(4) * d2smooth_relu_dg_dt(g_ctrl4, g_dot_ctrl4) * dg_ctrl4_dxd + ...
    mu_s(1) * dsmooth_relu_dg(g_ctrl1) * dt_dg_ctrl1_dxd + ...
    mu_s(2) * dsmooth_relu_dg(g_ctrl2) * dt_dg_ctrl2_dxd + ...
    mu_s(3) * dsmooth_relu_dg(g_ctrl3) * dt_dg_ctrl3_dxd + ...
    mu_s(4) * dsmooth_relu_dg(g_ctrl4) * dt_dg_ctrl4_dxd + ...
   2*k_cons * (g_dot_ctrl1 * dsmooth_relu_dg(g_ctrl1) * dsmooth_relu_dg(g_ctrl1) * dg_ctrl1_dxd + ...
                smooth_relu_ctrl1 * d2smooth_relu_dg_dt(g_ctrl1, g_dot_ctrl1) * dg_ctrl1_dxd + ...
                smooth_relu_ctrl1 * dsmooth_relu_dg(g_ctrl1) * dt_dg_ctrl1_dxd) + ...
    2*k_cons * (g_dot_ctrl2 * dsmooth_relu_dg(g_ctrl2) * dsmooth_relu_dg(g_ctrl2) * dg_ctrl2_dxd + ...
                smooth_relu_ctrl2 * d2smooth_relu_dg_dt(g_ctrl2, g_dot_ctrl2) * dg_ctrl2_dxd + ...
                smooth_relu_ctrl2 * dsmooth_relu_dg(g_ctrl2) * dt_dg_ctrl2_dxd) + ...
    2*k_cons * (g_dot_ctrl3 * dsmooth_relu_dg(g_ctrl3) * dsmooth_relu_dg(g_ctrl3) * dg_ctrl3_dxd + ...
                smooth_relu_ctrl3 * d2smooth_relu_dg_dt(g_ctrl3, g_dot_ctrl3) * dg_ctrl3_dxd + ...
                smooth_relu_ctrl3 * dsmooth_relu_dg(g_ctrl3) * dt_dg_ctrl3_dxd) + ...
    2*k_cons * (g_dot_ctrl4 * dsmooth_relu_dg(g_ctrl4) * dsmooth_relu_dg(g_ctrl4) * dg_ctrl4_dxd + ...
                smooth_relu_ctrl4 * d2smooth_relu_dg_dt(g_ctrl4, g_dot_ctrl4) * dg_ctrl4_dxd + ...
                smooth_relu_ctrl4 * dsmooth_relu_dg(g_ctrl4) * dt_dg_ctrl4_dxd);








%% Verification - Augmented Lagrangian Analytical vs Symbolic

fprintf('=== AUGMENTED LAGRANGIAN VERIFICATION ===\n');


% test_vals = struct('k', 1000, 'k_cons', 10, 'mu_s', rand(4,1), ...
%                    'x_s', rand(4,1), 'xd_s', rand(4,1), 'xdd_s', rand(4,1), ...
%                    'umax_s', [20; 15]);
% fprintf('mu_s symbolic size: [%d×%d]\n', size(mu_s));
% fprintf('test mu_s size: [%d×%d]\n', size(test_vals.mu_s));
% fprintf('x_s symbolic size: [%d×%d]\n', size(x_s));
% fprintf('test x_s size: [%d×%d]\n', size(test_vals.x_s));
% 
% fprintf('k symbolic size: [%d×%d]\n', size(k));
% fprintf('test k size: [%d×%d]\n', size(test_vals.k));
% 
% fprintf('k_cons symbolic size: [%d×%d]\n', size(k_cons));
% fprintf('test k_cons size: [%d×%d]\n', size(test_vals.k_cons));
% 
% fprintf('xd_s symbolic size: [%d×%d]\n', size(xd_s));
% fprintf('test xd_s size: [%d×%d]\n', size(test_vals.xd_s));
% 
% fprintf('xdd_s symbolic size: [%d×%d]\n', size(xdd_s));
% fprintf('test xdd_s size: [%d×%d]\n', size(test_vals.xdd_s));
% 
% fprintf('umax_s symbolic size: [%d×%d]\n', size(umax_s));
% fprintf('test umax_s size: [%d×%d]\n', size(test_vals.umax_s));
% Break vector variables into individual scalar elements
% var_list = {k, k_cons, ...
%            mu_s(1), mu_s(2), mu_s(3), mu_s(4), ...
%            x_s(1), x_s(2), x_s(3), x_s(4), ...
%            xd_s(1), xd_s(2), xd_s(3), xd_s(4), ...
%            xdd_s(1), xdd_s(2), xdd_s(3), xdd_s(4), ...
%            umax_s(1), umax_s(2)};

% Create corresponding scalar values
test_mu = rand(4,1);
test_x = rand(4,1);
test_xd = rand(4,1);
test_xdd = rand(4,1);
test_umax = [20; 15];

% val_list = {1000, 10, ...
%            test_mu(1), test_mu(2), test_mu(3), test_mu(4), ...
%            test_x(1), test_x(2), test_x(3), test_x(4), ...
%            test_xd(1), test_xd(2), test_xd(3), test_xd(4), ...
%            test_xdd(1), test_xdd(2), test_xdd(3), test_xdd(4), ...
%            test_umax(1), test_umax(2)};
 
var_list = [k; k_cons; mu_s; x_s; xd_s; xdd_s; umax_s];
val_list = [1e5; 10; test_mu; test_x; test_xd; test_xdd; test_umax];
diff_numerical = double(subs(dL_aug_dx_ana - dL_aug_dx_sym, var_list, val_list));
%diff_numerical = double(subs(dL_aug_dx_ana - dL_aug_dx_sym, test_vals));


if max(abs(diff_numerical)) < 1e-10
    fprintf(' Numerical verification PASSED!\n');
else
    fprintf(' Numerical verification FAILED!\n');
end

fprintf('Verifying ∂L_aug/∂ẋ...\n');
diff_dL_dxd = double(subs(dL_aug_dxd_ana - dL_aug_dxd_sym, var_list, val_list));
fprintf('Max numerical difference: %.2e\n', max(abs(diff_dL_dxd)));
if max(abs(diff_dL_dxd)) < 1e-10
    fprintf(' ∂L_aug/∂ẋ: PASSED!\n');
else
    fprintf(' ∂L_aug/∂ẋ: FAILED!\n');
end

fprintf('Verifying d/dt[∂L_aug/∂ẋ]...\n');
diff_dt_dL_dxd = double(subs(dt_dL_aug_dxd_ana - dt_dL_aug_dxd_sym, var_list, val_list));
fprintf('Max numerical difference: %.2e\n', max(abs(diff_dt_dL_dxd)));
if max(abs(diff_dt_dL_dxd)) < 1e-10
    fprintf(' d/dt[∂L_aug/∂ẋ]: PASSED!\n');
else
    fprintf(' d/dt[∂L_aug/∂ẋ]: FAILED!\n');
end

fprintf('Verifying Full AGHF RHS...\n');
AGHF_RHS_ana = dt_dL_aug_dxd_ana - dL_aug_dx_ana;
AGHF_RHS_sym = dt_dL_aug_dxd_sym - dL_aug_dx_sym;
diff_AGHF_RHS = double(subs(AGHF_RHS_ana - AGHF_RHS_sym, var_list, val_list));
fprintf('Max numerical difference: %.2e\n', max(abs(diff_AGHF_RHS)));
if max(abs(diff_AGHF_RHS)) < 1e-10
    fprintf('Full AGHF RHS: PASSED!\n');
else
    fprintf(' Full AGHF RHS: FAILED!\n');
end
% Important: simplify command doesnt work with these derivatives and simply
% taking the difference between symbolic and analytic results in a non-zero
% value, hence the numerical verification above

% Test 1: Verify ∂L_aug/∂x (Force Conjugate)
% fprintf('Verifying ∂L_aug/∂x...\n');
% %diff_dL_dx = simplify(dL_aug_dx_ana - dL_aug_dx_sym, 'Steps', 10);
% diff_dL_dx = simplify(dL_aug_dx_ana) - simplify(dL_aug_dx_sym);
% if isequal(diff_dL_dx, sym(zeros(size(diff_dL_dx))))
%     fprintf(' ∂L_aug/∂x: PASSED - Analytical matches symbolic!\n');
% else
%     fprintf(' ∂L_aug/∂x: FAILED - Difference found:\n');
%     
% end
% 
% % Test 2: Verify ∂L_aug/∂ẋ (Momentum Conjugate)  
% fprintf('Verifying ∂L_aug/∂ẋ...\n');
% %diff_dL_dxd = simplify(dL_aug_dxd_ana - dL_aug_dxd_sym, 'Steps', 10);
% diff_dL_dxd = (dL_aug_dxd_ana - dL_aug_dxd_sym);
% if isequal(diff_dL_dxd, sym(zeros(size(diff_dL_dxd))))
%     fprintf(' ∂L_aug/∂ẋ: PASSED - Analytical matches symbolic!\n');
% else
%     fprintf(' ∂L_aug/∂ẋ: FAILED - Difference found:\n');
%     
% end
% 
% % Test 3: Verify d/dt[∂L_aug/∂ẋ] (Time Derivative of Momentum Conjugate)
% fprintf('Verifying d/dt[∂L_aug/∂ẋ]...\n');
% %diff_dt_dL_dxd = simplify(dt_dL_aug_dxd_ana - dt_dL_aug_dxd_sym, 'Steps', 10);
% diff_dt_dL_dxd = (dt_dL_aug_dxd_ana - dt_dL_aug_dxd_sym);
% if isequal(diff_dt_dL_dxd, sym(zeros(size(diff_dt_dL_dxd))))
%     fprintf(' d/dt[∂L_aug/∂ẋ]: PASSED - Analytical matches symbolic!\n');
% else
%     fprintf(' d/dt[∂L_aug/∂ẋ]: FAILED - Difference found:\n');
%     
% end
% 
% % Test 4: Verify Full AGHF RHS
% fprintf('Verifying Full AGHF RHS...\n');
% AGHF_RHS_ana = dt_dL_aug_dxd_ana - dL_aug_dx_ana;
% AGHF_RHS_sym = dt_dL_aug_dxd_sym - dL_aug_dx_sym;
% %diff_AGHF_RHS = simplify(AGHF_RHS_ana - AGHF_RHS_sym, 'Steps', 10);
% diff_AGHF_RHS = (AGHF_RHS_ana - AGHF_RHS_sym);
% if isequal(diff_AGHF_RHS, sym(zeros(size(diff_AGHF_RHS))))
%     fprintf('✓ Full AGHF RHS: PASSED - Analytical matches symbolic!\n');
% else
%     fprintf(' Full AGHF RHS: FAILED - Difference found:\n');
%     
% end

fprintf('=== VERIFICATION COMPLETE ===\n');


%% Do final constrained AGHF symbolic
AGHF_RHS = dt_dL_aug_dxd_ana - dL_aug_dx_ana;

%% Store analytical and symbolic db_dxd, Ginv*d/dt(dL_barr/dxd), db_dx
% fp_db_dxd_sym = "sym_generated/get_db_dxd_input_cons_symbolic.m";
% matlabFunction(db_dxd_sym, "File", fp_db_dxd_sym, "Vars", {k_cons, umax_s(1), umax_s(2), x_s(1), x_s(2), x_s(3), x_s(4), xd_s(3), xd_s(4)});
% 
% fp_db_dxd_ana = "sym_generated/get_db_dxd_input_cons_analytical.m";
% matlabFunction(db_dxd_ana, "File", fp_db_dxd_ana, "Vars", {k_cons, umax_s(1), umax_s(2), x_s(1), x_s(2), x_s(3), x_s(4), xd_s(3), xd_s(4)});
% 
% fp_G_inv_d_dt_dL_cons_dxd_sym = "sym_generated/get_G_inv_d_dt_dL_cons_dxd_symbolic.m";
% matlabFunction(p1_v2.', "Vars", {k_cons, umax_s(1), umax_s(2), x_s(1), x_s(2), x_s(3), x_s(4), xd_s(1), ...
%     xd_s(2), xd_s(3), xd_s(4),...
%     xdd_s(1),xdd_s(2),xdd_s(3),xdd_s(4)}, "File", fp_G_inv_d_dt_dL_cons_dxd_sym);
%
% fp_G_inv_d_dt_dL_cons_dxd_ana = "sym_generated/get_G_inv_d_dt_dL_cons_dxd_analytical.m";
% matlabFunction(p1_ana.', "Vars", {k_cons,umax_s(1), umax_s(2), x_s(1), x_s(2), x_s(3), x_s(4), xd_s(1), ...
%     xd_s(2), xd_s(3), xd_s(4),...
%     xdd_s(1),xdd_s(2),xdd_s(3),xdd_s(4)}, "File", fp_G_inv_d_dt_dL_cons_dxd_ana);
%
% fp_db_dx = "sym_generated/get_db_dx_input_cons.m";
% db_dx = jacobian(b, x_s).';
% matlabFunction(db_dx, "File", fp_db_dx, "Vars", {k_cons, umax_s, x_s, xd_s});

%% generate right-hand side AGHF
fp_AGHF_RHS = "folder_sym/get_AGHF_RHS.m";
AGHF_RHS_func = matlabFunction(AGHF_RHS, "Vars", {k, k_cons,mu_s x_s, xd_s, xdd_s, umax_s,mu_s}, "File", fp_AGHF_RHS);

%% generate some unit tests
%% Generate Unit Tests - Updated for Augmented Lagrangian
num_tests = 1000;
test_X = rand(2*NB, num_tests);
test_Xd = rand(2*NB, num_tests);  
test_Xdd = rand(2*NB, num_tests);
test_Umax = zeros(NB, num_tests);
test_Umax(1,:) = 30;  % Joint 1 limits
test_Umax(2,:) = 30; % Joint 2 limits
test_k_cons = 10;
test_k = 1e5;

% NEW: Add multiplier test data
test_Mu = rand(total_constraints, num_tests);  % Random multipliers [4×1000]

test_U = zeros(NB, num_tests);
AGHF_RHS_res = zeros(2*NB, num_tests);

%% Save control values and compute AGHF RHS
for ii = 1:num_tests
    test_U(:,ii) = double(subs(u_s, [x_s; xd_s], [test_X(:,ii); test_Xd(:,ii)]));
end

for ii = 1:num_tests
    RHS_eval = AGHF_RHS_func(test_k, test_k_cons, test_Mu(:,ii), test_X(:,ii), test_Xd(:,ii), test_Xdd(:,ii), test_Umax(:,ii));
    AGHF_RHS_res(:,ii) = RHS_eval;
end

%% Save to file -
fp_data = "tests/data_aghf_augmented_lagrangian_control_constraints.mat";
%fp_data = fullfile(tests, "data_aghf_augmented_lagrangian_control_constraints.mat");
save(fp_data, "num_tests", "test_k", "test_k_cons", "test_Mu", "test_Umax", "test_X", "test_Xd", "test_Xdd", "test_U", "AGHF_RHS_res");

fprintf('✓ Generated %d test cases \n', num_tests);
fprintf('✓ Saved to: %s\n', fp_data);