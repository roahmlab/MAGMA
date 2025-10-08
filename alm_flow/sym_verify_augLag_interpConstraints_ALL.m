

%% Interpolation Constraint Gradient Verification - All Constraint Types
% Compares symbolic automatic differentiation vs hand-derived analytical gradients

close all;
clear all;
clc;

%% Add paths
addpath('folder_sym/');
addpath('cheb_helper_functions/');
addpath('double_pendulum_dynamics/');

%% Parameters
NB = 2;
m_v = 1;
l_v = 1;
p = 3;  % Chebyshev polynomial degree (4 nodes: 0,1,2,3)
n_interpolate = 5;  % Number of interpolation points

% Constraint flags: [obstacles, inputs, states]
cons_flag = [1, 1, 1];  % Enable all constraint types

%% Symbolic variables
x_s = sym('x', [2*NB, 1], 'real');
xd_s = sym('x_d', [2*NB, 1], 'real');
xdd_s = sym('x_dd', [2*NB, 1], 'real');

% Control limits
umax_s = sym('u_max', [NB, 1], 'real');

% State bounds
x_min_s = sym('x_min', [2*NB, 1], 'real');
x_max_s = sym('x_max', [2*NB, 1], 'real');

% Obstacle: [center_x; center_y; center_z; radius]
n_obstacles = 1;
obs_mat_s = sym('obs_mat_s', [4, 1], 'real');

% Penalty parameters
syms k k_cons_input k_cons_state k_cons_obs c_cons real

%% Dynamics setup
H_func = @(q) D_2link_Ac_cm(m_v, l_v, q);
Ce_func = @(q, qd) C_2link_Ac_cm(m_v, l_v, q, qd);
g_func = @(q) G_2link_Ac_cm(m_v, l_v, q);

H_s = H_func(x_s(1:NB));
Ce_s = Ce_func(x_s(1:NB), x_s(NB+1:2*NB));
g_s = g_func(x_s(1:NB));
C_s = Ce_s * x_s(NB+1:2*NB) + g_s;

% Control
u_s = H_s * xd_s(NB+1:2*NB) + C_s;

% Metric tensor
G_diag = blkdiag(diag(k*ones(NB,1)), diag(ones(NB,1)));
F_bar_inv = blkdiag(eye(NB), H_s);
G = F_bar_inv' * G_diag * F_bar_inv;

%% Pseudospectral setup
chebnodes = cos(pi * (0:p) / p)';
D = chebdiff(chebnodes, p);
D2 = D^2;

% Symbolic state matrix
x0 = sym('x0', [2*NB, 1], 'real');
xf = sym('xf', [2*NB, 1], 'real');
inter_ps_mat = sym(zeros([p-1, NB * 2]));

for i = 1:(p-1)
    sym_str = strcat('x', num2str(i), '_');
    inter_ps_mat(i,:) = sym(sym_str, [2*NB, 1], 'real');
end

X_mat = [xf'; flip(inter_ps_mat); x0'];

%% Barycentric interpolation setup
cheb_points = cos(sym(0:p) * pi / p);
lambda = sym(ones(1, p+1));
for j = 1:p+1
    for k = 1:p+1
        if k ~= j
            lambda(j) = lambda(j) / (cheb_points(j) - cheb_points(k)); 
        end
    end
end

% Buffers for interpolated states and sensitivity coefficients
interpolate_X = sym(zeros(n_interpolate, 2*NB));
interpolate_Xd = sym(zeros(n_interpolate, 2*NB));
dX_coef = sym(zeros(p+1, n_interpolate));
dXd_coef = sym(zeros(p+1, n_interpolate));

% Compute interpolation
for ip = 1:n_interpolate
    t_i = sym((2*ip - n_interpolate - 1) / (n_interpolate + 1));
    delta = t_i - cheb_points;
    k_eq = find(abs(double(delta)) < 1e-12, 1);

    if ~isempty(k_eq)
        % Exact node
        k = k_eq;
        interpolate_X(ip,:) = X_mat(k,:);
        tmp = sym(zeros(1, 2*NB));
        for j = [1:k-1, k+1:p+1]
            tmp = tmp + (lambda(j)/lambda(k)) / (cheb_points(k) - cheb_points(j)) * ...
                       (X_mat(k,:) - X_mat(j,:));
        end
        interpolate_Xd(ip,:) = tmp;
        dX_coef(k, ip) = sym(1);
        for j = [1:k-1, k+1:p+1]
            dXd_coef(k, ip) = dXd_coef(k, ip) + ...
                lambda(j) / (lambda(k) * (cheb_points(k) - cheb_points(j)));
        end
        continue
    end

    % General barycentric formula
    w = lambda ./ delta;
    w2 = lambda ./ delta.^2;
    W = sum(w);
    S2 = sum(w2);

    N = w * X_mat;
    interpolate_X(ip,:) = N / W;
    dN = -w2 * X_mat;
    dW = -S2;
    interpolate_Xd(ip,:) = (dN*W - N*dW) / W^2;

    for k = 1:p+1
        dX_coef(k, ip) = w(k) / W;
        dXd_coef(k, ip) = (-lambda(k)/delta(k)^2 * W + lambda(k)/delta(k) * S2) / W^2;
    end
end

%% Smooth ReLU and activation functions
S_func = @(g) 0.5 + 0.5 * tanh(c_cons * g);
dS_dg_func = @(g) 0.5 * c_cons * sech(c_cons * g).^2;
smooth_relu = @(g) g .* S_func(g);

%% Forward kinematics
FK_second_func = @(q) [-cos(q(1)); 0; sin(q(1))];
dFK_dq_second_func = @(q) [sin(q(1)), 0; 0, 0; cos(q(1)), 0];

%% Compute interpolated controls
interpolate_u = sym(zeros(n_interpolate, NB));
for ip = 1:n_interpolate
    interpolate_u(ip,:) = subs(u_s, [x_s; xd_s], ...
        [interpolate_X(ip,:)'; interpolate_Xd(ip,:)']);
end

%% Count total interpolation constraints
n_interp_constraints = n_interpolate * ...
    (cons_flag(1) * n_obstacles + ...      % Obstacles
     cons_flag(2) * 2*NB + ...             % Input bounds (lower + upper)
     cons_flag(3) * 4*NB);                 % State bounds (2*NB states × 2 bounds)

% Interpolation multipliers
u_interp_s = sym('u_interp', [n_interp_constraints, 1], 'real');

%% Build penalty at interpolation points
P_interpolate = sym(0);
interp_constraint_idx = 1;

for ip = 1:n_interpolate
    %% Obstacle constraints
    if cons_flag(1) == 1
        q_ip = interpolate_X(ip, 1:NB)';
        fk_ip = FK_second_func(q_ip);
        
        for obs_idx = 1:n_obstacles
            obs_pos = obs_mat_s(1:3);
            obs_rad = obs_mat_s(4);
            
            g_obs = obs_rad^2 - ((fk_ip(1) - obs_pos(1))^2 + ...
                                 (fk_ip(2) - obs_pos(2))^2 + ...
                                 (fk_ip(3) - obs_pos(3))^2);
            
            phi_obs = smooth_relu(g_obs);
            P_interpolate = P_interpolate + ...
                u_interp_s(interp_constraint_idx) * phi_obs + ...
                k_cons_obs * phi_obs^2;
            
            interp_constraint_idx = interp_constraint_idx + 1;
        end
    end
    
    %% Input constraints
    if cons_flag(2) == 1
        for joint = 1:NB
            % Lower bound
            g_lower = -umax_s(joint) - interpolate_u(ip, joint);
            phi_lower = smooth_relu(g_lower);
            P_interpolate = P_interpolate + ...
                u_interp_s(interp_constraint_idx) * phi_lower + ...
                k_cons_input * phi_lower^2;
            interp_constraint_idx = interp_constraint_idx + 1;
            
            % Upper bound
            g_upper = interpolate_u(ip, joint) - umax_s(joint);
            phi_upper = smooth_relu(g_upper);
            P_interpolate = P_interpolate + ...
                u_interp_s(interp_constraint_idx) * phi_upper + ...
                k_cons_input * phi_upper^2;
            interp_constraint_idx = interp_constraint_idx + 1;
        end
    end
    
    %% State constraints
    if cons_flag(3) == 1
        for state_idx = 1:2*NB
            % Lower bound
            g_lower = x_min_s(state_idx) - interpolate_X(ip, state_idx);
            phi_lower = smooth_relu(g_lower);
            P_interpolate = P_interpolate + ...
                u_interp_s(interp_constraint_idx) * phi_lower + ...
                k_cons_state * phi_lower^2;
            interp_constraint_idx = interp_constraint_idx + 1;
            
            % Upper bound
            g_upper = interpolate_X(ip, state_idx) - x_max_s(state_idx);
            phi_upper = smooth_relu(g_upper);
            P_interpolate = P_interpolate + ...
                u_interp_s(interp_constraint_idx) * phi_upper + ...
                k_cons_state * phi_upper^2;
            interp_constraint_idx = interp_constraint_idx + 1;
        end
    end
end

fprintf('Total interpolation constraints: %d\n', n_interp_constraints);
fprintf('Constraint index after loop: %d\n', interp_constraint_idx - 1);

%% SYMBOLIC: Compute gradient via automatic differentiation
fprintf('\n=== Computing SYMBOLIC gradients (this may take a while)... ===\n');

dP_interpolate_dX_sym = sym(zeros(p-1, 2*NB));
for jj = 1:(p-1)
    fprintf('Computing symbolic gradient for interior node %d/%d...\n', jj, p-1);
    xj_s = X_mat(jj+1, :)';
    Gj = subs(G, x_s, xj_s);
    
    % Symbolic automatic differentiation
    grad_j = jacobian(P_interpolate, xj_s)';
    dP_interpolate_dX_sym(jj, :) = (inv(Gj) * grad_j)';
end

fprintf('Symbolic gradients computed!\n');

%% ANALYTICAL: Compute gradient using hand-derived formulas
fprintf('\n=== Computing ANALYTICAL gradients... ===\n');

% Control Jacobian helpers
du_dx_s = jacobian(u_s, x_s);
du_dxd_s = jacobian(u_s, xd_s);

% dH/dq computation
dH_dq = sym(zeros([NB, NB, NB]));
for i = 1:NB
    dH_dq(:,:,i) = diff(H_s, x_s(i));
end

dP_interpolate_dX_ana = sym(zeros(p-1, 2*NB));

for jj = 1:(p-1)
    fprintf('Computing analytical gradient for interior node %d/%d...\n', jj, p-1);
    
    node_idx = jj + 1;  % Node 0 is xf, nodes 1 to p-1 are interior, node p is x0
    xj_s = X_mat(node_idx, :)';
    Gj = subs(G, x_s, xj_s);
    Gj_inv = inv(Gj);
    
    dP_dXj = sym(zeros(2*NB, 1));
    
    interp_constraint_idx = 1;
    
    for ip = 1:n_interpolate
        alpha_j_ip = dX_coef(node_idx, ip);
        beta_j_ip = dXd_coef(node_idx, ip);
        
        X_ip = interpolate_X(ip, :)';
        Xd_ip = interpolate_Xd(ip, :)';
        
        %% Obstacle constraints
        if cons_flag(1) == 1
            q_ip = X_ip(1:NB);
            fk_ip = FK_second_func(q_ip);
            
            for obs_idx = 1:n_obstacles
                obs_pos = obs_mat_s(1:3);
                obs_rad = obs_mat_s(4);
                
                diff_vec = fk_ip - obs_pos;
                g_obs = obs_rad^2 - (diff_vec' * diff_vec);
                
                % Activation and derivative
                S_obs = S_func(g_obs);
                dS_dg_obs = dS_dg_func(g_obs);
                phi_obs = g_obs * S_obs;
                dphi_dg_obs = S_obs + g_obs * dS_dg_obs;
                
                % Penalty derivative
                mu_obs = u_interp_s(interp_constraint_idx);
                dP_dg_obs = (mu_obs + k_cons_obs * phi_obs) * dphi_dg_obs;
                
                % Constraint gradient
                dg_dfk = -2 * diff_vec;
                dFK_dq_ip = dFK_dq_second_func(q_ip);
                dg_dq_ip = (dg_dfk' * dFK_dq_ip)';
                dg_dX_ip = [dg_dq_ip; zeros(NB, 1)];
                
                % Chain through interpolation
                dP_dXj = dP_dXj + dP_dg_obs * dg_dX_ip * alpha_j_ip;
                
                interp_constraint_idx = interp_constraint_idx + 1;
            end
        end
        
        %% Input constraints
        if cons_flag(2) == 1
            u_ip = subs(u_s, [x_s; xd_s], [X_ip; Xd_ip]);
            
            % Control Jacobians at interpolation point
            du_dX_ip = subs(du_dx_s, [x_s; xd_s], [X_ip; Xd_ip]);
            du_dXd_ip = subs(du_dxd_s, [x_s; xd_s], [X_ip; Xd_ip]);
            
            for joint = 1:NB
                % Lower bound: g = -u_max - u
                g_lower = -umax_s(joint) - u_ip(joint);
                S_lower = S_func(g_lower);
                dS_dg_lower = dS_dg_func(g_lower);
                phi_lower = g_lower * S_lower;
                dphi_dg_lower = S_lower + g_lower * dS_dg_lower;
                
                mu_lower = u_interp_s(interp_constraint_idx);
                dP_dg_lower = (mu_lower + k_cons_input * phi_lower) * dphi_dg_lower;
                
                % ∂g/∂u = -1
                dP_dXj = dP_dXj + dP_dg_lower * ...
                    (-du_dX_ip(joint, :)' * alpha_j_ip + ...
                     -du_dXd_ip(joint, :)' * beta_j_ip);
                
                interp_constraint_idx = interp_constraint_idx + 1;
                
                % Upper bound: g = u - u_max
                g_upper = u_ip(joint) - umax_s(joint);
                S_upper = S_func(g_upper);
                dS_dg_upper = dS_dg_func(g_upper);
                phi_upper = g_upper * S_upper;
                dphi_dg_upper = S_upper + g_upper * dS_dg_upper;
                
                mu_upper = u_interp_s(interp_constraint_idx);
                dP_dg_upper = (mu_upper + k_cons_input * phi_upper) * dphi_dg_upper;
                
                % ∂g/∂u = +1
                dP_dXj = dP_dXj + dP_dg_upper * ...
                    (+du_dX_ip(joint, :)' * alpha_j_ip + ...
                     +du_dXd_ip(joint, :)' * beta_j_ip);
                
                interp_constraint_idx = interp_constraint_idx + 1;
            end
        end
        
        %% State constraints
        if cons_flag(3) == 1
            for state_idx = 1:2*NB
                % Lower bound: g = x_min - x
                g_lower = x_min_s(state_idx) - X_ip(state_idx);
                S_lower = S_func(g_lower);
                dS_dg_lower = dS_dg_func(g_lower);
                phi_lower = g_lower * S_lower;
                dphi_dg_lower = S_lower + g_lower * dS_dg_lower;
                
                mu_lower = u_interp_s(interp_constraint_idx);
                dP_dg_lower = (mu_lower + k_cons_state * phi_lower) * dphi_dg_lower;
                
                dg_dX_ip = zeros(2*NB, 1);
                dg_dX_ip(state_idx) = -1;
                
                dP_dXj = dP_dXj + dP_dg_lower * dg_dX_ip * alpha_j_ip;
                
                interp_constraint_idx = interp_constraint_idx + 1;
                
                % Upper bound: g = x - x_max
                g_upper = X_ip(state_idx) - x_max_s(state_idx);
                S_upper = S_func(g_upper);
                dS_dg_upper = dS_dg_func(g_upper);
                phi_upper = g_upper * S_upper;
                dphi_dg_upper = S_upper + g_upper * dS_dg_upper;
                
                mu_upper = u_interp_s(interp_constraint_idx);
                dP_dg_upper = (mu_upper + k_cons_state * phi_upper) * dphi_dg_upper;
                
                dg_dX_ip = zeros(2*NB, 1);
                dg_dX_ip(state_idx) = +1;
                
                dP_dXj = dP_dXj + dP_dg_upper * dg_dX_ip * alpha_j_ip;
                
                interp_constraint_idx = interp_constraint_idx + 1;
            end
        end
    end
    
    % Apply inverse metric
    dP_interpolate_dX_ana(jj, :) = (Gj_inv * dP_dXj)';
end

fprintf('Analytical gradients computed!\n');

%% VERIFICATION: Compare symbolic vs analyticalfprintf('\n=== VERIFICATION ===\n');

% Create test values
test_k = 1e5;
test_k_cons_input = 1e2;
test_k_cons_state = 1e2;
test_k_cons_obs = 1e5;
test_c_cons = 1e3;

test_X = rand(p+1, 2*NB);
test_umax = [10; 5];
test_x_min = [-2*pi; -2*pi; -1; -0.5];
test_x_max = [2*pi; 2*pi; 1.5; 2];
test_obs = [-0.98; 0; 0.14; 0.3];
test_u_interp = rand(n_interp_constraints, 1);
% Extract boundary conditions from test_X
test_x0 = test_X(end, :)';      % Last row
test_xf = test_X(1, :)';   
% Build substitution list
var_list = [k; k_cons_input; k_cons_state; k_cons_obs; c_cons; ...
            umax_s; x_min_s; x_max_s; obs_mat_s; u_interp_s; ...
            
            X_mat(:)];
val_list = [test_k; test_k_cons_input; test_k_cons_state; test_k_cons_obs; test_c_cons; ...
            test_umax; test_x_min; test_x_max; test_obs; test_u_interp; ...
             
            test_X(:)];


%% DEBUG: Check for unsubstituted variables
fprintf('\n=== DEBUGGING SYMBOLIC VARIABLES ===\n');

% Check what variables are in the symbolic gradients
vars_in_sym = symvar(dP_interpolate_dX_sym);
vars_in_ana = symvar(dP_interpolate_dX_ana);

fprintf('Variables in symbolic gradient:\n');
disp(vars_in_sym);

fprintf('\nVariables in analytical gradient:\n');
disp(vars_in_ana);

fprintf('\nVariables in var_list:\n');
disp(symvar(var_list));

% Find missing variables
missing_vars_sym = setdiff(vars_in_sym, symvar(var_list));
missing_vars_ana = setdiff(vars_in_ana, symvar(var_list));

if ~isempty(missing_vars_sym)
    fprintf('\n⚠ WARNING: Variables in symbolic gradient but NOT in var_list:\n');
    disp(missing_vars_sym);
end

if ~isempty(missing_vars_ana)
    fprintf('\n⚠ WARNING: Variables in analytical gradient but NOT in var_list:\n');
    disp(missing_vars_ana);
end
fprintf('Evaluating symbolic and analytical gradients...\n');
dP_sym_eval = double(subs(dP_interpolate_dX_sym, var_list, val_list));
dP_ana_eval = double(subs(dP_interpolate_dX_ana, var_list, val_list));

fprintf('\n=== RESULTS ===\n');
diff = dP_sym_eval - dP_ana_eval;
max_diff = max(abs(diff(:)));
fprintf('Max absolute difference: %.2e\n', max_diff);

if max_diff < 1e-8
    fprintf('✓ VERIFICATION PASSED!\n');
else
    fprintf('✗ VERIFICATION FAILED!\n');
    fprintf('Difference matrix:\n');
    disp(diff);
end

fprintf('\nSymbolic gradient (node 1):\n');
disp(dP_sym_eval(1, :));
fprintf('Analytical gradient (node 1):\n');
disp(dP_ana_eval(1, :));