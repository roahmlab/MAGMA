function [rhs_fn, fn_p1, fn_p2, fn_L, fn_B, fn_g_max, fn_db_dx,fn_u_c,fn_u_c_effort,fn_L_dynamics,fn_aug_constraints,rhs_fn_P,fn_g_vec_interp, fn_u_inter] = ...
    sym_lagr_multi_obs_with_control_ctr(p,NB, ...
        folder_sym, mass_fn, cor_fn, gravity_fn, fk_fn, obstacles, g_fn, ...
        act_fn, barr_fn, fn_pre,u_cmin_vals,u_cmax_vals,x_cmin_vals, x_cmax_vals,total_constraints,n_interpolate,cons_flag,n_obstacles)



mass_func = str2func(string(mass_fn));
cor_func = str2func(string(cor_fn));
gravity_func = str2func(string(gravity_fn));

x_s = sym('x', [2*NB, 1], 'real');
xd_s = sym('x_d', [2*NB, 1], 'real');
xdd_s = sym('x_dd', [2*NB, 1], 'real');


X_mat = sym('X_mat', [p+1, 2*NB], 'real'); %Interpolation node states
% Compute total number of interpolation constraints
n_interp_constraints = n_interpolate * ...
    (cons_flag(1) * n_obstacles + ...      % Obstacle constraints
     cons_flag(2) * 2 * NB + ...           % Input constraints (lower + upper)
     cons_flag(3) * 2 * 2*NB);             % State constraints (lower + upper for all states)

% Dual variables for interpolation constraints
u_interp_s = sym('u_interp', [n_interp_constraints, 1], 'real');


cheb_points = cos(sym(0:p) * pi / p);
lambda      = sym(ones(1,p+1));
for j = 1:p+1
    for kk = 1:p+1
        if kk~=j
            lambda(j)=lambda(j)/(cheb_points(j)-cheb_points(kk)); 
        end
    end
end

syms k real 
syms k_cons_input real
syms k_cons_obs real
syms k_cons_state real
syms scaling real
syms c_cons real
n_obstacles = size(obstacles, 1);
%total_constraints = n_obstacles+2*NB;

u_s = sym('u', [total_constraints , 1], 'real'); % Dual variables at each time point

obstacle_matrix = obstacles;


% 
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

% Buffers: interpolated states/derivatives
interpolate_X  = sym(zeros(n_interpolate, 2*NB));
interpolate_Xd = sym(zeros(n_interpolate, 2*NB));
% Loop over target points t_i
for ip = 1:n_interpolate
    t_i  = sym((2*ip-n_interpolate-1)/(n_interpolate+1));
    delta = t_i - cheb_points;
    k_eq = find(abs(double(delta))<1e-12, 1);

    if ~isempty(k_eq)
        kk = k_eq;
        interpolate_X(ip,:)  = X_mat(kk,:);
        tmp = sym(zeros(1,2*NB));
        for j=[1:kk-1,kk+1:p+1]
            tmp = tmp + (lambda(j)/lambda(kk))/(cheb_points(kk)-cheb_points(j)) ...
                       *(X_mat(kk,:)-X_mat(j,:));
        end
        interpolate_Xd(ip,:) = tmp;
        continue
    end

    w   =  lambda ./ delta;
    w2  =  lambda ./ delta.^2;
    W   =  sum(w);
    S2 = sum(w2);

    N   =  w*X_mat;
    interpolate_X(ip,:) = N/W;
    dN  = -w2*X_mat;   dW = -sum(w2);
    interpolate_Xd(ip,:) = (dN*W - N*dW)/W^2;
    for kd = 1:p+1
        dX_coef(kd, ip) = w(kd) / W;
        dXd_coef(kd, ip) = (-lambda(kd)/delta(kd)^2 * W + lambda(kd)/delta(kd) * S2) / W^2;
    end
end

%% ========== CONTROLS AT INTERPOLATION POINTS ==========
% We need to evaluate u_c at interpolation points for input constraints
interpolate_u = sym(zeros(n_interpolate, NB));

for ip = 1:n_interpolate
    % Substitute interpolated states into control recovery expression
    interpolate_u(ip, :) = subs(u_c, [x_s; xd_s], ...
                                [interpolate_X(ip, :).'; interpolate_Xd(ip, :).']);
end

% Smooth approximation of max(0, g_val)
smooth_relu_fn = @(g_val, c_cons) g_val .* act_fn(g_val, c_cons);
%% ========== AUGMENTED LAGRANGIAN AT INTERPOLATION POINTS ==========
Aug_lagr_interpolate = sym(0);
g_vec_interpolate = sym(zeros(n_interp_constraints, 1));
interp_constraint_idx = 1;

for ip = 1:n_interpolate
    if cons_flag(1) == 1
        q_ip_s = interpolate_X(ip, 1:NB).';
        fk_ip_val = fk_fn(q_ip_s);
        
        for ii = 1:n_obstacles
            obs_pos = obstacle_matrix(ii, 1:3).';
            obs_rad = obstacle_matrix(ii, 4);
            g_val = g_fn(obs_pos, fk_ip_val, obs_rad);
            
            smooth_violation = smooth_relu_fn(g_val, c_cons);
            
            % Augmented Lagrangian: u_i * max(0,g) + (k) * max(0,g)^2
            curr_aug_lagr = u_interp_s(interp_constraint_idx) * smooth_violation + ...
                           k_cons_obs * smooth_violation^2;
            Aug_lagr_interpolate = Aug_lagr_interpolate + curr_aug_lagr;
            
            g_vec_interpolate(interp_constraint_idx) = g_val;
            interp_constraint_idx = interp_constraint_idx + 1;
        end
    end
    %Input constraints at interpolation point ip
     if cons_flag(2) == 1
        for joint = 1:NB
            % Lower bound: u_min - u <= 0
            g1_val = u_cmin_vals(joint) - interpolate_u(ip, joint);
            smooth_violation1 = smooth_relu_fn(g1_val, c_cons);
            curr_aug_lagr1 = u_interp_s(interp_constraint_idx) * smooth_violation1 + ...
                            k_cons_input * smooth_violation1^2;
            Aug_lagr_interpolate = Aug_lagr_interpolate + curr_aug_lagr1;
            g_vec_interpolate(interp_constraint_idx) = g1_val;
            interp_constraint_idx = interp_constraint_idx + 1;
            
            % Upper bound: u - u_max <= 0
            g2_val = interpolate_u(ip, joint) - u_cmax_vals(joint);
            smooth_violation2 = smooth_relu_fn(g2_val, c_cons);
            curr_aug_lagr2 = u_interp_s(interp_constraint_idx) * smooth_violation2 + ...
                            k_cons_input * smooth_violation2^2;
            Aug_lagr_interpolate = Aug_lagr_interpolate + curr_aug_lagr2;
            g_vec_interpolate(interp_constraint_idx) = g2_val;
            interp_constraint_idx = interp_constraint_idx + 1;
        end
     end

%STate constraints
     if cons_flag(3) == 1
        for state_idx = 1:2*NB
            % Lower bound: x_min - x <= 0
            g1_val = x_cmin_vals(state_idx) - interpolate_X(ip, state_idx);
            smooth_violation1 = smooth_relu_fn(g1_val, c_cons);
            curr_aug_lagr1 = u_interp_s(interp_constraint_idx) * smooth_violation1 + ...
                            k_cons_state * smooth_violation1^2;
            Aug_lagr_interpolate = Aug_lagr_interpolate + curr_aug_lagr1;
            g_vec_interpolate(interp_constraint_idx) = g1_val;
            interp_constraint_idx = interp_constraint_idx + 1;
            
            % Upper bound: x - x_max <= 0
            g2_val = interpolate_X(ip, state_idx) - x_cmax_vals(state_idx);
            smooth_violation2 = smooth_relu_fn(g2_val, c_cons);
            curr_aug_lagr2 = u_interp_s(interp_constraint_idx) * smooth_violation2 + ...
                            k_cons_state * smooth_violation2^2;
            Aug_lagr_interpolate = Aug_lagr_interpolate + curr_aug_lagr2;
            g_vec_interpolate(interp_constraint_idx) = g2_val;
            interp_constraint_idx = interp_constraint_idx + 1;
        end
    end
end
assert(interp_constraint_idx - 1 == n_interp_constraints, ...
       'Mismatch in interpolation constraint counting!');



aug_lagr_val = 0;
constraint_idx = 1;
g_vec = sym( zeros( total_constraints, 1 ) );

%% Obstacle Avoidance
for ii=1:n_obstacles
    obs_pos=obstacle_matrix(ii,1:3).';
    obs_rad = obstacle_matrix(ii,4);
    g_val=g_fn(obs_pos,fk_val,obs_rad);

    smooth_violation = smooth_relu_fn(g_val,c_cons);

    % Augmented Lagrangian terms
    
    curr_aug_lagr_val = u_s(ii) * smooth_violation + k_cons_obs * smooth_violation^2;
    %curr_aug_lagr_val = 0;
    aug_lagr_val = aug_lagr_val + curr_aug_lagr_val;
    %g_vec(ii) = smooth_violation;
    g_vec(ii) = g_val;
    constraint_idx = constraint_idx + 1;

end
for state_idx = 1:2*NB  % Loop over all state variables [q1, q2, dq1, dq2]
    % Lower Bound: x_min - x <= 0  =>  g = x_min - x
    g1_val = x_cmin_vals(state_idx) - x_s(state_idx);
    smooth_violation1 = smooth_relu_fn(g1_val, c_cons);
    curr_aug_lagr_val1 = u_s(constraint_idx) * smooth_violation1 + k_cons_state * smooth_violation1^2;
    aug_lagr_val = aug_lagr_val + curr_aug_lagr_val1;
    g_vec(constraint_idx) = g1_val;
    %constraint_idx = constraint_idx + 1;
    
    % Upper Bound: x - x_max <= 0  =>  g = x - x_max  
    g2_val = x_s(state_idx) - x_cmax_vals(state_idx);
    smooth_violation2 = smooth_relu_fn(g2_val, c_cons);
    curr_aug_lagr_val2 = u_s(constraint_idx) * smooth_violation2 + k_cons_state * smooth_violation2^2;
    aug_lagr_val = aug_lagr_val + curr_aug_lagr_val2;
    g_vec(constraint_idx) = g2_val;
    constraint_idx = constraint_idx + 1;
end
%% Joint Torque Constraints
for joint = 1:NB
    %Lower Bound
    g1_val = u_cmin_vals(joint) - u_c(joint);
    smooth_violation1 = smooth_relu_fn(g1_val, c_cons);
    %smooth_violation1 = max(0,g1_val);
    curr_aug_lagr_val1 = u_s(constraint_idx) * smooth_violation1 + k_cons_input * smooth_violation1^2;
    aug_lagr_val = aug_lagr_val + curr_aug_lagr_val1;
    %g_vec(constraint_idx) = smooth_violation1;
    g_vec(constraint_idx) = g1_val;
    constraint_idx = constraint_idx + 1;
    
    %Upper Bound
    g2_val = u_c(joint) - u_cmax_vals(joint);
    smooth_violation2 = smooth_relu_fn(g2_val, c_cons);
    %smooth_violation2 = max(0,g2_val);
    curr_aug_lagr_val2 = u_s(constraint_idx) * smooth_violation2 + k_cons_input * smooth_violation2^2;
    aug_lagr_val = aug_lagr_val + curr_aug_lagr_val2;
    %g_vec(constraint_idx) = smooth_violation2; 
    g_vec(constraint_idx) = g2_val;
    constraint_idx = constraint_idx + 1;

end

%dmu_ds_sym = sym( zeros(total_constraints, 1) );
% constraint_idx = 1;
% 
% for joint = 1:NB
%     % Lower bound
%     g1_val = u_cmin_vals(joint) - u_c(joint);
%     S_g1   = act_fn(g1_val, c_cons);
%     dmu_ds_sym(constraint_idx) = g1_val * S_g1;  % This is exactly like C++
%     constraint_idx = constraint_idx + 1;
% 
%     % Upper bound
%     g2_val = u_c(joint) - u_cmax_vals(joint);
%     S_g2   = act_fn(g2_val, c_cons);
%     dmu_ds_sym(constraint_idx) = g2_val * S_g2;
%     constraint_idx = constraint_idx + 1;
% end
%% Partial Computation
%g_max=max(g_vec);
g_max = g_vec;

L_prime=L + aug_lagr_val; %+ Aug_lagr_interpolate; should i be addi
lambda=1;
% Compute the partials for phase 1 ()
pLprime_px = jacobian(L_prime, x_s).';
% Ginv_pL_px = G_inv * pL_px;
pLprime_pxd = jacobian(L_prime, xd_s).';
%Multiplier update
pLprime_pu =(1/lambda)*jacobian(L_prime,u_s).';
pLprime_pu_interp = (1/lambda) * jacobian(L_prime, u_interp_s).';
%pLprime_pu =(1/lambda)*jacobian(L_prime,u_s).';
% %% oh yea this is big brain time
% g_dot_s = jacobian(g_vec, x_s) * dx_ds + jacobian(g_vec, xd_s) * d(xd_s)/ds;
 %pLprime_pu = (1/lambda) * jacobian(L_prime, u_s).' + 0.1 * g_dot_s;

rhs_aghf_P = sym('rhs_aghf_P', [p+1, 2*NB], 'real');

for ii = 1:p+1
    % Recompute metric tensor G at each Chebyshev node
    xi_s = X_mat(ii, :).';
    D_s_local = mass_func(1, 1, xi_s(1:NB));
    F_bar_inv_local = blkdiag(eye(NB), (1/scaling) .* D_s_local);
    G_local = F_bar_inv_local' * G_diag * F_bar_inv_local;
    
    % Compute gradient of Aug_lagr_interpolate w.r.t. this Chebyshev node
    grad_interp = jacobian(Aug_lagr_interpolate, X_mat(ii, :).');
    
    % Apply inverse metric (matches AGHF structure)
    if rank(G_local) == 2*NB
        disp("INVErSE METRIC")
        %rhs_aghf_P(ii, :) = -(G_local \ grad_interp.').';
        
        rhs_aghf_P(ii, :) = -(inv(G_local) * grad_interp.').';
    else
        warning('G_local not full rank at node %d', ii);
        rhs_aghf_P(ii, :) = -grad_interp.';
    end 
end


 disp("Inverse Metric Computed")

% for jj = 1:(p+1)  % Or adjust indexing as needed
%     fprintf('Computing analytical gradient for node %d/%d...\n', jj, p+1);
%     
%     node_idx = jj;  % Adjust if your indexing differs
%     xj_s = X_mat(node_idx, :)';
%     
%     % Compute metric at this node
%     D_s_local = mass_func(1, 1, xj_s(1:NB));
%     F_bar_inv_local = blkdiag(eye(NB), (1/scaling) .* D_s_local);
%     Gj = F_bar_inv_local' * G_diag * F_bar_inv_local;
%     Gj_inv = inv(Gj);
%     
%     dP_dXj = sym(zeros(2*NB, 1));
%     interp_constraint_idx = 1;
%     
%     for ip = 1:n_interpolate
%         alpha_j_ip = dX_coef(node_idx, ip);   
%         beta_j_ip = dXd_coef(node_idx, ip);
%         
%         X_ip = interpolate_X(ip, :)';
%         Xd_ip = interpolate_Xd(ip, :)';
% 
%         fprintf('The interpolation point in question %d\n', ip);
% 
%         %% OBSTACLE CONSTRAINTS
%         if cons_flag(1) == 1
%             q_ip = X_ip(1:NB);
%             fk_ip = fk_fn(q_ip);
%             fprintf("Doing obstacles \n")
%             for obs_idx = 1:n_obstacles
%                 obs_pos = obstacle_matrix(obs_idx, 1:3)';
%                 obs_rad = obstacle_matrix(obs_idx, 4);
%                 
%                 diff_vec = fk_ip - obs_pos;
%                 g_obs = obs_rad^2 - (diff_vec' * diff_vec);
%                 
%                 % Activation and derivative
%                 S_obs = act_fn(g_obs, c_cons);
%                 dS_dg_temp = jacobian(act_fn(sym('g_temp'), c_cons), sym('g_temp'));
%                 dS_dg_obs = subs(dS_dg_temp, sym('g_temp'), g_obs);
%                 
%                 phi_obs = g_obs * S_obs;
%                 dphi_dg_obs = S_obs + g_obs * dS_dg_obs;
%                 
%                 % Penalty derivative
%                 mu_obs = u_interp_s(interp_constraint_idx);
%                 dP_dg_obs = (mu_obs + 2*k_cons_obs * phi_obs) * dphi_dg_obs;
%                 
%                 % Constraint gradient: dg/dq
%                 dg_dfk = -2 * diff_vec;
%                 dFK_dq_ip = jacobian(fk_fn(sym('q_temp', [NB,1], 'real')), sym('q_temp', [NB,1], 'real'));
%                 dFK_dq_ip = subs(dFK_dq_ip, sym('q_temp', [NB,1], 'real'), q_ip);
%                 dg_dq_ip = (dg_dfk' * dFK_dq_ip)';
%                 dg_dX_ip = [dg_dq_ip; zeros(NB, 1)];
%                 
%                 % Chain through interpolation
%                 dP_dXj = dP_dXj + dP_dg_obs * dg_dX_ip * alpha_j_ip;
%                 
%                 interp_constraint_idx = interp_constraint_idx + 1;
%             end
%         end
% 
%         %% INPUT CONSTRAINTS
%         if cons_flag(2) == 1
%                         fprintf("Doing inputs \n")
% 
%             u_ip = subs(u_c, [x_s; xd_s], [X_ip; Xd_ip]);
%             
%             % Control Jacobians at interpolation point
%             du_dX_ip = jacobian(u_c, x_s);
%             du_dX_ip = subs(du_dX_ip, [x_s; xd_s], [X_ip; Xd_ip]);
%             
%             du_dXd_ip = jacobian(u_c, xd_s);
%             du_dXd_ip = subs(du_dXd_ip, [x_s; xd_s], [X_ip; Xd_ip]);
%             
%             for joint = 1:NB
%                 % Lower bound: g = u_min - u
%                 g_lower = u_cmin_vals(joint) - u_ip(joint);
%                 S_lower = act_fn(g_lower, c_cons);
%                 dS_dg_lower = subs(dS_dg_temp, sym('g_temp'), g_lower);
%                 
%                 phi_lower = g_lower * S_lower;
%                 dphi_dg_lower = S_lower + g_lower * dS_dg_lower;
%                 
%                 mu_lower = u_interp_s(interp_constraint_idx);
%                 dP_dg_lower = (mu_lower + 2*k_cons_input * phi_lower) * dphi_dg_lower;
%                 
%                 % ∂g/∂u = -1, so chain rule gives:
%                 dP_dXj = dP_dXj + dP_dg_lower * ...
%                     (-du_dX_ip(joint, :)' * alpha_j_ip + ...
%                      -du_dXd_ip(joint, :)' * beta_j_ip);
%                 
%                 interp_constraint_idx = interp_constraint_idx + 1;
%                 
%                 % Upper bound: g = u - u_max
%                 g_upper = u_ip(joint) - u_cmax_vals(joint);
%                 S_upper = act_fn(g_upper, c_cons);
%                 dS_dg_upper = subs(dS_dg_temp, sym('g_temp'), g_upper);
%                 
%                 phi_upper = g_upper * S_upper;
%                 dphi_dg_upper = S_upper + g_upper * dS_dg_upper;
%                 
%                 mu_upper = u_interp_s(interp_constraint_idx);
%                 dP_dg_upper = (mu_upper + 2*k_cons_input * phi_upper) * dphi_dg_upper;
%                 
%                 % ∂g/∂u = +1, so chain rule gives:
%                 dP_dXj = dP_dXj + dP_dg_upper * ...
%                     (+du_dX_ip(joint, :)' * alpha_j_ip + ...
%                      +du_dXd_ip(joint, :)' * beta_j_ip);
%                 
%                 interp_constraint_idx = interp_constraint_idx + 1;
%             end
%         end
%         
%         %% State constraints 
%         if cons_flag(3) == 1
%                         fprintf("Doing states \n")
% 
%             for state_idx = 1:2*NB
%                 % Lower bound
%                 g_lower = x_cmin_vals(state_idx) - X_ip(state_idx);
%                 S_lower = act_fn(g_lower, c_cons);
%                 dS_dg_lower = jacobian(act_fn(sym('g_temp'), c_cons), sym('g_temp'));
%                 dS_dg_lower = subs(dS_dg_lower, sym('g_temp'), g_lower);
%                 
%                 phi_lower = g_lower * S_lower;
%                 dphi_dg_lower = S_lower + g_lower * dS_dg_lower;
%                 
%                 mu_lower = u_interp_s(interp_constraint_idx);
%                 dP_dg_lower = (mu_lower + 2*k_cons_state * phi_lower) * dphi_dg_lower;
%                 
%                 dg_dX_ip = zeros(2*NB, 1);
%                 dg_dX_ip(state_idx) = -1;
%                 
%                 dP_dXj = dP_dXj + dP_dg_lower * dg_dX_ip * alpha_j_ip;
%                 interp_constraint_idx = interp_constraint_idx + 1;
%                 
%                 % Upper bound
%                 g_upper = X_ip(state_idx) - x_cmax_vals(state_idx);
%                 S_upper = act_fn(g_upper, c_cons);
%                 dS_dg_upper = subs(dS_dg_lower, g_lower, g_upper);
%                 
%                 phi_upper = g_upper * S_upper;
%                 dphi_dg_upper = S_upper + g_upper * dS_dg_upper;
%                 
%                 mu_upper = u_interp_s(interp_constraint_idx);
%                 dP_dg_upper = (mu_upper + 2*k_cons_state * phi_upper) * dphi_dg_upper;
%                 
%                 dg_dX_ip = zeros(2*NB, 1);
%                 dg_dX_ip(state_idx) = +1;
%                 
%                 dP_dXj = dP_dXj + dP_dg_upper * dg_dX_ip * alpha_j_ip;
%                 interp_constraint_idx = interp_constraint_idx + 1;
%             end
%         end
%     end
%     
%     % Apply inverse metric
%     dP_interpolate_dX_ana(jj, :) = - (Gj_inv * dP_dXj)';
% end
% 
% % Now use this instead of rhs_aghf_P
% rhs_aghf_P = dP_interpolate_dX_ana;
 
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
disp("Entering the computation of RHS of dx/ds DONE")
% replace the vars in pLprime_pxd since we will be traking d/dt of it
pLprime_pxd_f = subs(pLprime_pxd, [x_s; xd_s], [X_t; Xd_t]);
% derivative with respect to time
%dt_pLprime_pxd_f = simplify(diff(pLprime_pxd_f, t));
dt_pLprime_pxd_f = (diff(pLprime_pxd_f, t));
% replace back with the symbols that correspond to the derivatives
dt_pLprime_pxd = subs(dt_pLprime_pxd_f, diff_vars, new_vars);

disp("Computation of RHS of dx/ds DONE")

%% Compute the RHS
rhs_aghf = (dt_pLprime_pxd - pLprime_px);
rhs_combined = [rhs_aghf; pLprime_pu; pLprime_pu_interp];
%rhs_combined=[rhs_aghf;zeros()];
% store the phase one derivatives.
% rhs_fn = fn_pre + "_" + "aghf_rhs_ph1_" + string(NB) + "link_arm_cm";
% fp_rhs = string(folder_sym) + "/" + rhs_fn;
% matlabFunction(rhs_aghf, 'File', fp_rhs, 'Vars', ...
%     {x_s, xd_s, xdd_s,u_s, k, scaling, k_cons, c_cons} );
%% Inidividual aug lagr terms
disp("Entering File Generation")
fn_aug_obs = fn_pre + "_" + "aug_obs_terms_ph1_" + string(NB) + "link_arm_cm";
fp_aug_obs = string(folder_sym) + "/" + fn_aug_obs;
%% NEW: Split Lagrangian Funcs
fn_L_dynamics = fn_pre + "_" + "L_dynamics_ph1_" + string(NB) + "link_arm_cm";
fp_L_dynamics = string(folder_sym) + "/" + fn_L_dynamics;
disp("About to produce file  fp_L_dynamics " )
whos x_s xd_s k scaling
class(x_s)
class(xd_s)
class(k)
class(scaling)
matlabFunction(L, 'File', fp_L_dynamics, 'Vars', {x_s, xd_s, k, scaling});
disp("Finished producing file: " + fp_L_dynamics)

fn_aug_constraints = fn_pre + "_" + "aug_constraints_ph1_" + string(NB) + "link_arm_cm";
fp_aug_constraints = string(folder_sym) + "/" + fn_aug_constraints;
matlabFunction(aug_lagr_val, 'File', fp_aug_constraints, 'Vars', ...
    {x_s, xd_s, u_s, k_cons_input,k_cons_state,k_cons_obs, c_cons,scaling});

% Constraint-only terms (Cheby + Interp)
% fn_aug_constraints = fn_pre + "_" + "aug_constraints_ph1_" + string(NB) + "link_arm_cm";
% fp_aug_constraints = string(folder_sym) + "/" + fn_aug_constraints;
% disp("About to produce file: " + fp_aug_constraints)
% matlabFunction(aug_lagr_val + Aug_lagr_interpolate, 'File', fp_aug_constraints, 'Vars', ...
%     {x_s, xd_s, u_s, u_interp_s, k_cons_input, k_cons_state, k_cons_obs, c_cons, scaling, X_mat});
% disp("Finished producing file: " + fp_aug_constraints)

%% Not new
fn_u_c = fn_pre + "_" + "control_recovery_" + string(NB) + "link_arm_cm";
fp_u_c = string(folder_sym) + "/" + fn_u_c;
disp("About to produce file: " + fp_u_c)
matlabFunction(u_c, 'File', fp_u_c, 'Vars', {x_s, xd_s,xdd_s,scaling});
disp("Finished producing file: " + fp_u_c)

% RHS_P: Interpolation penalty gradient
rhs_fn_P = fn_pre + "_" + "aghf_rhs_P_" + string(NB) + "link_arm_cm";
fp_rhs_P = string(folder_sym) + "/" + rhs_fn_P;
disp("About to produce file: " + fp_rhs_P)
% fprintf("But first, we simplify...")
% rhs_aghf_P_simplified = simplify(rhs_aghf_P, 'Steps', 1);
% fprintf("Simplification done")
% Check what variables are actually used
% vars_used = symvar(rhs_aghf_P);
% disp("Variables in rhs_aghf_P:");
% disp(vars_used);
matlabFunction(rhs_aghf_P, 'File', fp_rhs_P, 'Vars', ...
    {x_s, xd_s, xdd_s, u_s, u_interp_s, k, scaling, ...
     k_cons_input, k_cons_state, k_cons_obs, c_cons, X_mat},'Optimize',false);
disp("Finished producing file: " + fp_rhs_P)


% Control effort function  
fn_u_c_effort = fn_pre + "_" + "control_effort_" + string(NB) + "link_arm_cm";
fp_u_c_effort = string(folder_sym) + "/" + fn_u_c_effort;
disp("About to produce file: " + fp_u_c_effort)

matlabFunction(u_c_cost, 'File', fp_u_c_effort, 'Vars', {x_s, xd_s,xdd_s,scaling});
disp("Finished producing file: " + fp_u_c_effort)

rhs_fn = fn_pre + "_" + "aghf_rhs_ph1_" + string(NB) + "link_arm_cm";
fp_rhs = string(folder_sym) + "/" + rhs_fn;
disp("About to produce file: " + fp_rhs)
matlabFunction(rhs_combined, 'File', fp_rhs, 'Vars', ...
    {x_s, xd_s, xdd_s, u_s, u_interp_s, k, scaling, ...
     k_cons_input, k_cons_state, k_cons_obs, c_cons, X_mat})
disp("Finished producing file: " + fp_rhs)

fn_p1 = fn_pre + "_" + "dL_dx_ph1_" + string(NB) + "link_arm_cm";
fp_1 = string(folder_sym) + "/" + fn_p1;
disp("About to produce file: " + fp_1)
matlabFunction(pLprime_px, 'File', fp_1, 'Vars', ...
    {x_s, xd_s,u_s, k, scaling, k_cons_input,k_cons_state,k_cons_obs, c_cons});
disp("Finished producing file: " + fp_1)


fn_p2 = fn_pre + "_" + "dL_dxd_ph1_" + string(NB) + "link_arm_cm";
fp_2 = string(folder_sym) + "/" + fn_p2;
disp("About to produce file: " + fp_2)
matlabFunction(pLprime_pxd, 'File', fp_2, 'Vars', ...
    {x_s, xd_s,u_s, k, scaling, k_cons_input,k_cons_state,k_cons_obs, c_cons});
disp("Finished producing file: " + fp_2)
% fn_L = fn_pre + "_" + "L_prime_ph1_" + string(NB) + "link_arm_cm";
% fp_L = string(folder_sym) + "/" + fn_L;
% matlabFunction(L_prime, 'File', fp_L, 'Vars', ...
%     {x_s, xd_s,u_s, k, scaling, k_cons_input,k_cons_state,k_cons_obs, c_cons});


% Total Lagrangian
fn_L = fn_pre + "_" + "L_prime_ph1_" + string(NB) + "link_arm_cm";
fp_L = string(folder_sym) + "/" + fn_L;
disp("About to produce file: " + fp_L)
matlabFunction(L_prime, 'File', fp_L, 'Vars', ...
    {x_s, xd_s, u_s, u_interp_s, k, scaling, ...
     k_cons_input, k_cons_state, k_cons_obs, c_cons, X_mat});
disp("Finished producing file: " + fp_L)


fn_B = fn_pre + "_" + "b_val_ph1_" + string(NB) + "link_arm_cm";
fp_B = string(folder_sym) + "/" + fn_B;
% matlabFunction(barr_val, 'File', fp_B, 'Vars', ...
%     {x_s, xd_s,u_s, k, scaling, k_cons, c_cons});

fn_g_vec_interp = fn_pre + "_" + "g_vec_interp_" + string(NB) + "link_arm_cm";
fp_g_vec_interp = string(folder_sym) + "/" + fn_g_vec_interp;
disp("About to produce file: " + fp_g_vec_interp)
% matlabFunction(g_vec_interpolate, 'File', fp_g_vec_interp, 'Vars', {X_mat});
% disp("Finished producing file: " + fp_g_vec_interp)
% 
fn_u_inter = fn_pre + "_" + "control_recovery_inter_" + string(NB) + "link_arm_cm";
fp_u_inter = string(folder_sym) + "/" + fn_u_inter;
disp("About to produce file: " + fp_u_inter)
% matlabFunction(interpolate_u, 'File', fp_u_inter, 'Vars', {X_mat});
% disp("Finished producing file: " + fp_u_inter)

fn_g_max = fn_pre + "_" + "g_max_ph1_" + string(NB) + "link_arm_cm";
fp_g_max = string(folder_sym) + "/" + fn_g_max;
disp("About to produce file: " + fp_g_max)
matlabFunction(g_max, 'File', fp_g_max, 'Vars', ...
    {x_s, xd_s,u_s, k, scaling, k_cons_input,k_cons_state,k_cons_obs, c_cons});
disp("Finished producing file: " + fp_g_max)

fn_db_dx = fn_pre + "_" + "db_dx_ph1_" + string(NB) + "link_arm_cm";
fp_db_dx = string(folder_sym) + "/" + fn_db_dx;
% matlabFunction(db_dx, 'File', fp_db_dx, 'Vars', ...
%     {x_s(1:2), c_cons, k_cons});

end