function status = outputaghfMINE(s, aps_and_u, flag, q, D, D2, k, x0, xf, p, NB, ...
    chebnodes, k_cons, c_cons, rhs_fun, L_fun, scaling, g_max_lam,u_c_recovery_handle, u_c_effort_handle,total_constraints,u_cmin,u_cmax,L_dynamics_fun,aug_constraints_fun)
persistent s_list Act_list Act_dynamics_list Act_constraints_list g u_c_effort_evolution max_u_c_evolution total_u_c_evolution u_dual_evolution max_u_dual_evolution mean_u_dual_evolution ...
            u_c1_evolution u_c2_evolution max_u_c1_evolution max_u_c2_evolution ...
           min_u_c1_evolution min_u_c2_evolution dyn_feas_list max_pos1_list max_pos2_list max_ds_list max_du_ds_list max_g_obstacle_list max_g_ctrl_j1_lower_list max_g_ctrl_j1_upper_list ...
               max_g_ctrl_j2_lower_list max_g_ctrl_j2_upper_list g_vec_prev g_dot_s_history
    

if( isempty(flag) )
    n_state = (p-1)*NB*2;
    aps = aps_and_u(1:n_state);
    u_vars = aps_and_u(n_state+1:end);
    u_vars_mx = reshape(u_vars, p+1, total_constraints);
    % aps is a column vector whose elements are q1, q2, q1dot, q2dot
    aps_helper = reshape( aps, p-1, NB * 2 );
    
    % note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and 
    % final conditions
    x = [ xf'; aps_helper; x0' ];
    dx = D * x;
    ddx = D2 * x;
    pos1_error = zeros(p+1, 1);  % One error per node
    pos2_error = zeros(p+1, 1);
    % evaluate the PDE at each of the chebnodes
    % ds = NM_2p( x(:,1), x(:,2), x(:,3), x(:,4), ...
    %     dx(:,1),dx(:,2),dx(:,3),dx(:,4),...
    %     ddx(:,1),ddx(:,2),ddx(:,3),ddx(:,4), K );
    
    %ds = rhs_fun(x.', dx.', ddx.',u_vars, k, scaling, k_cons, c_cons);
    %  RHS returns [state_derivs; dual_derivs], extract just the state part:
    combined_rhs = rhs_fun(x.', dx.', ddx.', u_vars, k, scaling, k_cons, c_cons);
    ds = combined_rhs(1:2*NB, :);  % Extract only the state derivatives

    ds_helper = [ ds(2:end-1,:) ];

    cout = ds_helper(:);
    %% Additional
    du_ds = combined_rhs(2*NB + 1:end, :);
    max_ds = max(abs(ds(:)));         % Max over all state derivatives
    max_du_ds = max(abs(du_ds(:)));
    % % int NGN accurate
    % integrand = @(t) integrand_NGN( t, q, ps, dps, D, D2, @mass_func, 
    % @cor_func, @gravity_func, 1, 1, K );
    % int_NGN = integral( integrand, chebnodes(end), chebnodes(1), 'RelTol',
    %  1e-6, 'AbsTol', 1e-6, 'ArrayValued', true );
    %
    %% compute action functional accurately
    Act=0;
%     Act = integral( @(t) integrand_actMINE( t, q, x, dx,u_vars_mx, k, k_cons, c_cons, ...
%                           L_fun, scaling,L_dynamics_fun,aug_constraints_fun,'total' ), ...
%                     chebnodes(end), ...
%                     chebnodes(1), ...
%                     'RelTol', 1e-10, ...
%                     'AbsTol', 1e-10, ...
%                     'ArrayValue', true );
     %Act_dynamics=0;
    Act_dynamics = integral( @(t) integrand_actMINE( t, q, x, dx,u_vars_mx, k, k_cons, c_cons, ...
                          L_fun, scaling,L_dynamics_fun,aug_constraints_fun,'dynamics' ), ...
                    chebnodes(end), ...
                    chebnodes(1), ...
                    'RelTol', 1e-10, ...
                    'AbsTol', 1e-10, ...
                    'ArrayValue', true );
%Act_constraints = 0;
    Act_constraints = integral( @(t) integrand_actMINE( t, q, x, dx,u_vars_mx, k, k_cons, c_cons, ...
                          L_fun, scaling,L_dynamics_fun,aug_constraints_fun,'constraints' ), ...
                    chebnodes(end), ...
                    chebnodes(1), ...
                    'RelTol', 1e-10, ...
                    'AbsTol', 1e-10, ...
                    'ArrayValue', true );

    n_times = p + 1;
     
    g_max_matrix = g_max_lam(x.', dx.',u_vars_mx, k, scaling, k_cons, c_cons);
    %%
%     if length(s_list) > 1 && ~isempty(g_vec_prev)
%         % Use the stored s values
%         ds = s_list(end) - s_list(end-1);
%         
%         if abs(ds) > 1e-12  % Avoid division by tiny numbers
%             % Finite difference approximation
%             g_dot_matrix = (g_max_matrix - g_vec_prev) / ds;  % [5×12]
%             
%             % Take max constraint derivative per type
%             max_g_dot_per_constraint = max(abs(g_dot_matrix), [], 2);  % [5×1]
%             
%             % Store for analysis
%             if isempty(g_dot_s_history)
%                 g_dot_s_history = [];
%             end
%             g_dot_s_history(end+1, :) = max_g_dot_per_constraint';
%             
%             fprintf('s=%.3e: g_dot_obs=%.3e, g_dot_ctrl=[%.3e,%.3e,%.3e,%.3e]\n', ...
%                 s, max_g_dot_per_constraint(1), max_g_dot_per_constraint(2), ...
%                 max_g_dot_per_constraint(3), max_g_dot_per_constraint(4), max_g_dot_per_constraint(5));
%         else
%             max_g_dot_per_constraint = zeros(5, 1);  % No change
%         end
%     else
%         max_g_dot_per_constraint = zeros(5, 1);  % First step
%         g_dot_s_history = [];
%     end
    g_vec_prev = 0;
    fprintf('s=%.3e: \n', ...
                s);
    %%       
    max_g_per_constraint = max(g_max_matrix, [], 2);
    g_max_vec=max(g_max_matrix);
    % for ii = 1 : n_times
        % x_s, xd_s, k, scaling, k_cons, c_cons
        % g_max_vec(ii) = g_max_lam(Xi(:, ii), dt_Xi(:, ii), k, scaling, ...
        %     k_cons, obstacle_matrix, c_cons);
    % end
    % Break down by constraint type:
    max_g_obstacle = max_g_per_constraint(1);        % Obstacle constraint
    max_g_ctrl_j1_lower = max_g_per_constraint(2);   % Joint 1 lower bound  
    max_g_ctrl_j1_upper = max_g_per_constraint(3);   % Joint 1 upper bound
    max_g_ctrl_j2_lower = max_g_per_constraint(4);   % Joint 2 lower bound
    max_g_ctrl_j2_upper = max_g_per_constraint(5);   % Joint 2 upper bound
    %% Dynamic Feasibility Check
    max_dyn_violation =1;
    for i = 1:p+1
        x_i = x(i,:)'; 
        dx_i = dx(i,:)'; 
        
        %  Compute dynamic feasibility violation
        pos1_error(i) = dx_i(1) - scaling * x_i(3);
        pos2_error(i) = dx_i(2) - scaling * x_i(4);  
        %max_dyn_violation = max(max_dyn_violation, norm([pos1_error, pos2_error]));
        
        
    end
    % Compute scalar metrics for this s
    max_pos1_error = max(abs(pos1_error));
    max_pos2_error = max(abs(pos2_error));
    rms_dyn_error = sqrt(mean(pos1_error.^2 + pos2_error.^2));
    %% Gradient Computation

    %% Individual control Stats
    u_c1_current = zeros(p+1, 1);
    u_c2_current = zeros(p+1, 1);
    for i = 1:p+1
        u_c_i = u_c_recovery_handle(x(i,:)', dx(i,:)', ddx(i,:)', scaling);
        u_c1_current(i) = u_c_i(1);  % Joint 1 control
        u_c2_current(i) = u_c_i(2);  % Joint 2 control
    end
    max_u_c1_current = max(u_c1_current);
    min_u_c1_current = min(u_c1_current);
    max_u_c2_current = max(u_c2_current);
    min_u_c2_current = min(u_c2_current);
    
    %% Dual variable statistics for this iteration
    u_dual_current = reshape(u_vars, p+1, total_constraints);  % 
    
    
    max_u_dual_current = max(u_dual_current(:));
    mean_u_dual_current = mean(u_dual_current(:));
    min_u_dual_current = min(u_dual_current(:));

    u_c_effort_current = zeros(p+1, 1);
    for i = 1:p+1
        
        u_c_effort_i = u_c_effort_handle(x(i,:)', dx(i,:)', ddx(i,:)', scaling);
        
        u_c_effort_current(i) = u_c_effort_i;
    end
    
    %% Control statistics for this iteration
    max_u_c_current = max(u_c_effort_current);
    total_u_c_current = sum(u_c_effort_current);
    %Plot out action func
    if isempty(s_list)
        s_list = [];
        Act_list = [];
        Act_dynamics_list=[];
        Act_constraints_list=[];
        g=[];
        u_c_effort_evolution = [];        % Will store [p+1 × n_iterations]
        max_u_c_evolution = [];           % Will store max effort per iteration
        total_u_c_evolution = [];
        u_dual_evolution = [];
        u_c1_evolution = [];           % Will store [p+1 × n_iterations]
        u_c2_evolution = []; 
        dyn_feas_list = [];
        max_pos1_list = [];
        max_pos2_list = [];
        max_ds_list = [];
        max_du_ds_list = [];
        max_g_obstacle_list = [];
        max_g_ctrl_j1_lower_list = [];
        max_g_ctrl_j1_upper_list = [];
        max_g_ctrl_j2_lower_list = [];
        max_g_ctrl_j2_upper_list = [];
%         max_u_c_evolution(end+1) = max_u_c_current;
%         total_u_c_evolution(end+1) = total_u_c_current;
    end
    %% Append stuff

    u_dual_evolution = [u_dual_evolution, u_dual_current];
    max_u_dual_evolution(end+1) = max_u_dual_current;
    mean_u_dual_evolution(end+1) = mean_u_dual_current;
    % Append current values
    s_list(end+1) = s;
     Act_list(end+1) = Act;
    Act_dynamics_list(end+1) = Act_dynamics;
 Act_constraints_list(end+1) = Act_constraints;
    dyn_feas_list(end+1) = rms_dyn_error;  % Single scalar per s
    max_pos1_list(end+1) = max_pos1_error;
    max_pos2_list(end+1) = max_pos2_error;
    max_ds_list(end+1) = max_ds;
    max_du_ds_list(end+1) = max_du_ds;
    g(end+1) = max(g_max_vec);
    max_g_obstacle_list(end+1) = max_g_obstacle;
    max_g_ctrl_j1_lower_list(end+1) = max_g_ctrl_j1_lower;
    max_g_ctrl_j1_upper_list(end+1) = max_g_ctrl_j1_upper;
    max_g_ctrl_j2_lower_list(end+1) = max_g_ctrl_j2_lower;
    max_g_ctrl_j2_upper_list(end+1) = max_g_ctrl_j2_upper;
% %     u_c1_evolution(end+1) = u_c1_current;
% %     u_c2_evolution(end+1) = u_c2_current;
%     u_c_effort_evolution = [u_c_effort_evolution, u_c_effort_current];  % [p+1 × iter]
%     max_u_c_evolution(end+1) = max_u_c_current;
%     total_u_c_evolution(end+1) = total_u_c_current;
%     u_c1_evolution = [u_c1_evolution, u_c1_current];  % [p+1 × iter]
%     u_c2_evolution = [u_c2_evolution, u_c2_current];  % [p+1 × iter]
    max_u_c1_evolution(end+1) = max_u_c1_current;
    max_u_c2_evolution(end+1) = max_u_c2_current;
    min_u_c1_evolution(end+1) = min_u_c1_current;
    min_u_c2_evolution(end+1) = min_u_c2_current;
%% Plots
    % Plot
%     figure(10); clf; % or hold on to accumulate
%     semilogx(s_list, Act_list, 'b-o');
%     xlabel('s');
%     ylabel('Action');
%     title('Action vs Homotopy Parameter');
%     drawnow;
    %

    % Plot
%     figure(11); clf; % or hold on to accumulate
%     semilogx(s_list, g, 'b-o');
%     yline(0, 'k--');
%     xlabel('s');
%     ylabel('Constraint Violation');
%     title('Violations vs Homotopy Parameter');
%     drawnow;
%     %
%     figure(12); clf;
%     subplot(2,1,1);
%     loglog(s_list, max_u_c_evolution, 'r-o');
%     xlabel('s (log scale)');
%     ylabel('Max Control Effort (log scale)');
%     title('Peak Control Effort vs Optimization Progress');
%     grid on;
%     drawnow;
%     
%     subplot(2,1,2);
%     semilogx(s_list, total_u_c_evolution, 'g-o');
%     xlabel('s (log scale)');
%     ylabel('Total Control Effort (log scale)');
%     title('Total Control Effort vs Optimization Progress');
%     grid on;
%     drawnow;

%     figure(14); clf;
%     
%     semilogx(s_list, max_u_dual_evolution, 'm-o'); hold on;
%     semilogx(s_list, mean_u_dual_evolution, 'c-o');
%     xlabel('s (log scale)');
%     ylabel('Dual Variable Values');
%     legend('Max u', 'Mean u', 'Location', 'best');
%     title('Dual Variable Statistics vs Optimization Progress');
%     grid on;
%     drawnow;
% figure(16); clf;
%     subplot(2,1,1);
%     semilogx(s_list, max_u_c1_evolution, 'b-', 'LineWidth', 2); hold on;
%     semilogx(s_list, min_u_c1_evolution, 'b--', 'LineWidth', 2);
%     yline(u_cmax(1), 'r-', 'LineWidth', 2, 'DisplayName', sprintf('u_{c1,max} = %.1f', u_cmax(1)));
%     yline(u_cmin(1), 'r--', 'LineWidth', 2, 'DisplayName', sprintf('u_{c1,min} = %.1f', u_cmin(1)));
%     xlabel('Artificial Time s');
%     ylabel('Joint 1 Control [Nm]');
%     title('Joint 1 Control vs Limits');
%     legend('Max u_{c1}', 'Min u_{c1}', 'Upper Limit', 'Lower Limit', 'Location', 'best');
%     grid on;
%     
%     subplot(2,1,2);
%     semilogx(s_list, max_u_c2_evolution, 'g-', 'LineWidth', 2); hold on;
%     semilogx(s_list, min_u_c2_evolution, 'g--', 'LineWidth', 2);
%     yline(u_cmax(2), 'r-', 'LineWidth', 2, 'DisplayName', sprintf('u_{c2,max} = %.1f', u_cmax(2)));
%     yline(u_cmin(2), 'r--', 'LineWidth', 2, 'DisplayName', sprintf('u_{c2,min} = %.1f', u_cmin(2)));
%     xlabel('Artificial Time s');
%     ylabel('Joint 2 Control [Nm]');
%     title('Joint 2 Control vs Limits');
%     legend('Max u_{c2}', 'Min u_{c2}', 'Upper Limit', 'Lower Limit', 'Location', 'best');
%     grid on;
%     drawnow;

%     fprintf('s = %f, Act = %f, cout = %f, max(g) = %f  \n', s, Act, ...
%         norm(cout), max(g_max_vec) );
%     fprintf('s = %f, Act = %f, cout = %f, max(g) = %f, max(||u_c||²) = %f, total(||u_c||²) = %f\n', ...
%         s, Act, norm(cout), max(g_max_vec), max_u_c_current, total_u_c_current);
%fprintf('s = %f , max(g) = %f \n', s, max(g_max_vec) );
% At the end of outputaghfMINE, add:
assignin('base', 'action_s_list', s_list);
assignin('base', 'action_Act_list', Act_list);
assignin('base', 'action_g_list', g);
assignin('base', 'action_Act_list_dynamics', Act_dynamics_list);
assignin('base', 'action_Act_list_constraints', Act_constraints_list);

assignin('base', 'action_dyn_feas_list', dyn_feas_list);
    assignin('base', 'action_max_pos1_list', max_pos1_list);
    assignin('base', 'action_max_pos2_list', max_pos2_list);
    assignin('base', 'action_max_ds_list', max_ds_list);
    assignin('base', 'action_max_du_ds_list', max_du_ds_list);
assignin('base', 'action_g_list', g);
assignin('base', 'max_g_obstacle_list', max_g_obstacle_list);
    assignin('base', 'max_g_ctrl_j1_lower_list', max_g_ctrl_j1_lower_list);
    assignin('base', 'max_g_ctrl_j1_upper_list', max_g_ctrl_j1_upper_list);
    assignin('base', 'max_g_ctrl_j2_lower_list', max_g_ctrl_j2_lower_list);
    assignin('base', 'max_g_ctrl_j2_upper_list', max_g_ctrl_j2_upper_list);

assignin('base', 'g_dot_s_history', g_dot_s_history);

assignin('base', 'joint1_max_control', max_u_c1_evolution);
assignin('base', 'joint1_min_control', min_u_c1_evolution);

assignin('base', 'joint2_max_control', max_u_c2_evolution);
assignin('base', 'joint2_min_control', min_u_c2_evolution);
   

    
    
end
% figure(10);
% semilogx(s_list, Act_list, 'b-o');
% xlabel('s');
% ylabel('Action');
% title('Action vs Homotopy Parameter');
status = 0;

end