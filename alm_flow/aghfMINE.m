function cout = aghfMINE(s,n_obstacles, aps_and_u, D, D2, k, k_cons, c_cons, x0, xf, p, ...
    NB, rhs_fun, scaling)
%% Diagnostic Set-up
% persistent s_history ds_max_history du_ds_max_history ratio_history fig_handle
% max_ds = 0;
% max_du_ds = 0;
% if isempty(s_history)
%     s_history = [];
%     ds_max_history = [];
%     du_ds_max_history = [];
%     ratio_history = [];
%     fig_handle = figure('Name', 'AGHF Evolution', 'Position', [100, 100, 800, 600]);
% end
%%
%split aps
n_state = (p-1)*NB*2;

%n_obstacles=total_constr for u_c clamps    
n_dual = (p+1)*n_obstacles;

aps = aps_and_u(1:n_state);
u_all = aps_and_u(n_state + 1:n_state + n_dual);


aps_helper = reshape( aps, p-1, NB * 2 );

x = [ xf'; aps_helper; x0' ];
dx = D * x;
ddx = D2 * x;

%reshape dual vars
u_matrix = reshape(u_all, p+1, n_obstacles);

% Evaluate RHS at each Chebyshev node
    ds = zeros(p+1, NB*2);
    du_ds = zeros(p+1, n_obstacles);
%   fprintf('Step s=%.6f, u_all size=%d, u_matrix size=[%d×%d]\n', ...
%     s, length(u_all), size(u_matrix,1), size(u_matrix,2));  
    for i = 1:p+1
        x_i = x(i, :)';      % State at node i
        dx_i = dx(i, :)';    % Velocity at node i  
        ddx_i = ddx(i, :)';  % Acceleration at node i
        u_i = u_matrix(i, :)'; % Dual variables at node i
        
        % Call the symbolic function for THIS node
        combined_rhs = rhs_fun(x_i, dx_i, ddx_i, u_i, k, scaling, k_cons, c_cons);
        
        ds_i = combined_rhs(1:2*NB);
        du_ds_i = combined_rhs(2*NB + 1:end);
        ds(i, :) = ds_i';
        du_ds(i, :) = du_ds_i';
        %% Diagnostics
%         max_ds = max(max_ds, max(abs(ds_i)));
%     max_du_ds = max(max_du_ds, max(abs(du_ds_i)));
    
   
    
%         fprintf('  Node %d: ||ds||=%.3e, ||du_ds||=%.3e, u_i=[%.3f,%.3f,%.3f...]\n', ...
%             i, norm(ds_i), norm(du_ds_i), u_i(1), u_i(2), u_i(min(3,end)));
% 
% fprintf('  Max gradients: ||ds||_max=%.3e, ||du_ds||_max=%.3e, ratio=%.1f\n', ...
%     max_ds, max_du_ds, max_du_ds/max_ds);
% fprintf('************************************************************************** \n')
    %% End of Diagnostics
%          fprintf('  combined_rhs size=%d, ds_i size=%d, du_ds_i size=%d\n', ...
%     length(combined_rhs), length(ds_i), length(du_ds_i));
    end
    %% More Dignostics
%     s_history(end+1) = s;
% ds_max_history(end+1) = max_ds;
% du_ds_max_history(end+1) = max_du_ds;
% ratio_history(end+1) = max_du_ds / (max_ds + 1e-12); % Avoid division by zero
% 
% % Plot every 10 steps or so
% if mod(length(s_history), 100) == 1
%     figure(fig_handle);
%     
%     subplot(3,1,1);
%     loglog(s_history, ds_max_history, 'b-', 'LineWidth', 2);
%     ylabel('||ds||_{max}');
%     title('State Gradient Evolution');
%     grid on;
%     
%     subplot(3,1,2);
%     loglog(s_history, du_ds_max_history + 1e-12, 'r-', 'LineWidth', 2); % Add small offset for log
%     ylabel('||du/ds||_{max}');
%     title('Dual Variable Gradient Evolution');
%     grid on;
%     
%     subplot(3,1,3);
%     semilogx(s_history, ratio_history, 'g-', 'LineWidth', 2);
%     ylabel('Ratio: ||du/ds|| / ||ds||');
%     xlabel('Integration Parameter s');
%     title('Gradient Ratio Evolution');
%     grid on;
%     
%     drawnow;
% end
    %% End of More Diagnostics
    % Extract interior nodes and flatten
    ds_interior = ds(2:end-1, :);  % Remove boundary nodes
    cout = [ds_interior(:); du_ds(:)];
end
% ds = rhs_fun(x.', dx.', ddx.', k, scaling, k_cons, c_cons).';
% 
% ds_helper = [ ds(2:end-1,:) ];
% 
% cout = ds_helper(:);

