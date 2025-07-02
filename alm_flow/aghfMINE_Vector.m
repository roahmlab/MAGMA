function cout = aghfMINE_Vector(s,n_obstacles, aps_and_u, D, D2, k, k_cons, c_cons, x0, xf, p, ...
    NB, rhs_fun, scaling)
%split aps
persistent step_count;
if isempty(step_count), step_count = 0; end
step_count = step_count + 1;
% 
% if mod(step_count, 1000) == 0
%     fprintf('Step %d: s=%.10f, RHS evals per step: %.1f\n', ...
%         step_count, s, step_count/s*1e-6);
% end
n_state = (p-1)*NB*2;
fk_fn = @(x) [ -cos(x(1, :));
                zeros(1, size(x,2)); 
                sin(x(1, :))];
g_alm = @(obs_pos, fk_val, obs_rad) obs_rad^2 - (norm(obs_pos-fk_val))^2;
obstacles = [-0.98, 0, 0.14, 0.3];%og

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
% fprintf('Step s=%.6f \n', ...
%    s); 
% Evaluate RHS at each Chebyshev node
   
%   fprintf('Step s=%.6f, u_all size=%d, u_matrix size=[%d×%d]\n', ...
%     s, length(u_all), size(u_matrix,1), size(u_matrix,2));  
%     for i = 1:p+1
%         x_i = x(i, :)';      % State at node i
%         dx_i = dx(i, :)';    % Velocity at node i  
%         ddx_i = ddx(i, :)';  % Acceleration at node i
%         u_i = u_matrix(i, :)'; % Dual variables at node i
%         
%         % Call the symbolic function for THIS node
%         combined_rhs = rhs_fun(x_i, dx_i, ddx_i, u_i, k, scaling, k_cons, c_cons);
%         
%         ds_i = combined_rhs(1:2*NB);
%         du_ds_i = combined_rhs(2*NB + 1:end);
%         ds(i, :) = ds_i';
%         du_ds(i, :) = du_ds_i';
% %          fprintf('  combined_rhs size=%d, ds_i size=%d, du_ds_i size=%d\n', ...
% %     length(combined_rhs), length(ds_i), length(du_ds_i));
%     end
 
    combined_rhs_all = rhs_fun(x.', dx.', ddx.', u_matrix, k, scaling, k_cons, c_cons);
% Add this in the constraint monitoring:
%fprintf('Single RHS evaluation: %.6f seconds\n', eval_time);
    % The vectorized RHS returns: [ds_all(:); du_ds_all(:)]
% where ds_all is [4×12] and du_ds_all is [5×12]

n_ds_elements = 2*NB * (p+1);  % 4 * 12 = 48
%n_du_elements = n_obstacles * (p+1);  % 5 * 12 = 60

ds_flat = combined_rhs_all(1:n_ds_elements);                    % [48×1]
du_ds_flat = combined_rhs_all(n_ds_elements + 1:end);          % [60×1]

% Reshape back to matrix form
ds = reshape(ds_flat, 2*NB, p+1);        % [4×12]
du_ds = reshape(du_ds_flat, 5, p+1);  % [5×12]
% if mod(step_count, 1000) == 0
%     node_1_pos = x(1, 1:2)';  % Node 1 joint angles
%     fk_1 = fk_fn(node_1_pos);
%     obs_1_pos = obstacles(1, 1:3)';
%     obs_1_rad = obstacles(1, 4);
%     % Check the derivative of the problematic dual variable
%     du_ds_node1_obs1 = du_ds(1, 1);  % Derivative of u for Node 1, Obs 1
%     fprintf('  Dual derivative du/ds = %.6e (should be ~0 when g<0)\n', du_ds_node1_obs1);
%     g_1_1 = g_alm(obs_1_pos, fk_1, obs_1_rad);
%     % Check if the derivative makes sense
%     if g_1_1 < 0 && abs(du_ds_node1_obs1) > 1e-3
%         fprintf('  >>> ERROR: Large dual derivative when constraint satisfied!\n');
%     end
% end
total_constraints = 5;


% Extract interior nodes and flatten
ds_interior = ds(:, 2:end-1);  % [4×10] - remove boundary nodes
cout = [ds_interior(:); du_ds(:)];
end
% ds = rhs_fun(x.', dx.', ddx.', k, scaling, k_cons, c_cons).';
% 
% ds_helper = [ ds(2:end-1,:) ];
% 
% cout = ds_helper(:);

