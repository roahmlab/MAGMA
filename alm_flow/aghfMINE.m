function cout = aghfMINE(s,n_obstacles, aps_and_u, D, D2, k, k_cons, c_cons, x0, xf, p, ...
    NB, rhs_fun, scaling)
%split aps
n_state = (p-1)*NB*2;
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
    end
    
    % Extract interior nodes and flatten
    ds_interior = ds(2:end-1, :);  % Remove boundary nodes
    cout = [ds_interior(:); du_ds(:)];
end
% ds = rhs_fun(x.', dx.', ddx.', k, scaling, k_cons, c_cons).';
% 
% ds_helper = [ ds(2:end-1,:) ];
% 
% cout = ds_helper(:);

