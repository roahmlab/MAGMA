function status = outputaghfMINE(s, aps_and_u, flag, q, D, D2, k, x0, xf, p, NB, ...
    chebnodes, k_cons, c_cons, rhs_fun, L_fun, scaling, g_max_lam)
persistent s_list Act_list
if( isempty(flag) )
    n_state = (p-1)*NB*2;
    aps = aps_and_u(1:n_state);
    u_vars = aps_and_u(n_state+1:end);

    % aps is a column vector whose elements are q1, q2, q1dot, q2dot
    aps_helper = reshape( aps, p-1, NB * 2 );

    % note aps_helper = [ q1 q2 q1_dot q2_dot ] but without the initial and 
    % final conditions
    x = [ xf'; aps_helper; x0' ];
    dx = D * x;
    ddx = D2 * x;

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


    % % int NGN accurate
    % integrand = @(t) integrand_NGN( t, q, ps, dps, D, D2, @mass_func, 
    % @cor_func, @gravity_func, 1, 1, K );
    % int_NGN = integral( integrand, chebnodes(end), chebnodes(1), 'RelTol',
    %  1e-6, 'AbsTol', 1e-6, 'ArrayValued', true );
    %
    % % compute action functional accurately
    Act = integral( @(t) integrand_actMINE( t, q, x, dx,u_vars, k, k_cons, c_cons, ...
                          L_fun, scaling ), ...
                    chebnodes(end), ...
                    chebnodes(1), ...
                    'RelTol', 1e-10, ...
                    'AbsTol', 1e-10, ...
                    'ArrayValue', true );

    n_times = p + 1;
    % g_max_vec = zeros(n_times, 1);
    g_max_vec = g_max_lam(x.', dx.', k, scaling, k_cons, c_cons);
    % for ii = 1 : n_times
        % x_s, xd_s, k, scaling, k_cons, c_cons
        % g_max_vec(ii) = g_max_lam(Xi(:, ii), dt_Xi(:, ii), k, scaling, ...
        %     k_cons, obstacle_matrix, c_cons);
    % end
    %Plot out action func
    if isempty(s_list)
        s_list = [];
        Act_list = [];
    end

    % Append current values
    s_list(end+1) = s;
    Act_list(end+1) = Act;

    % Plot
    figure(10); clf; % or hold on to accumulate
    plot(s_list, Act_list, 'b-o');
    xlabel('s');
    ylabel('Action');
    title('Action vs Homotopy Parameter');
    drawnow;
    %

    fprintf('s = %f, Act = %f, cout = %f, max(g) = %f  \n', s, Act, ...
        norm(cout), max(g_max_vec) );

end

status = 0;

end