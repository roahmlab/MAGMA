function status = outputaghf_timescaling(s, aps, flag, q, D, D2, k, x0, xf, p, NB, ...
    chebnodes, rhs_fun, L_fun, scaling)

if( isempty(flag) )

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
    ds = rhs_fun(x.', dx.', ddx.', k, scaling, k_cons, c_cons);

    ds_helper = [ ds(2:end-1,:) ];

    cout = ds_helper(:);


    % % int NGN accurate
    % integrand = @(t) integrand_NGN( t, q, ps, dps, D, D2, @mass_func, 
    % @cor_func, @gravity_func, 1, 1, K );
    % int_NGN = integral( integrand, chebnodes(end), chebnodes(1), 'RelTol',
    %  1e-6, 'AbsTol', 1e-6, 'ArrayValued', true );
    %
    % % compute action functional accurately
    Act = integral( @(t) integrand_act( t, q, x, dx, k, k_cons, c_cons, ...
                          L_fun, scaling ), ...
                    chebnodes(end), ...
                    chebnodes(1), ...
                    'RelTol', 1e-10, ...
                    'AbsTol', 1e-10, ...
                    'ArrayValue', true );

    n_times = p + 1;
    % g_max_vec = zeros(n_times, 1);
    % g_max_vec = g_max_lam(x.', dx.', k, scaling, k_cons, c_cons);
    % for ii = 1 : n_times
        % x_s, xd_s, k, scaling, k_cons, c_cons
        % g_max_vec(ii) = g_max_lam(Xi(:, ii), dt_Xi(:, ii), k, scaling, ...
        %     k_cons, obstacle_matrix, c_cons);
    % end

    fprintf('s = %f, Act = %f, cout = %f \n', s, Act, ...
        norm(cout) );

end

status = 0;

end